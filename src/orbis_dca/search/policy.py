"""Search policy with independently switchable motion and communication adaptation.

Two switches give the four-way comparison:

- motion_adaptive: robots can choose to carry reports, bridge a gap, or reposition a UGV
  because of connectivity. Without it, motion follows search and battery needs only.
- comm_adaptive: radios choose what to send and when from estimated value to reachable
  teammates. Without it, each robot broadcasts on a fixed period.

`coupled` adds the joint terms: motion intent informs message value, and link quality and
hand-off opportunities inform motion. No branch tests for a specific failure or zone.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from .mission import (
    CC_RANGE_M,
    CELL_M,
    DOCKS_PER_UGV,
    DT_S,
    EO,
    FORK_ARC_M,
    IR,
    UAV_ENDURANCE_S,
    UAV_SPEED,
    UGV_RANGE_M,
    UGV_SPEED,
    Brief,
    NodeSpec,
    ground_speed,
)
from .radio import (
    CLAIM_BYTES,
    HEADER_BYTES,
    POSITION_BYTES,
    REPORT_BYTES,
    SCAN_BYTES,
    SIGHT_BYTES,
    ClaimRecord,
    Packet,
    ReportRecord,
    SightRecord,
)
from .world import DOCK_RADIUS_M, Command, NodeObs

INF = float("inf")
NOT_SEEN_OFFSET = 2  # sensor code + 2 means "looked with this sensor and saw nothing"
SCAN_RADIUS_M = 150.0
KEEP_OUT_M = 60.0
HOP_S = 5.0
MAX_ROUTE_S = 90.0
PLANNING_HEADWIND = np.array([0.0, -3.0])  # wind assumed when judging a blocked trail


@dataclass(frozen=True)
class SearchConfig:
    motion_adaptive: bool = False
    comm_adaptive: bool = False
    coupled: bool = False
    staging: str = "forward"  # forward, linked, or relay; unused when motion adapts
    fixed_period_s: float = 6.0
    max_packet_bytes: int = 240
    decision_s: float = 12.0
    ugv_decision_s: float = 20.0
    claim_ttl_s: float = 90.0
    peer_fresh_s: float = 60.0
    route_fresh_s: float = 40.0
    return_margin: float = 1.15
    reserve_s: float = 150.0
    launch_fraction: float = 0.9
    regroup_s: float = 4.0 * 3600.0
    min_on_station_s: float = 300.0  # a launch must buy this much useful flight
    miss_per_scan: float = 0.15
    confirm_dwell_s: float = 40.0
    person_given_sighting: float = 0.8
    commit_bonus: float = 1.3
    deliver_weight: float = 0.5
    bridge_weight: float = 0.3
    coupling: float = 0.3
    # Adaptive radio
    cost_per_byte: float = 0.005
    retry_s: float = 12.0
    beacon_s: float = 20.0
    report_gain: float = 2.0
    report_copy_gain: float = 1.0
    sight_gain: float = 0.8
    scan_gain: float = 0.02
    claim_gain: float = 0.3


@dataclass
class Option:
    kind: str  # search, confirm, deliver, or bridge
    key: int
    target: np.ndarray
    dwell: float
    value: float
    bid: float


@lru_cache(maxsize=8)
def link_arcs(brief: Brief) -> dict[int, float]:
    """Farthest point on each trail that can still reach the command center by UGV hops.

    Uses only nominal radio range and the map, so it is what a pre-mission plan would pick.
    """
    reach = 0.9 * UGV_RANGE_M
    anchors = [brief.cc]
    arcs: dict[int, float] = {}
    order = sorted(
        range(len(brief.sector_trails)),
        key=lambda k: abs(float(brief.trails[brief.sector_trails[k][0]].points[0, 0])),
    )
    for sector in order:
        new_anchors = []
        for trail_id in brief.sector_trails[sector]:
            trail = brief.trails[trail_id]
            grid = np.arange(0.0, trail.length + 1.0, 50.0)
            points = trail.at(grid)
            known = np.array(anchors)
            offset = points[:, None, :] - known[None, :, :]
            linked = (np.hypot(offset[..., 0], offset[..., 1]) <= reach).any(axis=1)
            arc = float(grid[np.flatnonzero(linked)[-1]]) if linked.any() else 0.0
            arcs[trail_id] = arc
            new_anchors.append(trail.at(arc))
        anchors += new_anchors
    return arcs


class SearchPolicy:
    def __init__(self, spec: NodeSpec, brief: Brief, config: SearchConfig = SearchConfig()):
        self.spec = spec
        self.brief = brief
        self.cfg = config
        self.node = spec.index
        self.is_uav = spec.kind == "uav"
        self.tx = spec.tx_range_m
        self.cells = brief.cell_centers
        self.prior = brief.prior
        count = brief.count
        self._cell_x0 = float(self.cells[:, 0].min())
        self._cell_y0 = float(self.cells[:, 1].min())
        self._cell_nx = int(np.unique(self.cells[:, 0]).size)
        self._cell_ny = int(np.unique(self.cells[:, 1]).size)
        self._miss_table = config.miss_per_scan ** np.arange(4)

        self.is_ugv = np.array([n.kind == "ugv" for n in brief.nodes])
        self.ugv_ids = np.flatnonzero(self.is_ugv)
        starts = np.zeros((count, 2))
        for u in self.ugv_ids.tolist():
            starts[u] = brief.trails[brief.home_trail[u]].at(0.0)
        for n in brief.nodes:
            if n.kind == "uav":
                starts[n.index] = starts[n.carrier]
        self.peer_pos = starts
        self.peer_heard = np.full(count, -INF)
        self.peer_route = np.full(count, INF)
        self.peer_docks = np.zeros(count, dtype=int)
        self.peer_reports = [0] * count
        self.peer_sights = [0] * count
        self.peer_acks = [0] * count
        self.peer_intent = np.full((count, 2), np.nan)
        self._peer_seq = np.full(count, -1, dtype=np.int64)
        self._sensors = [set(n.sensors) for n in brief.nodes]

        self.scans = np.zeros(len(self.cells), dtype=np.uint8)
        self._own_scan = np.full(len(self.cells), -INF)
        self._changed: deque[int] = deque()
        self._changed_set: set[int] = set()
        self.sights: dict[int, dict[tuple[int, int], SightRecord]] = {}
        self.reports: dict[int, ReportRecord] = {}
        self.acks = 0
        self.claims: dict[int, ClaimRecord] = {}
        self.cc_heard = -INF
        self.route = INF

        x0, y0, x1, y1 = brief.bounds
        self._map_origin = (x0, y0)
        self._map_shape = (int((y1 - y0) / CELL_M) + 1, int((x1 - x0) / CELL_M) + 1)
        self._map_good = np.zeros(self._map_shape)
        self._map_bad = np.zeros(self._map_shape)
        self._cc_good = np.zeros(self._map_shape)  # where the command center was actually heard
        self._cc_bad = np.zeros(self._map_shape)
        self._trail_search: dict[int, int] = {}
        self._last_any_heard = 0.0
        self._next_map_check = 0.0

        self._plan: Option | None = None
        self._recharging = False
        self._next_energy_check = 0.0
        self._next_decision = float(self.node % 5) * DT_S
        self._arrived_at: float | None = None
        self._dock_avoid: dict[int, float] = {}
        self._dock_target: int | None = None
        self._relocating: int | None = None
        self._home_dock = spec.carrier  # this UGV waits for UAVs it launched
        self._intent: tuple[float, float] | None = None

        self._trail_limit: dict[int, float] = {}
        self._trail_good_enough: dict[int, bool] = {}
        self._ugv_goal: tuple[int, float] | None = None
        self._next_ugv_decision = 0.0
        self._ugv_plans: dict[int, tuple[int, float, float, float]] = {}
        self._next_ugv_estimate = 0.0
        self._last_launch_t = -INF
        self._retreat_deadline: float | None = None
        self._first_search_t: float | None = None
        self._previous_free = 0

        self._next_wired = 0.0
        self._carrying = False
        self._seq = 0
        self._next_send = float(self.node % 3) * DT_S
        self._last_send = -INF
        self._sent_at: dict[tuple[str, int], float] = {}
        self._sent_claim: int | None = None
        self._cursor = 0

    # Top level

    def act(self, obs: NodeObs) -> Command:
        self._ingest(obs)
        command = self._act_uav(obs) if self.is_uav else self._act_ugv(obs)
        command.packets = self._communicate(obs)
        command.wired = self._wired_packet(obs)
        return command

    def _wired_packet(self, obs: NodeObs) -> Packet | None:
        """Docked robots share what they know through the charging connector."""
        connected = obs.docked_on >= 0 if self.is_uav else obs.free_docks < DOCKS_PER_UGV
        if not connected or obs.t + 1e-9 < self._next_wired:
            return None
        self._next_wired = obs.t + 16.0
        return Packet(
            sender=self.node,
            seq=-1,
            stamp=obs.t,
            pos=(float(obs.pos[0]), float(obs.pos[1])),
            acks=self.acks,
            scans=tuple((int(c), int(self.scans[c])) for c in np.flatnonzero(self.scans)),
            sights=tuple(self._open_sights()),
            reports=tuple(self.reports[o] for o in self._pending()),
            wired=True,
        )

    # Belief

    def _ingest(self, obs: NodeObs) -> None:
        for packet in obs.inbox:
            self._receive(packet, obs.t, obs.pos)
        for sighting in obs.sightings:
            self._add_sight(
                SightRecord(
                    sighting.obj, sighting.sensor, self.node, obs.t, sighting.x, sighting.y
                )
            )
        self._estimate_ugvs(obs)
        self._mark_scan(obs)
        self._update_radio_map(obs)
        self._update_route(obs)

    @staticmethod
    def _estimated_arc(plan: tuple[int, float, float, float], t: float) -> float:
        _, arc, goal, stamp = plan
        travel = UGV_SPEED * (t - stamp)
        return arc + float(np.clip(goal - arc, -travel, travel))

    def _search_back_along_trail(self, obs: NodeObs, ugv: int) -> None:
        """The UGV is not where its last plan said, so look further back on its trail."""
        offset = self.peer_pos[ugv] - obs.pos
        if float(offset @ offset) > 120.0**2 or any(u == ugv for u, _, _ in obs.visible_ugvs):
            return
        plan = self._ugv_plans.get(ugv)
        if plan is None:
            return
        trail, direction = plan[0], self._trail_search.get(ugv, -1)
        arc = self._estimated_arc(plan, obs.t) + direction * 400.0
        if direction < 0 and arc <= FORK_ARC_M:
            # Not on this branch: try the other branch of the fork, outward.
            for pair in self.brief.sector_trails:
                if trail in pair:
                    trail = pair[0] if pair[1] == trail else pair[1]
                    break
            arc, direction = FORK_ARC_M, 1
        elif direction > 0 and arc >= self.brief.trails[trail].length:
            arc, direction = self.brief.trails[trail].length, -1
        self._trail_search[ugv] = direction
        self._ugv_plans[ugv] = (trail, arc, arc, obs.t)
        self.peer_pos[ugv] = self.brief.trails[trail].at(arc)

    def _estimate_ugvs(self, obs: NodeObs) -> None:
        """Dead-reckon UGVs from their last shared plan, since radio contact can lapse."""
        if self.is_uav and obs.t + 1e-9 >= self._next_ugv_estimate:
            self._next_ugv_estimate = obs.t + 3.0 * DT_S
            for u, plan in self._ugv_plans.items():
                self.peer_pos[u] = self.brief.trails[plan[0]].at(self._estimated_arc(plan, obs.t))
        for u, x, y in obs.visible_ugvs:
            self.peer_pos[u] = (x, y)

    def _receive(self, packet: Packet, t: float, own_pos: np.ndarray) -> None:
        if not packet.wired:
            self._last_any_heard = t
            self._note_link(own_pos, 1.0)
        self.acks |= packet.acks
        if packet.sender == self.brief.count:
            self.cc_heard = t
            self._cc_good[self._map_index(own_pos)] += 1.0
            return

        j = packet.sender
        if packet.seq > self._peer_seq[j]:
            self._peer_seq[j] = packet.seq
            self.peer_pos[j] = packet.pos
            self.peer_heard[j] = packet.stamp
            self.peer_route[j] = packet.route_s
            self.peer_docks[j] = packet.free_docks
            if packet.ugv_plan is not None:
                self._ugv_plans[j] = (*packet.ugv_plan, packet.stamp)
                self._trail_search.pop(j, None)
            if packet.intent is not None:
                self.peer_intent[j] = packet.intent
            else:
                self.peer_intent[j] = np.nan
        if not packet.wired:
            self._note_link(np.asarray(packet.pos), 1.0)
        self.peer_acks[j] |= packet.acks
        self.peer_reports[j] |= packet.have_reports
        self.peer_sights[j] |= packet.have_sights

        for cell, count in packet.scans:
            if count > self.scans[cell]:
                self.scans[cell] = count
        for record in packet.sights:
            self.peer_sights[j] |= 1 << (record.obj * 4 + record.sensor)
            self._add_sight(record)
        for report in packet.reports:
            self.peer_reports[j] |= 1 << report.obj
            self.reports.setdefault(report.obj, report)
        for claim in packet.claims:
            self._merge_claim(claim, t)

    def _add_sight(self, record: SightRecord) -> None:
        entries = self.sights.setdefault(record.obj, {})
        key = (record.sensor, record.node)
        if key in entries:
            return
        entries[key] = record
        self._try_confirm(record.obj, record.stamp)

    def _try_confirm(self, obj: int, t: float) -> None:
        if obj in self.reports or self._acked(obj):
            return
        entries = self.sights[obj].values()
        eo = [r for r in entries if r.sensor == EO]
        ir = [r for r in entries if r.sensor == IR]
        for first in eo:
            for second in ir:
                if first.node != second.node:
                    x = (first.x + second.x) / 2.0
                    y = (first.y + second.y) / 2.0
                    self.reports[obj] = ReportRecord(obj, first.node, second.node, t, x, y)
                    return

    def _acked(self, obj: int) -> bool:
        return bool((self.acks >> obj) & 1)

    def _dismissed(self, obj: int) -> bool:
        return any(sensor >= NOT_SEEN_OFFSET for sensor, _ in self.sights.get(obj, {}))

    def _cell_of(self, pos: np.ndarray) -> int | None:
        ix = int(round((float(pos[0]) - self._cell_x0) / CELL_M))
        iy = int(round((float(pos[1]) - self._cell_y0) / CELL_M))
        if 0 <= ix < self._cell_nx and 0 <= iy < self._cell_ny:
            return iy * self._cell_nx + ix
        return None

    def _mark_scan(self, obs: NodeObs) -> None:
        if not self.is_uav or obs.docked_on >= 0 or not obs.sensor_ok:
            return
        x, y = float(obs.pos[0]), float(obs.pos[1])
        center_x = int(round((x - self._cell_x0) / CELL_M))
        center_y = int(round((y - self._cell_y0) / CELL_M))
        for iy in range(max(center_y - 1, 0), min(center_y + 2, self._cell_ny)):
            for ix in range(max(center_x - 1, 0), min(center_x + 2, self._cell_nx)):
                dx = self._cell_x0 + ix * CELL_M - x
                dy = self._cell_y0 + iy * CELL_M - y
                cell = iy * self._cell_nx + ix
                if dx * dx + dy * dy > SCAN_RADIUS_M**2 or obs.t - self._own_scan[cell] < 60.0:
                    continue
                self._own_scan[cell] = obs.t
                self.scans[cell] = min(int(self.scans[cell]) + 1, 3)
                if cell not in self._changed_set:
                    self._changed_set.add(cell)
                    self._changed.append(cell)

    def _merge_claim(self, claim: ClaimRecord, t: float) -> None:
        if claim.owner == self.node:
            return
        current = self.claims.get(claim.key)
        if (
            current is None
            or t - current.stamp > self.cfg.claim_ttl_s
            or (claim.owner == current.owner and claim.stamp > current.stamp)
            or (claim.bid, claim.owner) < (current.bid, current.owner)
        ):
            self.claims[claim.key] = claim

    def _outbid(self, key: int, bid: float, t: float) -> bool:
        claim = self.claims.get(key)
        return (
            claim is not None
            and claim.owner != self.node
            and t - claim.stamp <= self.cfg.claim_ttl_s
            and (claim.bid, claim.owner) < (bid, self.node)
        )

    # Link knowledge, learned only from what the radio actually hears

    def _map_index(self, pos: np.ndarray) -> tuple[int, int]:
        row = int((float(pos[1]) - self._map_origin[1]) / CELL_M)
        col = int((float(pos[0]) - self._map_origin[0]) / CELL_M)
        return (
            min(max(row, 0), self._map_shape[0] - 1),
            min(max(col, 0), self._map_shape[1] - 1),
        )

    def _note_link(self, pos: np.ndarray, weight: float) -> None:
        index = self._map_index(pos)
        if weight > 0:
            self._map_good[index] += weight
        else:
            self._map_bad[index] -= weight

    def _link_quality(self, points: np.ndarray) -> np.ndarray:
        points = np.atleast_2d(points)
        rows = ((points[:, 1] - self._map_origin[1]) / CELL_M).astype(int)
        cols = ((points[:, 0] - self._map_origin[0]) / CELL_M).astype(int)
        rows = np.clip(rows, 0, self._map_shape[0] - 1)
        cols = np.clip(cols, 0, self._map_shape[1] - 1)
        good, bad = self._map_good[rows, cols], self._map_bad[rows, cols]
        return (good + 1.0) / (good + bad + 1.0)  # unvisited places are assumed usable

    def _cc_quality(self, points: np.ndarray) -> np.ndarray:
        rows = np.clip(((points[:, 1] - self._map_origin[1]) / CELL_M).astype(int), 0, self._map_shape[0] - 1)
        cols = np.clip(((points[:, 0] - self._map_origin[0]) / CELL_M).astype(int), 0, self._map_shape[1] - 1)
        good, bad = self._cc_good[rows, cols], self._cc_bad[rows, cols]
        return (good + 1.0) / (good + bad + 1.0)

    def _update_radio_map(self, obs: NodeObs) -> None:
        if obs.t < self._next_map_check:
            return
        self._next_map_check = obs.t + 10.0
        cc_gap = float(np.hypot(*(obs.pos - self.brief.cc)))
        expect_cc = cc_gap <= CC_RANGE_M and obs.t - self.cc_heard > 45.0 and obs.t > 45.0
        fresh = (obs.t - self.peer_heard) <= self.cfg.peer_fresh_s
        fresh[self.node] = False
        expect_peer = False
        if fresh.any():
            offset = self.peer_pos[fresh] - obs.pos
            distance = np.hypot(offset[:, 0], offset[:, 1])
            expect_peer = bool((distance <= self.tx).any()) and obs.t - self._last_any_heard > 30.0
        if expect_cc:
            self._cc_bad[self._map_index(obs.pos)] += 1.0
        if expect_cc or expect_peer:
            self._note_link(obs.pos, -1.0)

    def _update_route(self, obs: NodeObs) -> None:
        if (
            obs.t - self.cc_heard <= self.cfg.route_fresh_s
            and float(np.hypot(*(obs.pos - self.brief.cc))) <= 0.95 * self.tx
        ):
            self.route = 0.0
            return
        age = obs.t - self.peer_heard
        usable = (age <= self.cfg.route_fresh_s) & np.isfinite(self.peer_route)
        usable[self.node] = False
        if usable.any():
            offset = self.peer_pos[usable] - obs.pos
            near = np.hypot(offset[:, 0], offset[:, 1]) <= 0.95 * self.tx
            if near.any():
                best = float((self.peer_route[usable] + age[usable])[near].min()) + HOP_S
                self.route = best if best <= MAX_ROUTE_S else INF
                return
        self.route = INF

    def _pending(self) -> list[int]:
        return [obj for obj in self.reports if not self._acked(obj)]

    def _known_persons(self) -> int:
        bits = self.acks
        for obj in self.reports:
            bits |= 1 << obj
        return int(bits.bit_count())

    def _mass(self) -> np.ndarray:
        return self.prior * self._miss_table[self.scans]

    # Flight planning

    def _flight_time(self, start: np.ndarray, end: np.ndarray, wind: np.ndarray) -> float:
        offset = end - start
        distance = float(np.hypot(offset[0], offset[1]))
        if distance < 1.0:
            return 0.0
        return distance / max(ground_speed(offset / distance, wind, UAV_SPEED), 0.5)

    def _nearest_dock(self, point: np.ndarray, t: float) -> int:
        allowed = [
            u
            for u in self.ugv_ids.tolist()
            if self._dock_avoid.get(u, -INF) <= t
            and (u == self._home_dock or t - self.peer_heard[u] <= self.cfg.peer_fresh_s)
        ]
        open_docks = [
            u
            for u in allowed
            if t - self.peer_heard[u] > self.cfg.peer_fresh_s or self.peer_docks[u] > 0
        ]
        candidates = open_docks or allowed or self.ugv_ids.tolist()
        offset = self.peer_pos[candidates] - point
        return int(candidates[int(np.argmin((offset * offset).sum(axis=1)))])

    def _feasible(self, obs: NodeObs, target: np.ndarray, dwell: float) -> bool:
        dock = self._nearest_dock(target, obs.t)
        travel = self._flight_time(obs.pos, target, obs.wind) + self._flight_time(
            target, self.peer_pos[dock], obs.wind
        )
        if obs.docked_on >= 0:
            dwell += self.cfg.min_on_station_s
        return obs.battery_s >= self.cfg.return_margin * travel + dwell + self.cfg.reserve_s

    def _must_return(self, obs: NodeObs) -> bool:
        dock = self._nearest_dock(obs.pos, obs.t)
        back = self._flight_time(obs.pos, self.peer_pos[dock], obs.wind)
        return obs.battery_s <= self.cfg.return_margin * back + self.cfg.reserve_s

    # UAV decisions

    def _search_options(self, obs: NodeObs) -> list[Option]:
        remaining = self.brief.persons - self._known_persons()
        if remaining <= 0 or not obs.sensor_ok:
            return []
        mass = self._mass()
        total = float(mass.sum())
        if total <= 0.0:
            return []
        expected = mass / total * remaining
        offset = self.cells - obs.pos
        distance = np.hypot(offset[:, 0], offset[:, 1])
        eta = distance / UAV_SPEED
        score = expected / (eta + 25.0)
        if self.cfg.coupled:
            score = score * (1.0 - self.cfg.coupling + 2.0 * self.cfg.coupling * self._link_quality(self.cells))
        count = min(24, score.size)
        top = np.argpartition(-score, count - 1)[:count]
        options = []
        for cell in top[np.argsort(-score[top], kind="stable")].tolist():
            bid = float(eta[cell])
            if self._outbid(cell, bid, obs.t) or not self._feasible(obs, self.cells[cell], 25.0):
                continue
            options.append(Option("search", cell, self.cells[cell], 0.0, float(score[cell]), bid))
            if len(options) >= 6:
                break
        return options

    def _confirm_options(self, obs: NodeObs) -> list[Option]:
        if not obs.sensor_ok:
            return []
        options = []
        for obj, entries in self.sights.items():
            if obj in self.reports or self._acked(obj) or self._dismissed(obj):
                continue
            records = list(entries.values())
            seen = {r.sensor for r in records}
            useful = [s for s in self.spec.sensors if s not in seen]
            if not useful and len({r.node for r in records}) == 1:
                useful = [s for s in self.spec.sensors if records[0].node != self.node]
            if not useful:
                continue
            target = np.array(
                [np.mean([r.x for r in records]), np.mean([r.y for r in records])]
            )
            eta = self._flight_time(obs.pos, target, obs.wind)
            key = len(self.cells) + obj
            if self._outbid(key, eta, obs.t) or not self._feasible(
                obs, target, self.cfg.confirm_dwell_s
            ):
                continue
            value = self.cfg.person_given_sighting / (eta + self.cfg.confirm_dwell_s)
            options.append(Option("confirm", key, target, self.cfg.confirm_dwell_s, value, eta))
        return options

    def _carrier_rank(self, obs: NodeObs) -> tuple[np.ndarray, np.ndarray]:
        """Fresh peers that would get a report closer to the command center than this robot."""
        fresh = (obs.t - self.peer_heard) <= self.cfg.peer_fresh_s
        fresh[self.node] = False
        better = fresh & (self.peer_route < self.route - HOP_S)
        if self.cfg.coupled and fresh.any():
            own = float(np.hypot(*(obs.pos - self.brief.cc)))
            intent = self.peer_intent
            valid = fresh & ~np.isnan(intent[:, 0])
            if valid.any():
                gap = np.full(len(fresh), INF)
                gap[valid] = np.hypot(*(intent[valid] - self.brief.cc).T)
                better = better | (valid & (gap < own - 500.0))
        ids = np.flatnonzero(better)
        if ids.size == 0:
            return ids, np.empty(0)
        offset = self.peer_pos[ids] - obs.pos
        return ids, np.hypot(offset[:, 0], offset[:, 1])

    def _uncovered(self, obs: NodeObs, ids: np.ndarray) -> list[int]:
        pending = self._pending()
        if not ids.size:
            return pending
        holders = 0
        for j in ids.tolist():
            holders |= self.peer_reports[j]
        return [obj for obj in pending if not (holders >> obj) & 1]

    def _delivery_option(self, obs: NodeObs) -> Option | None:
        if self.route <= HOP_S:
            return None
        ids, distance = self._carrier_rank(obs)
        if not ids.size:
            return None  # with no known route, reports go back at the end of the sortie
        uncovered = self._uncovered(obs, ids)
        if not uncovered:
            return None
        ages = sum(1.0 + min((obs.t - self.reports[o].stamp) / 600.0, 3.0) for o in uncovered)
        cfg = self.cfg
        quality = self._link_quality(self.peer_pos[ids])
        costs = (distance - 0.7 * self.tx).clip(min=0.0) / UAV_SPEED + 60.0 * (1.0 - quality)
        carrier = self.peer_pos[int(ids[int(np.argmin(costs))])]
        offset = obs.pos - carrier
        gap = float(np.hypot(offset[0], offset[1]))
        target = obs.pos.copy() if gap <= 0.6 * self.tx else carrier + offset / gap * (0.6 * self.tx)
        if not self._feasible(obs, target, 10.0):
            return None
        eta = self._flight_time(obs.pos, target, obs.wind)
        value = cfg.deliver_weight * ages / (eta + 10.0)
        return Option("deliver", -1, target, 10.0, value, eta)

    def _bridge_option(self, obs: NodeObs) -> Option | None:
        """Hold a point between a peer that needs a route and a peer that has one."""
        fresh = (obs.t - self.peer_heard) <= self.cfg.peer_fresh_s
        fresh[self.node] = False
        sources = np.flatnonzero(fresh & ~np.isfinite(self.peer_route))
        sinks = np.flatnonzero(fresh & np.isfinite(self.peer_route))
        if not sources.size or not sinks.size:
            return None
        needy = [j for j in sources.tolist() if self.peer_reports[j] & ~self.acks]
        if not needy:
            return None
        source_points, sink_points = self.peer_pos[needy], self.peer_pos[sinks]
        offset = source_points[:, None, :] - sink_points[None, :, :]
        gaps = np.hypot(offset[..., 0], offset[..., 1])
        i, k = np.unravel_index(int(np.argmin(gaps)), gaps.shape)
        if gaps[i, k] > 1.8 * self.tx or gaps[i, k] <= 0.8 * self.tx:
            return None
        target = (source_points[i] + sink_points[k]) / 2.0
        if not self._feasible(obs, target, 60.0):
            return None
        eta = self._flight_time(obs.pos, target, obs.wind)
        held = (self.peer_reports[needy[int(i)]] & ~self.acks).bit_count()
        value = self.cfg.bridge_weight * held * float(self._link_quality(target)[0]) / (eta + 30.0)
        return Option("bridge", -2, target, 60.0, value, eta)

    def _uav_options(self, obs: NodeObs) -> list[Option]:
        options = self._confirm_options(obs) + self._search_options(obs)
        if self.cfg.motion_adaptive:
            for option in (self._delivery_option(obs), self._bridge_option(obs)):
                if option is not None:
                    options.append(option)
        return options

    def _decide_uav(self, obs: NodeObs) -> None:
        options = self._uav_options(obs)
        if self._plan is not None:
            for option in options:
                if option.kind == self._plan.kind and option.key == self._plan.key:
                    option.value *= self.cfg.commit_bonus
        self._set_plan(max(options, key=lambda o: o.value) if options else None, obs)

    def _set_plan(self, option: Option | None, obs: NodeObs) -> None:
        previous = self._plan
        if previous is None or option is None or (previous.kind, previous.key) != (option.kind, option.key):
            self._arrived_at = None
        self._plan = option
        self._intent = None if option is None else (float(option.target[0]), float(option.target[1]))
        if option is not None and option.key >= 0:
            self.claims[option.key] = ClaimRecord(option.key, self.node, option.bid, obs.t)

    def _act_uav(self, obs: NodeObs) -> Command:
        if obs.docked_on >= 0:
            self._home_dock = obs.docked_on
            self._recharging = False
            self._dock_target = None
            self.peer_pos[obs.docked_on] = obs.pos
            if obs.t + 1e-9 >= self._next_decision:
                self._next_decision = obs.t + self.cfg.decision_s
                self._relocating = None
                if obs.battery_s >= self.cfg.launch_fraction * UAV_ENDURANCE_S:
                    self._decide_uav(obs)
                    if self._plan is None:
                        self._relocating = self._better_dock(obs)
                else:
                    self._set_plan(None, obs)
            if self._plan is not None:
                return Command(undock=True, velocity=self._velocity_to(obs, self._plan.target))
            if self._relocating is not None:
                carrier = self.peer_pos[self._relocating]
                return Command(undock=True, velocity=self._velocity_to(obs, carrier))
            return Command()

        if self._relocating is not None:
            self._recharging, self._dock_target = True, self._relocating
            self._relocating = None

        if obs.dock_refused and self._dock_target is not None:
            self._recharging = True  # parked beside a full UGV until a dock opens
            if (
                obs.battery_s >= self.cfg.launch_fraction * UAV_ENDURANCE_S
                and obs.t + 1e-9 >= self._next_decision
            ):
                self._next_decision = obs.t + self.cfg.decision_s
                self._decide_uav(obs)
                if self._plan is not None:
                    self._recharging, self._dock_target = False, None
                    return Command(velocity=self._velocity_to(obs, self._plan.target))
            return Command(dock=self._dock_target)
        if not self._recharging and obs.t + 1e-9 >= self._next_energy_check:
            self._next_energy_check = obs.t + 3.0 * DT_S
            if self._must_return(obs):
                self._recharging = True
                self._set_plan(None, obs)

        if not self._recharging:
            due = obs.t + 1e-9 >= self._next_decision
            if due or self._plan is None or self._plan_finished(obs):
                self._next_decision = obs.t + self.cfg.decision_s
                self._decide_uav(obs)
            if self._plan is None:
                self._recharging = True

        if self._recharging:
            if obs.visible_ugvs:
                gaps = [(x - obs.pos[0]) ** 2 + (y - obs.pos[1]) ** 2 for _, x, y in obs.visible_ugvs]
                self._dock_target = obs.visible_ugvs[int(np.argmin(gaps))][0]
            elif self._dock_target is None:
                self._dock_target = self._nearest_dock(obs.pos, obs.t)
            self._search_back_along_trail(obs, self._dock_target)
            carrier = self.peer_pos[self._dock_target]
            return Command(
                velocity=self._velocity_to(obs, carrier), dock=self._dock_target
            )
        return Command(velocity=self._velocity_to(obs, self._plan.target))

    def _better_dock(self, obs: NodeObs) -> int | None:
        """A charged UAV with no reachable work moves to a UGV closer to the search."""
        fresh = (obs.t - self.peer_heard) <= 2.0 * self.cfg.peer_fresh_s
        options = [
            u
            for u in self.ugv_ids.tolist()
            if u != obs.docked_on and fresh[u] and self.peer_docks[u] > 0
        ]
        if not options:
            return None
        points = np.vstack((obs.pos, self.peer_pos[options]))
        reach = self._reach_value(points, obs)
        best = int(np.argmax(reach[1:]))
        if reach[best + 1] < reach[0] + 0.2:
            return None
        flight = self._flight_time(obs.pos, points[best + 1], obs.wind)
        if obs.battery_s < self.cfg.return_margin * flight + self.cfg.reserve_s:
            return None
        return options[best]

    def _plan_finished(self, obs: NodeObs) -> bool:
        plan = self._plan
        if plan is None:
            return True
        offset = plan.target - obs.pos
        if float(offset @ offset) > 30.0**2:
            return False
        if plan.kind == "search":
            return True
        if self._arrived_at is None:
            self._arrived_at = obs.t
        if obs.t - self._arrived_at < plan.dwell:
            return False
        if plan.kind == "confirm":
            obj = plan.key - len(self.cells)
            if obj not in self.reports and not self._acked(obj):
                for sensor in self.spec.sensors:
                    if not any(s == sensor for s, _ in self.sights.get(obj, {})):
                        self._add_sight(
                            SightRecord(
                                obj,
                                sensor + NOT_SEEN_OFFSET,
                                self.node,
                                obs.t,
                                float(plan.target[0]),
                                float(plan.target[1]),
                            )
                        )
        return True

    def _velocity_to(self, obs: NodeObs, target: np.ndarray) -> np.ndarray:
        offset = target - obs.pos
        distance = float(np.hypot(offset[0], offset[1]))
        if distance < 1.0:
            return self._separate(obs, np.zeros(2))
        direction = offset / distance
        speed = min(ground_speed(direction, obs.wind, UAV_SPEED), distance / DT_S)
        return self._separate(obs, direction * speed)

    def _separate(self, obs: NodeObs, velocity: np.ndarray) -> np.ndarray:
        """Limit closing speed so each UAV of a pair stops short of the keep-out distance."""
        if obs.nearby.size == 0:
            return velocity
        offset = obs.nearby - obs.pos
        distance = np.hypot(offset[:, 0], offset[:, 1])
        valid = distance > 1e-6
        if not valid.any():
            return velocity
        toward = offset[valid] / distance[valid][:, None]
        limit = (distance[valid] - KEEP_OUT_M) / (2.0 * DT_S)
        result = velocity.copy()
        for normal, bound in zip(toward, limit):
            if float(result @ normal) > bound:
                side = np.array([normal[1], -normal[0]])
                result = result + side * min(float(result @ normal) - float(bound), 2.0) * 0.5
        for _ in range(3):
            for normal, bound in zip(toward, limit):
                over = float(result @ normal) - float(bound)
                if over > 0:
                    result = result - over * normal
        return result

    # UGV decisions

    def _alternate_trail(self, trail: int) -> int | None:
        for pair in self.brief.sector_trails:
            if trail in pair:
                other = pair[0] if pair[1] == trail else pair[1]
                return None if other in self._trail_limit else other
        return None

    def _limit(self, trail: int) -> float:
        return min(self.brief.trails[trail].length, self._trail_limit.get(trail, INF))

    def _act_ugv(self, obs: NodeObs) -> Command:
        if obs.blocked:
            self._trail_limit[obs.trail] = obs.arc
        if obs.free_docks > self._previous_free:
            self._last_launch_t = obs.t
        self._previous_free = obs.free_docks
        if obs.t + 1e-9 >= self._next_ugv_decision or obs.blocked:
            self._next_ugv_decision = obs.t + self.cfg.ugv_decision_s
            goal = self._adaptive_goal(obs) if self.cfg.motion_adaptive else self._fixed_goal(obs)
            self._ugv_goal = self._respect_sorties(obs, goal)
        return Command(trail_goal=self._ugv_goal)

    def _respect_sorties(self, obs: NodeObs, goal: tuple[int, float]) -> tuple[int, float]:
        """Wait for UAVs already launched from here before retreating, but not indefinitely."""
        retreating = goal[0] != obs.trail or goal[1] < obs.arc - 50.0
        if not retreating:
            self._retreat_deadline = None
            return goal
        if self._retreat_deadline is None:
            self._retreat_deadline = self._last_launch_t + UAV_ENDURANCE_S
        if obs.free_docks > 0 and obs.t < self._retreat_deadline:
            return obs.trail, obs.arc
        return goal

    def _usable_trail(self, obs: NodeObs) -> int:
        """Leave a blocked trail once, if UAVs could not reach most of the search from it."""
        trail = obs.trail
        if trail not in self._trail_limit:
            return trail
        if trail not in self._trail_good_enough:
            point = self.brief.trails[trail].at(self._trail_limit[trail])[None, :]
            reach = float(self._reach_value(point, obs, PLANNING_HEADWIND)[0])
            self._trail_good_enough[trail] = reach >= 0.5
        if self._trail_good_enough[trail]:
            return trail
        other = self._alternate_trail(trail)
        if other is None:
            return trail
        cost = max(obs.arc - FORK_ARC_M, 0.0) + self.brief.trails[other].length - FORK_ARC_M
        return other if obs.travel_left >= cost else trail

    def _sweep_finished(self, t: float) -> bool:
        """Pre-mission rule: report once the likely area is searched or time is running out."""
        if t >= self.cfg.regroup_s or self._known_persons() >= self.brief.persons:
            return True
        if float(self.prior[self.scans == 0].sum()) > 0.02 * float(self.prior.sum()):
            return False
        for obj in self.sights:
            if obj not in self.reports and not self._acked(obj) and not self._dismissed(obj):
                return False
        return True

    def _fixed_goal(self, obs: NodeObs) -> tuple[int, float]:
        trail = self._usable_trail(obs)
        if self._pending() and self._sweep_finished(obs.t):
            return obs.trail, 0.0  # regroup at the trailhead to hand over reports
        arcs = link_arcs(self.brief)
        link = min(arcs[trail], self._limit(trail))
        staging = self.cfg.staging
        if staging == "relay":
            first = min(n.index for n in self.brief.nodes if n.sector == self.spec.sector)
            staging = "linked" if self.node != first else "forward"
        return trail, link if staging == "linked" else self._limit(trail)

    def _reach_value(
        self, points: np.ndarray, obs: NodeObs, wind: np.ndarray | None = None
    ) -> np.ndarray:
        wind = obs.wind if wind is None else wind
        mass = self._mass()
        count = min(40, mass.size)
        top = np.argpartition(-mass, count - 1)[:count]
        weights = mass[top]
        total = float(weights.sum())
        if total <= 0.0:
            return np.zeros(len(points))
        offset = self.cells[top][None, :, :] - points[:, None, :]
        distance = np.maximum(np.hypot(offset[..., 0], offset[..., 1]), 1.0)
        direction = offset / distance[..., None]
        along = direction @ wind
        root = np.sqrt(np.maximum(UAV_SPEED**2 - (float(wind @ wind) - along * along), 0.0))
        out = distance / np.maximum(along + root, 0.5)
        back = distance / np.maximum(root - along, 0.5)
        usable = self.cfg.return_margin * (out + back) + self.cfg.reserve_s + 60.0 <= UAV_ENDURANCE_S
        return (usable * weights).sum(axis=1) / total

    def _link_value(self, points: np.ndarray, obs: NodeObs) -> np.ndarray:
        reach = 0.9 * UGV_RANGE_M
        offset = points - self.brief.cc
        quality = self._link_quality(points)
        value = (np.hypot(offset[:, 0], offset[:, 1]) <= reach) * self._cc_quality(points)
        age = obs.t - self.peer_heard
        partners = self.is_ugv & (age <= self.cfg.route_fresh_s) & (
            (self.peer_route < self.route)
            | ((self.peer_route == self.route) & (np.arange(len(age)) < self.node))
        )
        partners &= np.isfinite(self.peer_route)
        partners[self.node] = False
        if partners.any():
            spots = self.peer_pos[partners]
            gaps = points[:, None, :] - spots[None, :, :]
            linked = np.hypot(gaps[..., 0], gaps[..., 1]) <= reach
            through = (linked * self._link_quality(spots)[None, :]).max(axis=1) * quality
            value = np.maximum(value, through)
        return value

    def _adaptive_goal(self, obs: NodeObs) -> tuple[int, float]:
        """Stay forward to support search unless carrying reports back is worth the lost time."""
        trail = self._usable_trail(obs)
        if trail != obs.trail:
            return trail, self._limit(trail)
        limit = self._limit(trail)
        arcs = np.append(np.arange(0.0, limit + 1.0, 200.0), [limit, obs.arc])
        arcs = arcs[np.abs(arcs - obs.arc) <= obs.travel_left]
        points = self.brief.trails[trail].at(arcs)
        link = self._link_value(points, obs)
        usable = np.flatnonzero(link >= 0.5)
        if usable.size:
            back = float(arcs[usable[int(np.argmin(np.abs(arcs[usable] - obs.arc)))]])
        else:
            back = 0.0
        if not self._pending() or self.route <= HOP_S:
            self._carrying = False
        elif not self._carrying:
            self._carrying = self._should_carry(obs, back)
        if self._carrying:
            return trail, back
        # Keep enough travel budget to bring reports back to the trailhead later.
        affordable = np.abs(arcs - obs.arc) + arcs <= obs.travel_left
        if not affordable.any():
            return trail, back
        reach = self._reach_value(points, obs)
        reach = np.where(affordable, reach, -1.0)
        best = reach >= float(reach.max()) - 0.02
        return trail, float(arcs[best].max())

    def _should_carry(self, obs: NodeObs, link_arc: float) -> bool:
        """Compare person-seconds saved by reporting now with those lost to slower search."""
        pending = self._pending()
        if not pending or self.route <= HOP_S:
            return False
        if self.cfg.coupled and self._peer_is_carrying(obs, pending):
            return False
        missing = max(self.brief.persons - self._known_persons(), 0)
        eta = abs(obs.arc - link_arc) / UGV_SPEED
        if missing == 0:
            return True
        total = float(self.prior.sum())
        searched = float(self.prior[self.scans > 0].sum()) / total
        if self._first_search_t is None:
            if searched <= 0.0:
                return False
            self._first_search_t = obs.t
        rate = searched / max(obs.t - self._first_search_t, 600.0)
        finish = (1.0 - searched) / max(rate, 1e-5)
        wait = max(finish, self.cfg.regroup_s - obs.t)  # without a trip, reports wait this long
        return obs.t >= self.cfg.regroup_s or len(pending) * (wait - eta) > missing * eta

    def _peer_is_carrying(self, obs: NodeObs, pending: list[int]) -> bool:
        bits = self._bits(pending)
        for j in self.ugv_ids.tolist():
            if j == self.node or obs.t - self.peer_heard[j] > self.cfg.route_fresh_s:
                continue
            plan = self._ugv_plans.get(j)
            if plan is not None and plan[2] < plan[1] - 50.0 and self.peer_reports[j] & bits == bits:
                return True
        return False

    # Communication

    def _communicate(self, obs: NodeObs) -> tuple[Packet, ...]:
        if self.cfg.comm_adaptive:
            return self._adaptive_send(obs)
        return self._fixed_send(obs)

    def _bits(self, keys) -> int:
        bits = 0
        for key in keys:
            bits |= 1 << key
        return bits

    def _sight_bits(self) -> int:
        bits = 0
        for obj, entries in self.sights.items():
            for sensor, _ in entries:
                bits |= 1 << (obj * 4 + sensor)
        return bits

    def _packet(self, obs: NodeObs, scans=(), sights=(), reports=(), claims=(), **extra) -> Packet:
        adaptive = self.cfg.comm_adaptive
        ugv_plan = None
        if not self.is_uav:
            goal_trail, goal_arc = self._ugv_goal or (obs.trail, obs.arc)
            ugv_plan = (obs.trail, obs.arc, goal_arc if goal_trail == obs.trail else FORK_ARC_M)
        packet = Packet(
            sender=self.node,
            seq=self._seq,
            stamp=obs.t,
            pos=(float(obs.pos[0]), float(obs.pos[1])),
            route_s=self.route,
            free_docks=obs.free_docks,
            acks=self.acks,
            scans=tuple(scans),
            sights=tuple(sights),
            reports=tuple(reports),
            claims=tuple(claims),
            have_reports=self._bits(self.reports) if adaptive else 0,
            have_sights=self._sight_bits() if adaptive else 0,
            intent=self._intent if self.cfg.coupled else None,
            ugv_plan=ugv_plan,
            **extra,
        )
        self._seq += 1
        self._last_send = obs.t
        return packet

    def _own_claim(self) -> ClaimRecord | None:
        if self._plan is None or self._plan.key < 0:
            return None
        return self.claims.get(self._plan.key)

    def _open_sights(self) -> list[SightRecord]:
        records = []
        for obj, entries in self.sights.items():
            if not self._acked(obj):
                records.extend(entries.values())
        return records

    def _take_scans(self, limit: int) -> list[tuple[int, int]]:
        taken = []
        while self._changed and len(taken) < limit:
            cell = self._changed.popleft()
            self._changed_set.discard(cell)
            taken.append((cell, int(self.scans[cell])))
        return taken

    def _fixed_send(self, obs: NodeObs) -> tuple[Packet, ...]:
        if obs.t + 1e-9 < self._next_send:
            return ()
        self._next_send = obs.t + self.cfg.fixed_period_s
        budget = self.cfg.max_packet_bytes - HEADER_BYTES - POSITION_BYTES
        budget -= (self.acks.bit_length() + 7) // 8

        pending = [self.reports[o] for o in self._pending()]
        records = self._open_sights()
        queue: list = pending + records
        reports, sights = [], []
        if queue:
            self._cursor %= len(queue)
            rotated = queue[self._cursor :] + queue[: self._cursor]
            for item in rotated:
                size = REPORT_BYTES if isinstance(item, ReportRecord) else SIGHT_BYTES
                if size > budget:
                    break
                budget -= size
                (reports if isinstance(item, ReportRecord) else sights).append(item)
            self._cursor += len(reports) + len(sights)

        claims = []
        own = self._own_claim()
        if own is not None and budget >= CLAIM_BYTES:
            claims.append(own)
            budget -= CLAIM_BYTES
        scans = self._take_scans(max(budget // SCAN_BYTES, 0))
        return (self._packet(obs, scans, sights, reports, claims),)

    def _adaptive_send(self, obs: NodeObs) -> tuple[Packet, ...]:
        if obs.t + 1e-9 < self._next_send:
            return ()
        cfg = self.cfg
        self._next_send = obs.t + DT_S
        fresh = (obs.t - self.peer_heard) <= cfg.peer_fresh_s
        fresh[self.node] = False
        if fresh.any():
            offset = self.peer_pos - obs.pos
            near = fresh & (np.hypot(offset[:, 0], offset[:, 1]) <= self.tx)
            reachable = np.flatnonzero(near).tolist()
        else:
            reachable = []
        # The command center never beacons often, so being in nominal range is reason to try.
        cc_in_range = float(np.hypot(*(obs.pos - self.brief.cc))) <= self.tx
        if (
            not reachable
            and not cc_in_range
            and self.route > HOP_S
            and obs.t - self._last_send < cfg.beacon_s
        ):
            return ()

        items: list[tuple[float, int, str, object]] = []
        own_gap = float(np.hypot(*(obs.pos - self.brief.cc)))
        for obj in self._pending():
            if obs.t - self._sent_at.get(("r", obj), -INF) < cfg.retry_s:
                continue
            lacking = [j for j in reachable if not (self.peer_reports[j] >> obj) & 1]
            if not lacking and self.route > HOP_S and not cc_in_range:
                continue
            gain = cfg.report_copy_gain
            if cc_in_range or self.route <= HOP_S or any(self.peer_route[j] < self.route for j in lacking):
                gain = cfg.report_gain
            elif cfg.coupled:
                for j in lacking:
                    intent = self.peer_intent[j]
                    if not np.isnan(intent[0]) and np.hypot(*(intent - self.brief.cc)) < own_gap - 500.0:
                        gain = cfg.report_gain
                        break
            items.append((gain / REPORT_BYTES, REPORT_BYTES, "report", self.reports[obj]))

        if reachable:
            for record in self._open_sights():
                key = ("s", record.obj * 8 + record.sensor)
                if obs.t - self._sent_at.get(key, -INF) < cfg.retry_s:
                    continue
                wanted = False
                for j in reachable:
                    if (self.peer_sights[j] >> (record.obj * 4 + record.sensor)) & 1:
                        continue
                    if record.sensor >= NOT_SEEN_OFFSET or self._sensors[j] - {record.sensor}:
                        wanted = True
                        break
                if wanted:
                    items.append((cfg.sight_gain / SIGHT_BYTES, SIGHT_BYTES, "sight", record))

        items.sort(key=lambda item: -item[0])
        budget = cfg.max_packet_bytes - HEADER_BYTES - POSITION_BYTES
        budget -= 3 * ((self.acks.bit_length() + 7) // 8)
        value, reports, sights = 0.0, [], []
        for density, size, kind, item in items:
            if size > budget:
                continue
            budget -= size
            value += density * size
            (reports if kind == "report" else sights).append(item)

        claims = []
        own = self._own_claim()
        if own is not None and reachable and own.key != self._sent_claim and budget >= CLAIM_BYTES:
            claims.append(own)
            budget -= CLAIM_BYTES
            value += cfg.claim_gain

        scan_count = 0
        if reachable and self._changed:
            scan_count = min(len(self._changed), max(budget // SCAN_BYTES, 0), 30)
            value += cfg.scan_gain * scan_count

        ack_news = any(self.acks & ~self.peer_acks[j] for j in reachable)
        if ack_news:
            value += 0.3
        if obs.t - self._last_send >= cfg.beacon_s:
            value += 1.0

        size = HEADER_BYTES + POSITION_BYTES + 40
        size += sum(REPORT_BYTES for _ in reports) + SIGHT_BYTES * len(sights)
        size += CLAIM_BYTES * len(claims) + SCAN_BYTES * scan_count
        if value < cfg.cost_per_byte * size:
            return ()

        for report in reports:
            self._sent_at[("r", report.obj)] = obs.t
        for record in sights:
            self._sent_at[("s", record.obj * 8 + record.sensor)] = obs.t
        if claims:
            self._sent_claim = claims[0].key
        scans = self._take_scans(scan_count)
        return (self._packet(obs, scans, sights, reports, claims),)
