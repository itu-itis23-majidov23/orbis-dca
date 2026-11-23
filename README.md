# ORBİS-DCA

Research simulator for distributed collaborative autonomy, demonstrated on orbital
infrastructure assembly. This repository currently contains **Phase 1**: a lightweight,
reproducible three-robot mission with simulated communications.

## Run it

```bash
uv sync --extra dev
uv run orbis-dca run degraded --seed 0
uv run orbis-dca batch --seeds 20 --out results/phase1_baseline.json
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run --extra dev pytest -q
```

The pytest variable stops a system-wide ROS 2 install from injecting its plugins.

## The mission

A free-flyer, a manipulator, and an inspector complete five dependent tasks: inspect the
interface, transport the component, align it, secure it, and verify the installation.

Robots act only on their own state and on messages they receive. Ground truth stays in
`World`, and the `blackout` scenario confirms this: with no messages, the team stalls
before the joint work instead of finishing through shared hidden state.

| Scenario | Communications | Disturbance |
| --- | --- | --- |
| `nominal` | 40 m range, 1% loss, 50 ms latency, 8 kB/s | None |
| `disturbed` | Same as nominal | Carrier is knocked off position during alignment |
| `degraded` | 14 m range, 20% loss, +40% when occluded, 250 ms latency, 1.2 kB/s, 8 s outage | Same knock |
| `blackout` | No messages delivered | None |

## Code map

| File | Responsibility |
| --- | --- |
| `src/orbis_dca/scenario.py` | Robots, tasks, structure, and network presets |
| `src/orbis_dca/world.py` | Ground-truth physics, task progress, and safety accounting |
| `src/orbis_dca/comms.py` | Bandwidth, delay, loss, occlusion, range, and outages |
| `src/orbis_dca/policy.py` | Baseline decentralized auction and contact safety gate |
| `src/orbis_dca/sim.py` | Episode loop and trajectory hash |

## Limitations

- The coordination policy is a **conventional baseline** with fixed-rate full-state
  broadcast. The joint action-communication algorithm is Phase 2 and is not implemented.
- Robots are point masses with idealized self-localization. There is no MuJoCo physics,
  manipulation, or adhesion model yet.
- Network parameters are engineering assumptions, not measurements of a real radio.
- The safety gate reduces unsafe contact but does not eliminate it, because a robot cannot
  react to a disturbance until the news reaches it.
- Three agents say nothing yet about scaling to the tens or hundreds Unison targets.
