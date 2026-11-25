# ORBİS walking arm: assembled model

Made by `scripts/make_robot_model.py` from the parts in `../station_parts.blend`
(`scripts/station_assets.py`). The arm poses come from the simulator's kinematics, so this is
the arm the simulation moves. It is a concept design for visualisation, not a validated
mechanical design.

| File | What it is |
| --- | --- |
| `end_module_retracted.stl` | Foot, wrist and gripper, gripper stowed in the bore |
| `end_module_extended.stl` | The same with the gripper pushed 60 mm out through the face, fingers open |
| `robot_standing.stl` | Whole arm, both feet latched on floor discs 0.5 m apart |
| `robot_reaching.stl` | Whole arm, foot B lifted 0.3 m with its gripper out |
| `orbis_robot.blend` | All four assemblies with materials, side by side |
| `overview.jpg` | All previews on one page |
| `section_*.jpg` | Half-section views: pole rings, coil, open bore, actuator, folded and open gripper |
| `unfold_sequence.jpg` | Stowed; pushed out with the fingers half open; fully open |
| `*.jpg` | Other preview renders |

STL files here are in millimetres. The single parts in `../stl/` are in metres, in the frames
the simulator uses (each foot's magnetic face at z = 0).

The foot:

- **Magnetic ring:** outer pole ring (r 78-90 mm), coil (r 66-78 mm) and inner pole ring
  (r 58-66 mm). Flux closes through the steel disc under the ring, so the centre carries no
  magnetic load.
- **Open bore:** 111 mm across, through the face.
- **Linear actuator:** a lead screw and two guide rods run from a carriage plate up through the
  actuator deck into the wrist, where the motor and nut sit. Stroke 60 mm.
- **Gripper:** two-finger parallel gripper with folding fingers 40 mm long. Stowed, the fingers
  fold flat under the jaw rail, pointing at the centre, so their length is set by the bore's
  diameter rather than the foot's 60 mm height. Once the carriage has pushed the hinges out of
  the face, a small motor in each hinge swings its finger 90 degrees down; the sweep stays
  inside the bore's footprint. The jaws ride one rail and close symmetrically, with 72 mm
  between the pads when fully open. A palm camera sits between the jaws. The hinge drive is a
  modelling choice; a spring hinge with a latch would also work.
- The fastener and camera heads mount to the same carriage.
