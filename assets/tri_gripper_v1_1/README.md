# Tri-gripper v1.1 (MuJoCo asset 0.1.0)

A 3-finger compliant gripper: one motor drives a 19:1 single-start worm and
three worm-wheel cranks; each finger is a parallelogram four-bar whose tip
translates without rotating. The TPU notch flexures are modelled as pins with
PRBM torsion springs.

## Run

```sh
python -m fastgripper_sim.demo --model assets/tri_gripper_v1_1/scene.xml
python -m fastgripper_sim.viewer --model assets/tri_gripper_v1_1/scene.xml
python -m fastgripper_sim.tri_arm_demo --arm ur5e --output outputs/tri-ur5e --render
```

`scene.xml` hangs the gripper from a mocap fixture (`mount_target`) above a free
40 mm test cylinder. The only actuator is `worm_motor`; drive it through
`fastgripper_sim.fingers.NFingerController` (a `GripperController` that reads
the three fingers the model declares in `finger_contact_geoms` /
`finger_contact_sites`); the `demo` and `viewer` modules use it. Its
`snapshot()` reports per-finger normal forces (`contact_normal_force_n_by_finger`)
and an inscribed-circle `aperture_m`.
The plain `GripperController` keeps the released two-finger readout: on this
model it reports 0 N and no aperture, so always use `NFingerController`.

## Geometry

Visual meshes (37 files) are a simplified exterior: link outlines
extruded without holes or pockets, convex flexure straps, plain cylinders for
the worm and a smooth disc over the gear teeth. Physics (joints, PRBM springs,
masses, contact pads) is identical to the detailed model. Visual geometry has contacts
disabled; contact comes from the fingertip pads and explicit contact pairs.

## License

The Simulation and Accessory License in LICENSE covers this model.
See the root LICENSE for the separate software and model scopes.

## Limitations

Provisional simulation: CAD-derived kinematics and stops; estimated print-aware masses; PRBM flexure springs from nominal TPU 95A; borrowed friction and drive losses. Not a calibrated force or payload prediction. The gym environment, the two-finger UR arm demos and the URSim
scenes in this runtime support the two-finger gripper only; use
`fastgripper_sim.tri_arm_demo` for this gripper on a UR arm.
