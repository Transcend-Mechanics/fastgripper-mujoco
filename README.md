# FastGripper MuJoCo

Use FastGripper in MuJoCo: simulate contact-driven grasps, attach the gripper to
a robot, and train policies through Python. The `fastgripper-sim` package bundles
the models, controller and examples needed to run without CAD software.

![FastGripper v1.1 opening and closing in MuJoCo](docs/media/gripper-v1.1.gif)

*v1.1 stock metal tips · torque-driven MuJoCo motion · provisional 3–104 mm command range*

[View the worm and wheels in motion](docs/media/gripper-v1.1-drive.gif) in a
cutaway with the housing ghosted. The normal model retains the opaque housing.
Gear visuals follow the simulated joints; transmission forces use effective
20:1 coupling with provisional backlash and friction.

The package defaults to the **hardware v1.0 simulation baseline** and adds
explicit **v1.1** selection with separate carriers and rigid `stock-metal`
fingertips. Software, assets and hardware have separate versions; see
[model selection](docs/models.md) and [versions and releases](docs/releases.md).
The bundled trained policy remains v1.0-only. TPU Fin Ray geometry and compliant
tip physics are not included in this package.

## Chomper T-155 Rev 7

![A simulated UR5e closing the Chomper around a cube, lifting it, moving it sideways and releasing it onto the target](docs/media/chomper-t155-r7-pick-place.gif)

The Chomper is a parallel gripper with 155.5 mm of modeled jaw travel. The
public model includes the solid housing, wrist flange, external linkage arms,
fingers and pads. In the animation, the UR5e carries a free 50 g cube using
contact between the pads and the cube. The simulated tool mass is 1.35 kg.

Open the standalone XML in MuJoCo and move `opening` between 0 (closed) and
1 (open). Read `gap_m` for the actual distance between the pads in metres.

[Download the MuJoCo XML](https://raw.githubusercontent.com/Transcend-Mechanics/fastgripper-mujoco/main/models/chomper-t155-r7/chomper-t155-r7-public.xml) · [Download the URDF and meshes](https://raw.githubusercontent.com/Transcend-Mechanics/fastgripper-mujoco/main/models/chomper-t155-r7/chomper-t155-r7-public.zip) · [Mounting and control guide](models/chomper-t155-r7/README.md)

## Tri-Gripper

![Tri-Gripper on a UR5e grasping, lifting and releasing a free cylinder in MuJoCo](docs/media/tri-gripper-ur5e.gif)

*Tri-Gripper v1.1 on a UR5e · real contact simulation · the arm moves only through its joint servos, the gripper only through its motor*

The **Tri-Gripper** is a separate 3-finger compliant gripper. One motor drives a
19:1 worm and three geared cranks. Each finger is a parallelogram linkage, so
its pad translates without tilting. The TPU flexure hinges are modelled as pins
with pseudo-rigid-body torsion springs. Select it with `hardware="tri-v1.1"`:

```python
from fastgripper_sim.models import load_model
model = load_model(hardware="tri-v1.1", scene=True)   # gripper above a 40 mm test cylinder
```

```sh
uv run --locked python -m fastgripper_sim.variant_demo --hardware tri-v1.1 --render
uv run --locked python -m fastgripper_sim.tri_arm_demo --arm ur5e --render --output outputs/tri-ur5e
```

Use `fastgripper_sim.fingers.NFingerController` (the demos already do) to get
per-finger contact forces from `snapshot()`. The Tri-Gripper meshes are a
simplified exterior, and masses, flexure stiffness, friction and drive losses
are provisional estimates. The learning environment, two-finger arm demos and
URSim examples remain FastGripper-only.

## Start in five minutes

Install Python 3.12 and [uv](https://docs.astral.sh/uv/), then run these commands
from the repository root:

```sh
uv sync --locked
uv run --locked python -m fastgripper_sim.assets
uv run --locked python -m fastgripper_sim.demo
```

The last command runs a headless close, hold, lift, lower and release trial and
writes `outputs/grasp.json`. The block moves through contact and gravity. The
external fixture supplies the lift; the block is never attached to the fingers.

To watch or interact with the same simulation:

```sh
uv run --locked python -m fastgripper_sim.viewer --demo
uv run --locked python -m fastgripper_sim.demo --render
```

In the viewer, **G** grasps, **O** opens, **D** toggles the cycle, **M** toggles
the motor, **Space** pauses and **R** resets. On macOS the viewer launches through
MuJoCo's `mjpython`. Rendering produces `outputs/grasp.gif` and `outputs/grasp.png`.
Headless simulation and training do not need a viewer or rendering backend.

To run the v1.1 stock-tip configuration:

```sh
uv run --locked python -m fastgripper_sim.variant_demo --hardware v1.1 --tip stock-metal --viewer
```

Omit `--viewer` for a headless trial with hardware/tip provenance in its report,
or use `--render` to save a GIF and PNG. See the
[selection API and model limits](docs/models.md).

## Choose your next step

| Goal | Guide |
| --- | --- |
| Understand what the package simulates | [Runtime and limits](docs/runtime.md) |
| Select v1.0/v1.1/Tri-Gripper and a bundled tip | [Hardware and fingertip selection](docs/models.md) |
| Control the gripper or add it to your scene | [Python and scene integration](docs/integration.md) |
| Run a policy or train a new one | [Learning example](learning.md) |
| Use a UR5e or UR3e in MuJoCo | [Mounted arm examples](arm.md) |
| Exercise PolyScope and the FastGripper URCap | [Optional URSim integration](ursim.md) |
| Design or simulate custom fingertips | [Fingertip customization](docs/fingertips.md) |
| Install a wheel or pin a model version | [Installation](docs/installation.md) · [Releases](docs/releases.md) |

For policy training, call MuJoCo and the Python controller directly. URSim,
PolyScope and the URCap are optional application-integration tools.

## Model fidelity

The gripper has articulated linkages, explicit inertias, collision envelopes and
an effective motor/transmission model. The v1.1 visuals retain the real exterior
linkage profiles, worm, toothed wheels, bent gear housing and motor casing, with
assembly bores filled. The gear visuals rotate with the simulated mechanism;
forces use effective transmission coupling rather than tooth contacts.
Collision envelopes remain simplified. Motor response, mass, friction, backlash,
travel and contact parameters remain provisional. Simulation results are not
hardware payload, accuracy, force or power-off holding ratings. Bundled UR mounts
are provisional adapters. See [the model guide](assets/fastgripper/README.md).

## Use and contributions

The licensing split supports using the simulation and building compatible
fingertips while reserving the gripper's mechanical design. The licensor is
Transcend Mechanics, Inc. Read
[LICENSE](LICENSE), [code terms](LICENSE-CODE) and [asset/accessory terms](LICENSE-ASSETS)
for the applicable permissions and scope. Bundled robot models retain their own licenses.
For bug reports and changes, see [CONTRIBUTING.md](CONTRIBUTING.md).
