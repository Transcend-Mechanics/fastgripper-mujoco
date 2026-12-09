# Chomper T-155 Rev 7 public simulation model

Mount the tool at `ur_mount`. Its origin is on the wrist flange. Positive Z points from the wrist toward the fingertips, and X spans the jaws. The two pad face frames mark the centers of the inward gripping surfaces.

[Download the standalone MuJoCo XML](https://raw.githubusercontent.com/Transcend-Mechanics/fastgripper-mujoco/main/models/chomper-t155-r7/chomper-t155-r7-public.xml) · [Download the URDF, meshes and MuJoCo model](https://raw.githubusercontent.com/Transcend-Mechanics/fastgripper-mujoco/main/models/chomper-t155-r7/chomper-t155-r7-public.zip)

## MuJoCo

Open `chomper-t155-r7-public.xml` directly. This file embeds the tool geometry, the position actuator and the gap sensor. With MuJoCo installed, run the viewer in the directory containing the file.

```sh
python -m mujoco.viewer --mjcf=chomper-t155-r7-public.xml
```

In the Control panel, move `opening` between 0 for closed and 1 for fully open. This fraction advances the jaws along their curved path. Read `gap_m` for actual pad separation in metres, including when an object stops closure. To target a free-space width, convert it to the control value as below. Under load, a smaller target commands the pads to press on the object up to the simulated actuator limit.

```python
from math import asin, atan2, hypot

def opening_for_gap(width_m):
    a, b = 0.0022440497, 0.0799685203
    radius = hypot(a, b)
    if not 0 <= width_m <= 2 * (radius - a):
        raise ValueError("Width outside the public model's travel")
    angle = asin(min(1.0, (width_m / 2 + a) / radius)) - atan2(a, b)
    return min(1.0, angle / 1.54256749243)

# model and data are a MuJoCo model and its simulation state.
data.ctrl[model.actuator("opening").id] = opening_for_gap(0.040)
gap_m = data.sensor("gap_m").data[0]  # read after stepping the model
```

## URDF

Keep `gripper.urdf` and the eleven OBJ files together. Use an importer that supports revolute mimic joints. Command `jaw_sweep` in radians, from 0 to 1.54257. Multiply the normalized control above by 1.54256749243 to get the sweep angle. The five other moving joints follow it. Fixed frames `left_pad_face` and `right_pad_face` give the jaw opening by their separation. Configure a position controller and pad friction in the target simulator when using URDF.

## Model scope

The public tool uses the published preliminary **1.35 kg product mass** as the total at the wrist flange. The sheets give no separate adapter or cable allowance. [Spec sheet](https://docs.transcendmechanics.com/chomper/spec-sheet/) · [Datasheet](https://docs.transcendmechanics.com/chomper/datasheet/)

The housing follows the CAD exterior with the drill holes filled and a blind recess at the cable opening. Each side retains its two external linkage arms, shaped finger and contact pad. The housing is a single closed solid. Its linkage openings have blank backing surfaces. The external members, their joint axes and the 155.5 mm jaw opening can be inspected. The jaw actuator is a simulation control. Mass distribution, contact friction and actuator limits are estimates. MuJoCo uses convex mesh hulls for contact, so small recesses and interleaved linkage clearances are approximate for collision planning.
