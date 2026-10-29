"""Actuator-driven UR5e / UR3e approach, grasp, lift, lower and release with the 3-finger gripper.

Run with ``python -m fastgripper_sim.tri_arm_demo --arm ur5e --output outputs/tri-ur5e --render``.
The bundled tri-gripper asset (``tri_gripper_v1_1``) is mounted at its CAD flange
pose: the adapter's UR face sits on the arm's ``attachment_site``. The arm moves
only through its joint servos and the gripper only through its worm motor; the
cylinder is free. This is an ideal joint-servo simulation, not a UR controller
emulator. No hardware connection is opened.
"""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .arm_demo import (ARM_SETTINGS, DURATION, LIFT_HEIGHT, PHASES, ArmTrajectory, ContactAudit,
                       _absolute_asset_files, _merge)
from .assets import asset_path
from .controller import ControllerConfig
from .fingers import NFingerController
from .fixture import ensure_valid_state, physics_batch

BUNDLE = "tri_gripper_v1_1"
# Approach direction of the bundle's mount frame (+X) onto the UR tool axis (+Z): Ry(-90 deg).
MOUNT_TO_ATTACHMENT = np.array([math.cos(-math.pi / 4), 0., math.sin(-math.pi / 4), 0.])
BLOCK_RADIUS, BLOCK_HALF_HEIGHT, BLOCK_MASS = .02, .02, .05


def bundle_dir(bundle: Path | str | None = None) -> Path:
    """The tri-gripper asset directory: the installed bundle by default, or an explicit bundle directory."""
    if bundle is None:
        return asset_path("model.xml", model=BUNDLE).parent
    directory = Path(bundle).resolve()
    if not (directory / "model.xml").is_file() or not (directory / "manifest.json").is_file():
        raise FileNotFoundError(f"Not a tri-gripper bundle directory: {directory}")
    return directory


def bundle_files_sha256(directory: Path) -> dict[str, str]:
    """Hashes of the gripper bundle files the arm model loads (model.xml and its meshes), by relative path."""
    names = ["model.xml", *sorted(p.relative_to(directory).as_posix() for p in (directory / "meshes").glob("*.obj"))]
    return {name: hashlib.sha256((directory / name).read_bytes()).hexdigest() for name in names}


def _vector(element: ET.Element, key: str, default: str) -> np.ndarray:
    return np.array([float(v) for v in element.get(key, default).split()])


def mount_pose(bundle_root: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    """gripper_mount pose in the UR attachment frame, from the bundle's flange (mount_target) pose."""
    target = bundle_root.find(".//worldbody/body[@name='mount_target']")
    mount = bundle_root.find(".//worldbody/body[@name='gripper_mount']")
    inverse = np.zeros(4)
    mujoco.mju_negQuat(inverse, _vector(target, "quat", "1 0 0 0"))
    relative_pos, relative_quat = np.zeros(3), np.zeros(4)
    mujoco.mju_rotVecQuat(relative_pos, _vector(mount, "pos", "0 0 0") - _vector(target, "pos", "0 0 0"), inverse)
    mujoco.mju_mulQuat(relative_quat, inverse, _vector(mount, "quat", "1 0 0 0"))
    pos, quat = np.zeros(3), np.zeros(4)
    mujoco.mju_rotVecQuat(pos, relative_pos, MOUNT_TO_ATTACHMENT)
    mujoco.mju_mulQuat(quat, MOUNT_TO_ATTACHMENT, relative_quat)
    return pos, quat


def _numbers(values) -> str:
    return " ".join(f"{float(v):.12g}" for v in values)


def make_tri_arm_model(*, arm: str = "ur5e", object_xy: tuple[float, float] | None = None,
                       bundle: Path | str | None = None) -> mujoco.MjModel:
    """Compose the UR arm and the bundled tri-gripper in memory; no absolute paths are exported."""
    if arm not in ARM_SETTINGS:
        raise ValueError(f"Unsupported arm: {arm}")
    settings = ARM_SETTINGS[arm]
    table_top = settings["table_top"]
    object_xy = object_xy or (settings["object_x"], 0.)
    arm_path = asset_path(f"{arm}.xml", model=arm)
    root = ET.parse(arm_path).getroot()
    compiler = root.find("compiler")
    if compiler.get("angle") != "radian":
        raise ValueError(f"{arm} asset must compile with angle='radian' to share the gripper's joint ranges")
    _absolute_asset_files(root, arm_path.parent, compiler.get("meshdir", ""))
    compiler.attrib.pop("meshdir", None)
    compiler.set("inertiafromgeom", "false")
    root.set("model", f"{settings['label']} with 3-finger tri-gripper")
    for keyframe in root.findall("keyframe"):
        root.remove(keyframe)

    bundle_path = bundle_dir(bundle) / "model.xml"
    bundle = ET.parse(bundle_path).getroot()
    _absolute_asset_files(bundle, bundle_path.parent)
    # Bundle defaults are unnamed; namespace geom/joint/site defaults under class "tri" so they
    # never become the arm's root defaults (which would disable UR collision proxies).
    defaults = root.find("default")
    if defaults is None:
        defaults = ET.SubElement(root, "default")
    tri_class = ET.SubElement(defaults, "default", {"class": "tri"})
    for child in bundle.find("default"):
        (defaults if child.tag == "equality" else tri_class).append(copy.deepcopy(child))
    equality = bundle.find("equality")
    for weld in equality.findall("weld[@name='fixture_weld']"):
        equality.remove(weld)
    for tag in ("asset", "custom", "equality", "tendon", "actuator", "contact"):
        element = bundle.find(tag)
        if element is not None:
            _merge(root, element)

    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.attrib.update(timestep="0.00005", gravity="0 0 -9.81", integrator="implicitfast",
                         solver="Newton", iterations="100", tolerance="1e-10",
                         cone="elliptic", impratio="10", noslip_iterations="3")
    wrist = root.find(".//body[@name='wrist_3_link']")
    attachment = wrist.find("site[@name='attachment_site']")
    flange = ET.SubElement(wrist, "body", name="tool_flange",
                           pos=attachment.get("pos", "0 0 0"), quat=attachment.get("quat", "1 0 0 0"))
    gripper = copy.deepcopy(bundle.find(".//worldbody/body[@name='gripper_mount']"))
    for free in gripper.findall("freejoint"):
        gripper.remove(free)
    pos, quat = mount_pose(bundle)
    gripper.set("pos", _numbers(pos))
    gripper.set("quat", _numbers(quat))
    gripper.set("childclass", "tri")
    flange.append(gripper)

    world = root.find("worldbody")
    x, y = object_xy
    ET.SubElement(world, "light", pos="0.3 -0.7 1.8", dir="0 0 -1", diffuse="0.7 0.7 0.7")
    ET.SubElement(world, "geom", name="floor", type="plane", size="1.2 1.2 .01", rgba=".12 .17 .23 1",
                  contype="4", conaffinity="3")
    table_half_width = .18 if arm == "ur5e" else .12
    ET.SubElement(world, "geom", name="table", type="box", pos=f"{x} {y} {table_top / 2}",
                  size=f"{table_half_width} .18 {table_top / 2}", rgba=".32 .38 .43 1", contype="4", conaffinity="3",
                  friction=".5 .001 .0001")
    block = ET.SubElement(world, "body", name="test_block", pos=f"{x} {y} {table_top + BLOCK_HALF_HEIGHT}")
    ET.SubElement(block, "freejoint", name="block_free")
    radial = BLOCK_MASS * (3 * BLOCK_RADIUS ** 2 + (2 * BLOCK_HALF_HEIGHT) ** 2) / 12
    axial = BLOCK_MASS * BLOCK_RADIUS ** 2 / 2
    ET.SubElement(block, "inertial", mass=str(BLOCK_MASS), pos="0 0 0", diaginertia=_numbers((radial, radial, axial)))
    # Fingertip and table contact come only from the bundle's explicit pairs. conaffinity 1 lets the
    # UR collision proxies (contype 1) touch the block, so the contact audit can flag arm-block contact;
    # gripper geoms (0/0) and the table (contype 4) still reach it only through the pairs.
    ET.SubElement(block, "geom", name="test_block_geom", type="cylinder",
                  size=f"{BLOCK_RADIUS} {BLOCK_HALF_HEIGHT}", rgba=".94 .64 .25 1", contype="0", conaffinity="1")
    ET.SubElement(block, "site", name="object_center", size=".001", group="3")
    ET.SubElement(root, "statistic", center=".25 0 .34", extent="1.15")
    visual = root.find("visual")
    if visual is None:
        visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1100", offheight="850")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def grasp_flange_height(model: mujoco.MjModel, arm: str) -> float:
    offset = float(model.numeric("flange_above_object_center_m").data[0])
    return ARM_SETTINGS[arm]["table_top"] + BLOCK_HALF_HEIGHT + offset


class TriContactAudit(ContactAudit):
    """Contact audit whose task contacts are block-table and block-fingertip."""

    def __init__(self, model: mujoco.MjModel, finger_geoms: tuple[str, ...]):
        self.model = model
        self.pairs: dict[tuple[int, int], dict] = {}
        self.force = np.zeros(6)
        block = model.geom("test_block_geom").id
        self.expected = {tuple(sorted((block, model.geom(name).id))) for name in ("table", *finger_geoms)}


class TriArmDemo:
    duration = DURATION

    def __init__(self, *, arm: str = "ur5e", seed: int = 0, randomize: bool = False, force: float = 30.,
                 bundle: Path | str | None = None):
        if not math.isfinite(force) or not 1 <= force <= 100:
            raise ValueError("force must be in 1..100 percent")
        if arm not in ARM_SETTINGS:
            raise ValueError(f"Unsupported arm: {arm}")
        self.arm = arm
        rng = np.random.default_rng(seed)
        self.object_xy = (ARM_SETTINGS[arm]["object_x"] + (rng.uniform(-.015, .015) if randomize else 0.),
                          rng.uniform(-.02, .02) if randomize else 0.)
        self.bundle = bundle_dir(bundle)
        self.model = make_tri_arm_model(arm=arm, object_xy=self.object_xy, bundle=self.bundle)
        self.data = mujoco.MjData(self.model)
        self.controller = NFingerController(self.model, self.data, ControllerConfig.from_model(self.model))
        self.trajectory = ArmTrajectory(self.model, self.object_xy, arm=arm,
                                        grasp_flange_z=grasp_flange_height(self.model, arm))
        self.force = force
        self.open_joints = self._open_joint_values(self.bundle)
        self.reset()

    @staticmethod
    def _open_joint_values(directory: Path) -> dict[str, float]:
        """Gripper joint angles of the bundle's 'open' keyframe, keyed by joint name."""
        bundle = mujoco.MjModel.from_xml_path(str(directory / "model.xml"))
        data = mujoco.MjData(bundle)
        mujoco.mj_resetDataKeyframe(bundle, data, bundle.key("open").id)
        return {bundle.joint(j).name: float(data.qpos[bundle.jnt_qposadr[j]]) for j in range(bundle.njnt)
                if bundle.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE}

    def reset(self) -> None:
        """The only assignment to the live arm/gripper/object joint configuration."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.trajectory.qpos] = self.trajectory.target(1.)
        for name, value in self.open_joints.items():
            self.data.qpos[self.model.joint(name).qposadr[0]] = value
        mujoco.mj_forward(self.model, self.data)
        self.controller.reset()
        self.controller.set_enabled(True)
        self.controller.command(position_pct=0., speed_pct=100., force_pct=self.force)
        self.trajectory.update(self.data, 1.)
        mujoco.mj_forward(self.model, self.data)
        self.initial_object_height = float(self.data.body("test_block").xpos[2])
        self.phase_index = -1
        self.phase = "SETTLE"
        self.lift_fraction = 1.

    def update(self, dt: float) -> None:
        remaining = min(float(self.data.time), DURATION - 1e-9)
        previous_lift, lift_velocity = 1., 0.
        for index, (name, seconds, lift, command) in enumerate(PHASES):
            if remaining < seconds:
                alpha = np.clip(remaining / seconds, 0., 1.)
                smooth = alpha * alpha * (3 - 2 * alpha)
                self.lift_fraction = previous_lift + (lift - previous_lift) * smooth
                lift_velocity = (lift - previous_lift) * 6 * alpha * (1 - alpha) / seconds
                if self.phase_index != index:
                    self.phase_index, self.phase = index, name
                    if command is not None:
                        self.controller.command(position_pct=command, speed_pct=100., force_pct=self.force)
                break
            remaining -= seconds
            previous_lift = lift
        self.trajectory.update(self.data, self.lift_fraction, lift_velocity)
        self.controller.update(dt)

    def snapshot(self) -> dict:
        state = self.controller.snapshot()
        target = np.array([*self.object_xy, self.trajectory.grasp_flange_z + self.lift_fraction * LIFT_HEIGHT])
        closure = max(np.linalg.norm(self.data.site(f"tip{k}_tpu2").xpos - self.data.site(f"rocker{k}_tpu2").xpos)
                      for k in range(self.controller.finger_count))
        return {"time_s": float(self.data.time), "phase": self.phase,
                "object_rise_m": state["object_height_m"] - self.initial_object_height,
                "object_height_m": state["object_height_m"], "aperture_m": state["aperture_m"],
                "finger_forces_n": state["contact_normal_force_n_by_finger"],
                "motor_torque_nm": state["motor_torque_nm"], "object_state": state["object_state"],
                "flange_position_error_m": float(np.linalg.norm(self.data.site("attachment_site").xpos - target)),
                "max_closure_error_m": float(closure),
                "arm_position_rad": self.data.qpos[self.trajectory.qpos].tolist(),
                "arm_torque_nm": self.data.actuator_force[self.trajectory.actuators].tolist()}


def acceptance(samples: list[dict], contact_pairs: list[dict], warnings: int) -> bool:
    """Grasp/lift/release acceptance shared by run_demo and media rendering."""
    held = [s for s in samples if s["phase"] == "RAISED HOLD" and s["time_s"] >= 10.5]
    final = samples[-1]
    return bool(held and min(s["object_rise_m"] for s in held) > .08
                and min(min(s["finger_forces_n"]) for s in held) > .1
                and abs(final["object_rise_m"]) < .002
                and sum(final["finger_forces_n"]) < .01
                and all(pair["task_contact"] for pair in contact_pairs)
                and warnings == 0 and max(s["max_closure_error_m"] for s in samples) < 5e-5)


def run_demo(*, output: Path | None = None, render: bool = False, arm: str = "ur5e", seed: int = 0,
             randomize: bool = False, fps: int = 15, bundle: Path | str | None = None) -> dict:
    if not 1 <= fps <= 60:
        raise ValueError("fps must be in 1..60")
    if render and output is None:
        raise ValueError("Rendering needs an output prefix")
    demo = TriArmDemo(arm=arm, seed=seed, randomize=randomize, bundle=bundle)
    model, data = demo.model, demo.data
    batch, _ = physics_batch(model)
    dt = float(model.opt.timestep)
    contact_audit = TriContactAudit(model, demo.controller.finger_geoms)
    samples, frames, preview = [], [], None
    renderer = None
    label = ARM_SETTINGS[arm]["label"]
    if render:
        from PIL import Image, ImageDraw, ImageFont
        width, height = 1100, 850
        renderer = mujoco.Renderer(model, width=width, height=height)
        camera, options = mujoco.MjvCamera(), mujoco.MjvOption()
        camera.lookat[:] = [ARM_SETTINGS[arm]["object_x"] * .56, 0, .29 if arm == "ur5e" else .24]
        camera.distance, camera.azimuth, camera.elevation = ARM_SETTINGS[arm]["camera_distance"], 135, -23
        options.sitegroup[:] = 0
        options.geomgroup[2] = 1  # UR visual meshes use group 2.
        options.geomgroup[3] = 0  # Hide UR collision proxies and reference sites.
        title_font, font = ImageFont.load_default(size=21), ImageFont.load_default(size=16)
    started = time.perf_counter()
    try:
        for frame in range(round(DURATION * fps)):
            remaining = max(0, round(((frame + 1) / fps - float(data.time)) / dt))
            while remaining:
                count = min(batch, remaining)
                demo.update(count * dt)
                mujoco.mj_step(model, data, nstep=count)
                contact_audit.update(data)
                remaining -= count
            ensure_valid_state(data)
            snap = demo.snapshot()
            samples.append(snap)
            if renderer:
                renderer.update_scene(data, camera=camera, scene_option=options)
                frame_image = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame_image)
                draw.rectangle((0, 0, width, 76), fill="#132233")
                draw.text((18, 10), f"{label} + Tri-gripper | Actuator-driven grasp and lift", font=title_font, fill="#f5f7fa")
                draw.text((18, 45), "Joint servos + worm motor + contact dynamics | CAD flange mount; provisional physical parameters",
                          font=font, fill="#b8cbdc")
                draw.rectangle((0, height - 82, width, height), fill="#132233")
                draw.text((18, height - 72), f"{snap['phase']} | object rise {snap['object_rise_m']*1000:.1f} mm | "
                          f"aperture {snap['aperture_m']*1000:.1f} mm", font=font, fill="#f5f7fa")
                draw.text((18, height - 46), "Finger contact " + " / ".join(f"{f:.2f}" for f in snap["finger_forces_n"])
                          + f" N | motor {snap['motor_torque_nm']:+.3f} N m", font=font, fill="#b4e3d7")
                draw.text((18, height - 23), "The object is free: no object attachment or pose playback.", font=font, fill="#b8cbdc")
                if snap["phase"] == "RAISED HOLD":
                    preview = frame_image.copy()
                frames.append(frame_image.quantize(colors=160))
    finally:
        if renderer:
            renderer.close()
    held = [s for s in samples if s["phase"] == "RAISED HOLD" and s["time_s"] >= 10.5]
    final = samples[-1]
    warnings = sum(int(w.number) for w in data.warning)
    max_closure = max(s["max_closure_error_m"] for s in samples)
    success = acceptance(samples, contact_audit.summary(), warnings)
    pos, quat = mount_pose(ET.parse(demo.bundle / "model.xml").getroot())
    result = {"schema_version": 1, "arm": label, "gripper": "Tri-gripper v1.1 asset",
              "success": success, "seed": seed,
              "arm_source_commit": json.loads(asset_path("manifest.json", model=arm).read_text())["commit"],
              "table_top_m": ARM_SETTINGS[arm]["table_top"], "object_xy_m": list(demo.object_xy),
              "object": {"shape": "cylinder", "radius_m": BLOCK_RADIUS, "height_m": 2 * BLOCK_HALF_HEIGHT,
                         "mass_kg": BLOCK_MASS},
              "duration_s": DURATION, "timestep_s": dt, "wall_seconds": time.perf_counter() - started,
              "mount_status": "CAD adapter stack (26.9 mm, hex peg seated); not a measured installation transform.",
              "mount_reference_frame": "Menagerie attachment_site" if arm == "ur5e" else "UR tool0, aliased as attachment_site",
              "attachment_to_gripper_translation_m": pos.tolist(),
              "attachment_to_gripper_quaternion_wxyz": quat.tolist(),
              "grasp_flange_height_m": demo.trajectory.grasp_flange_z,
              "bundle_files_sha256": bundle_files_sha256(demo.bundle),
              "finger_count": demo.controller.finger_count,
              "max_object_rise_m": max(s["object_rise_m"] for s in samples),
              "minimum_raised_hold_rise_m": min((s["object_rise_m"] for s in held), default=0.),
              "minimum_raised_hold_finger_force_n": min((min(s["finger_forces_n"]) for s in held), default=0.),
              "max_flange_position_error_m": max(s["flange_position_error_m"] for s in samples),
              "max_abs_arm_torque_nm": [max(abs(s["arm_torque_nm"][joint]) for s in samples) for joint in range(6)],
              "arm_actuator_force_limits_nm": model.actuator_forcerange[demo.trajectory.actuators].tolist(),
              "max_closure_error_m": max_closure,
              "contact_audit_interval_s": batch * dt,
              "contact_pairs": contact_audit.summary(),
              "warning_count": warnings, "final": final, "samples": samples}
    if output:
        output = Path(output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n")
        if frames:
            delays = [10 * (round((i + 1) * 100 / fps) - round(i * 100 / fps)) for i in range(len(frames))]
            frames[0].save(output.with_suffix(".gif"), save_all=True, append_images=frames[1:], duration=delays, loop=0,
                           optimize=False)
            (preview or frames[-1]).save(output.with_suffix(".png"))
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm", choices=tuple(ARM_SETTINGS), default="ur5e")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--randomize", action="store_true", help="Seeded small object-position variation")
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--bundle", type=Path, help="tri-gripper bundle directory (default: the installed asset)")
    args = parser.parse_args()
    result = run_demo(output=args.output or Path("outputs") / f"tri-{args.arm}", render=args.render,
                      arm=args.arm, seed=args.seed, randomize=args.randomize, fps=args.fps, bundle=args.bundle)
    print(json.dumps({k: v for k, v in result.items() if k not in ("samples", "final")}, indent=2))
    if not result["success"]:
        raise SystemExit("Tri-gripper arm grasp/lift/release validation failed; see the telemetry")


if __name__ == "__main__":
    main()
