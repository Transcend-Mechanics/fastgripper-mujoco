"""Model-declared N-finger readout on top of the unchanged two-finger controller.

A model declares its fingers with MJCF custom texts::

    <text name="finger_contact_geoms" data="tip0_contact tip1_contact tip2_contact"/>
    <text name="finger_contact_sites" data="tip0_contact_surface tip1_contact_surface tip2_contact_surface"/>

Models without them use the FastGripper's two legacy fingers. `NFingerController`
is a `GripperController` whose snapshot keeps every base key and value for
two-finger models and adds per-finger keys; for other finger counts it reports
the declared fingers instead of the legacy names (which would read 0 N).
"""
from __future__ import annotations

import mujoco
import numpy as np

from .controller import ControllerConfig, GripperController, contact_normal_forces
from .fixture import status_lines as two_finger_status_lines

LEGACY_GEOMS = ("finger_positive_contact", "finger_negative_contact")
LEGACY_SITES = ("finger_positive_contact_surface", "finger_negative_contact_surface")


def model_text(model: mujoco.MjModel, name: str, default: str | None = None) -> str | None:
    """Read an MJCF <custom><text> value, or `default` when the model does not declare it."""
    index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXT, name)
    if index < 0:
        return default
    start, length = int(model.text_adr[index]), int(model.text_size[index])
    return model.text_data[start:start + length].rstrip(b"\x00").decode("utf-8")


def declared_fingers(model: mujoco.MjModel) -> tuple[tuple[str, ...], tuple[str, ...]]:
    """(contact geoms, contact surface sites), one per finger; legacy two-finger names if undeclared."""
    geoms, sites = model_text(model, "finger_contact_geoms"), model_text(model, "finger_contact_sites")
    if geoms is None and sites is None:
        return LEGACY_GEOMS, LEGACY_SITES
    if geoms is None or sites is None:
        raise ValueError("Declare both finger_contact_geoms and finger_contact_sites")
    geoms, sites = tuple(geoms.split()), tuple(sites.split())
    if len(geoms) < 2 or len(geoms) != len(sites):
        raise ValueError("finger_contact_geoms and finger_contact_sites need one entry per finger (at least two)")
    for kind, names, label in ((mujoco.mjtObj.mjOBJ_GEOM, geoms, "geoms"), (mujoco.mjtObj.mjOBJ_SITE, sites, "sites")):
        missing = [name for name in names if mujoco.mj_name2id(model, kind, name) < 0]
        if missing:
            raise ValueError(f"Model declares missing finger {label}: {', '.join(missing)}")
    return geoms, sites


def finger_count(model: mujoco.MjModel) -> int:
    return len(declared_fingers(model)[0])


def require_two_fingers(model: mujoco.MjModel, consumer: str) -> None:
    """Guard consumers that still assume the two-finger FastGripper linkage."""
    count = finger_count(model)
    if count != 2:
        raise ValueError(f"{consumer} supports two-finger models only (model declares {count} fingers)")


class NFingerController(GripperController):
    """GripperController with a snapshot that reads the model's declared fingers."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, config: ControllerConfig | None = None):
        self.finger_geoms, self.finger_sites = declared_fingers(model)
        self.legacy_fingers = (self.finger_geoms, self.finger_sites) == (LEGACY_GEOMS, LEGACY_SITES)
        super().__init__(model, data, config)

    @property
    def finger_count(self) -> int:
        return len(self.finger_geoms)

    def snapshot(self) -> dict:
        snap = super().snapshot()   # base keys and values, untouched for two-finger models
        if self.legacy_fingers:
            forces = snap["contact_forces_n_by_geom"]
            aperture = snap["aperture_m"]
            radii = None if aperture is None else [aperture / 2, aperture / 2]
        else:
            forces = contact_normal_forces(self.model, self.data, self.finger_geoms, self.config.object_body_name)
            sites = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, n) for n in self.finger_sites]
            points = self.data.site_xpos[sites]
            radii = [float(r) for r in np.linalg.norm(points - points.mean(0), axis=1)]
            aperture = 2 * min(radii)        # inscribed-circle diameter about the finger centroid
            snap |= {"contact_forces_n_by_geom": forces, "contact_normal_force_n_by_side": dict(forces),
                     "total_finger_normal_force_n": sum(forces.values()), "aperture_m": aperture}
        by_finger = [forces[name] for name in self.finger_geoms]
        return snap | {"finger_count": self.finger_count, "finger_contact_geoms": list(self.finger_geoms),
                       "contact_normal_force_n_by_finger": by_finger,
                       "min_finger_normal_force_n": min(by_finger), "finger_radius_m": radii}


def status_lines(snapshot: dict, phase: str, lift_m: float) -> list[str]:
    """fixture.status_lines for two-finger snapshots; per-finger forces otherwise."""
    if "positive_x" in snapshot["contact_normal_force_n_by_side"] and snapshot["aperture_m"] is not None:
        return two_finger_status_lines(snapshot, phase, lift_m)
    forces = " / ".join(f"F{k} {force:.2f}" for k, force in enumerate(snapshot["contact_normal_force_n_by_finger"]))
    aperture = ("aperture n/a" if snapshot["aperture_m"] is None
                else f"Aperture {snapshot['aperture_m'] * 1000:.1f} mm")
    enabled = "ON" if snapshot["enabled"] else "OFF"
    height = snapshot["object_height_m"]
    return [
        f"{phase} | {snapshot['status']} | detection: {snapshot['object_state']}",
        f"{aperture} | motor {enabled}: {snapshot['motor_torque_nm']:+.3f} N m / cap {snapshot['torque_cap_nm']:.3f} N m",
        f"Finger normal force {forces} N | object Z "
        + ("n/a" if height is None else f"{height * 1000:.1f} mm") + f" | fixture +{lift_m * 1000:.0f} mm",
    ]
