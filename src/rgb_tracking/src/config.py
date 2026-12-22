"""Resolve calibrated profiles and the arm workspace from a tabletop catalogue."""

from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import yaml

from .catalogue import profiles_for


def object_catalog(path=None):
    if not path:
        from ament_index_python.packages import get_package_share_path
        path = get_package_share_path("rgb_tracking") / "config/tabletop_objects.yaml"
    return yaml.safe_load(Path(path).expanduser().read_text())


@dataclass(frozen=True)
class Workspace:
    center_xy_m: tuple[float, float]
    half_size_m: float
    survey_z_m: float
    verify_z_m: float
    hover_z_m: float
    marker_offset_m: float
    min_x_m: float = .16
    min_y_m: float = -.65
    max_y_m: float = .18
    reach_m: float = .72
    hover_clearance_m: float = .03
    transit_z_m: float = 0.

    def __post_init__(self):
        values = [*self.center_xy_m, self.half_size_m, self.survey_z_m, self.verify_z_m,
                  self.hover_z_m, self.marker_offset_m, self.min_x_m, self.min_y_m, self.max_y_m, self.reach_m,
                  self.hover_clearance_m, self.transit_z_m]
        if (len(self.center_xy_m) != 2 or not np.isfinite(values).all() or self.half_size_m <= 0
                or self.hover_clearance_m <= 0
                or not self.hover_z_m < self.verify_z_m < self.survey_z_m or self.min_y_m >= self.max_y_m
                or self.reach_m <= np.hypot(self.min_x_m, max(abs(self.min_y_m), abs(self.max_y_m)))):
            raise ValueError("Invalid tabletop workspace geometry")

    def for_target(self, profile):
        """Hover above the model's top, retaining the workspace minimum for short objects."""
        top = profile.plate_top_z_m + profile.height_m
        return replace(self, hover_z_m=max(self.hover_z_m, top + self.hover_clearance_m))

    def contains(self, xy):
        return np.all(np.abs(np.asarray(xy) - self.center_xy_m) <= self.half_size_m)

    def bound(self, xy):
        y = np.clip(xy[1], self.min_y_m, self.max_y_m)
        x = np.clip(xy[0], self.min_x_m, np.sqrt(self.reach_m ** 2 - y ** 2))
        return np.array([x, y])


@dataclass(frozen=True)
class ObjectProfile:
    name: str
    plate_top_z_m: float
    height_m: float
    profile_m: np.ndarray
    grasp_height_m: float | None
    detector_classes: tuple[str, ...]
    box_center_to_axis_m: tuple[float, float, float]
    tracking_plane_z: float
    grasp_offset_m: tuple[float, float] = (0., 0.)
    grasp_yaw_rad: float | None = None
    asymmetric: bool = False
    points: np.ndarray | None = None


def load_object(name, catalog):
    """Validate one target. Unusable geometry must never produce an arm command."""
    spec = catalog["objects"][name]
    profile = np.asarray(spec["profile_m"], dtype=float)
    height = float(spec["height_m"])
    grasp = spec.get("grasp_height_m")
    plane = float(catalog["plate_top_z_m"])
    tracking = float(spec.get("tracking_height_m", height / 2))
    offset = tuple(spec.get("box_center_to_axis_m", (0., 0., 0.)))
    labels = spec.get("detector_classes", [name])
    grip_xy = tuple(spec.get("grasp_offset_m", (0., 0.)))
    yaw = spec.get("grasp_yaw_rad")
    asymmetric = spec.get("asymmetric", False)
    points = spec.get("points")
    if (profile.ndim != 2 or profile.shape[1] != 2 or len(profile) < 2
            or not np.isfinite(profile).all() or np.any(profile < 0)
            or np.any(np.diff(profile[:, 0]) <= 0) or not 0 < tracking <= height
            or (grasp is not None and not 0 < grasp < height)
            or len(offset) != 3 or not np.isfinite([*offset, plane, height]).all()
            or profile[-1, 0] > height + .0001 or np.max(profile[:, 1]) <= 0
            or len(grip_xy) != 2 or not np.isfinite(grip_xy).all()
            or (yaw is not None and not np.isfinite(yaw))
            or (asymmetric and (points is None or (grasp is not None and yaw is None)))
            or not isinstance(labels, list) or not labels
            or not all(isinstance(label, str) and label.strip() for label in labels)):
        raise ValueError(f"Invalid geometry or detection settings for {name}.")
    return ObjectProfile(name, plane, height, profile, grasp, tuple(labels), offset, plane + tracking,
                         grip_xy, yaw, asymmetric, points)


def load_profiles(path="", overrides=None, warn=print):
    try:
        if overrides is False:
            return {}, {}, "", None
        catalog = object_catalog(path)
        workspace = Workspace(**(catalog.get("workspace") or object_catalog()["workspace"]))
        profiles = profiles_for(catalog, path, overrides or {}, load_object, warn, workspace)
        heights = (workspace.for_target(p).hover_z_m for p in profiles[0].values())
        workspace = replace(workspace, transit_z_m=max(heights, default=workspace.hover_z_m))
    except (TypeError, AttributeError, KeyError, ValueError, OSError, yaml.YAMLError) as exc:
        warn(f"Invalid tabletop catalogue, using 2D only: {exc}")
        return {}, {}, "", None
    return (*profiles, workspace)
