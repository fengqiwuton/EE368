#!/usr/bin/env python3
"""Generate drawing waypoints for 2D patterns on cube faces."""

import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple


FACE_NAMES = ("top", "front", "right", "back", "left", "bottom")
PATTERN_NAMES = ("circle", "triangle", "square", "star", "sun", "spiral")
DEFAULT_FACE_PATTERNS = {
    "top": "circle",
    "front": "triangle",
    "right": "star",
    "back": "spiral",
    "left": "sun",
    "bottom": "square",
}

Point2 = Tuple[float, float]
Polyline2D = List[Point2]
Pattern2D = List[Polyline2D]
Vector3 = Tuple[float, float, float]


@dataclass(frozen=True)
class PlaneSurface:
    name: str
    origin: Vector3
    u_axis: Vector3
    v_axis: Vector3
    normal: Vector3
    u_min: float
    u_max: float
    v_min: float
    v_max: float

    def point_from_uv(self, u: float, v: float, normal_offset: float) -> Vector3:
        return (
            self.origin[0] + u * self.u_axis[0] + v * self.v_axis[0]
            + normal_offset * self.normal[0],
            self.origin[1] + u * self.u_axis[1] + v * self.v_axis[1]
            + normal_offset * self.normal[1],
            self.origin[2] + u * self.u_axis[2] + v * self.v_axis[2]
            + normal_offset * self.normal[2],
        )

    def contains_uv(self, u: float, v: float) -> bool:
        return self.u_min <= u <= self.u_max and self.v_min <= v <= self.v_max


@dataclass(frozen=True)
class Waypoint:
    index: int
    stroke_id: int
    phase: str
    face: str
    pattern: str
    xyz: Vector3
    local: Vector3
    normal: Vector3
    rpy_deg: Vector3
    pen_down: int


def build_axis_aligned_cube_surfaces(top_center: Vector3, side_length: float) -> Dict[str, PlaneSurface]:
    half = side_length / 2.0
    x, y, z_top = top_center
    return {
        "top": PlaneSurface("top", (x, y, z_top), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), -half, half, -half, half),
        "front": PlaneSurface("front", (x, y - half, z_top - half), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0), -half, half, -half, half),
        "right": PlaneSurface("right", (x + half, y, z_top - half), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0), -half, half, -half, half),
        "back": PlaneSurface("back", (x, y + half, z_top - half), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0), -half, half, -half, half),
        "left": PlaneSurface("left", (x - half, y, z_top - half), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), -half, half, -half, half),
        "bottom": PlaneSurface("bottom", (x, y, z_top - side_length), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0), -half, half, -half, half),
    }


def sample_circle_uv(radius: float, samples: int) -> Iterable[Point2]:
    for i in range(samples):
        angle = 2.0 * math.pi * i / samples
        yield radius * math.cos(angle), radius * math.sin(angle)


def close_polyline(points: Polyline2D) -> Polyline2D:
    if not points or points[0] == points[-1]:
        return points
    return points + [points[0]]


def regular_polygon(sides: int, radius: float, rotation_rad: float = math.pi / 2.0) -> Polyline2D:
    if sides < 3:
        raise ValueError("regular polygon needs at least 3 sides")
    return close_polyline([
        (
            radius * math.cos(rotation_rad + 2.0 * math.pi * i / sides),
            radius * math.sin(rotation_rad + 2.0 * math.pi * i / sides),
        )
        for i in range(sides)
    ])


def star_polyline(outer_radius: float, inner_radius: float, points: int = 5) -> Polyline2D:
    if points < 3:
        raise ValueError("star needs at least 3 points")
    vertices = []
    for i in range(points * 2):
        radius = outer_radius if i % 2 == 0 else inner_radius
        angle = math.pi / 2.0 + math.pi * i / points
        vertices.append((radius * math.cos(angle), radius * math.sin(angle)))
    return close_polyline(vertices)


def make_pattern(name: str, radius: float, samples: int, ray_count: int) -> Pattern2D:
    if radius <= 0.0:
        raise ValueError("pattern radius must be positive")
    if samples < 12:
        raise ValueError("samples must be at least 12")

    name = name.lower()
    if name == "circle":
        return [close_polyline(list(sample_circle_uv(radius, samples)))]
    if name == "triangle":
        return [regular_polygon(3, radius)]
    if name == "square":
        return [regular_polygon(4, radius, rotation_rad=math.pi / 4.0)]
    if name == "star":
        return [star_polyline(radius, radius * 0.42)]
    if name == "sun":
        inner_radius = radius * 0.48
        ray_start = radius * 0.64
        strokes: Pattern2D = [close_polyline(list(sample_circle_uv(inner_radius, samples)))]
        for i in range(ray_count):
            angle = 2.0 * math.pi * i / ray_count
            strokes.append([
                (ray_start * math.cos(angle), ray_start * math.sin(angle)),
                (radius * math.cos(angle), radius * math.sin(angle)),
            ])
        return strokes
    if name == "spiral":
        points = []
        for i in range(samples):
            t = i / max(samples - 1, 1)
            angle = 2.0 * math.pi * 2.5 * t
            points.append((radius * t * math.cos(angle), radius * t * math.sin(angle)))
        return [points]
    raise ValueError(f"unknown pattern {name!r}; choose {', '.join(PATTERN_NAMES)}")


def resample_polyline(polyline: Polyline2D, spacing: float) -> Polyline2D:
    if spacing <= 0.0 or len(polyline) < 2:
        return polyline

    resampled = [polyline[0]]
    for start, end in zip(polyline, polyline[1:]):
        du = end[0] - start[0]
        dv = end[1] - start[1]
        steps = max(1, int(math.ceil(math.hypot(du, dv) / spacing)))
        for step in range(1, steps + 1):
            ratio = step / steps
            resampled.append((start[0] + ratio * du, start[1] + ratio * dv))
    return resampled


def validate_pattern_fits(surface: PlaneSurface, pattern: Pattern2D) -> None:
    for stroke_id, polyline in enumerate(pattern):
        for u, v in polyline:
            if not surface.contains_uv(u, v):
                raise ValueError(
                    f"pattern point ({u:.4f}, {v:.4f}) in stroke {stroke_id} "
                    f"does not fit inside face {surface.name}"
                )


def generate_pattern_on_face(
    surface: PlaneSurface,
    pattern: Pattern2D,
    pattern_name: str,
    rpy_deg: Vector3,
    normal_offset: float,
    approach_height: float,
    index_start: int = 0,
    stroke_id_start: int = 0,
) -> List[Waypoint]:
    validate_pattern_fits(surface, pattern)
    waypoints: List[Waypoint] = []
    for stroke_idx, polyline in enumerate(pattern):
        if not polyline:
            continue
        stroke_id = stroke_id_start + stroke_idx
        first_u, first_v = polyline[0]
        first_contact = surface.point_from_uv(first_u, first_v, normal_offset)
        first_approach = surface.point_from_uv(first_u, first_v, normal_offset + approach_height)

        for phase, xyz, pen_down in (
            ("approach", first_approach, 0),
            ("touch_down", first_contact, 0),
        ):
            local_n = normal_offset + approach_height if phase == "approach" else normal_offset
            waypoints.append(
                Waypoint(
                    index_start + len(waypoints),
                    stroke_id,
                    phase,
                    surface.name,
                    pattern_name,
                    xyz,
                    (first_u, first_v, local_n),
                    surface.normal,
                    rpy_deg,
                    pen_down,
                )
            )

        for u, v in polyline:
            xyz = surface.point_from_uv(u, v, normal_offset)
            waypoints.append(
                Waypoint(
                    index_start + len(waypoints),
                    stroke_id,
                    "draw",
                    surface.name,
                    pattern_name,
                    xyz,
                    (u, v, normal_offset),
                    surface.normal,
                    rpy_deg,
                    1,
                )
            )

        waypoints.append(
            Waypoint(
                index_start + len(waypoints),
                stroke_id,
                "lift",
                surface.name,
                pattern_name,
                first_approach,
                (first_u, first_v, normal_offset + approach_height),
                surface.normal,
                rpy_deg,
                0,
            )
        )
    return waypoints


def parse_faces(raw_faces: str) -> List[str]:
    raw_faces = raw_faces.strip().lower()
    if raw_faces == "all":
        return list(FACE_NAMES)
    faces = [face.strip() for face in raw_faces.split(",") if face.strip()]
    invalid = [face for face in faces if face not in FACE_NAMES]
    if not faces:
        raise ValueError("at least one face must be selected")
    if invalid:
        raise ValueError(f"unknown face(s): {', '.join(invalid)}")
    return faces


def parse_face_patterns(raw_mapping: str) -> Dict[str, str]:
    mapping: Dict[str, str] = {}
    if not raw_mapping.strip():
        return mapping
    for item in raw_mapping.split(","):
        if not item.strip():
            continue
        if ":" not in item:
            raise ValueError(f"invalid face-pattern item {item!r}; expected face:pattern")
        face, pattern = [part.strip().lower() for part in item.split(":", 1)]
        if face not in FACE_NAMES:
            raise ValueError(f"unknown face {face!r}")
        if pattern not in PATTERN_NAMES:
            raise ValueError(f"unknown pattern {pattern!r}")
        mapping[face] = pattern
    return mapping


def resampled_pattern(pattern_name: str, radius: float, samples: int, ray_count: int, point_spacing: float) -> Pattern2D:
    return [
        resample_polyline(polyline, point_spacing)
        for polyline in make_pattern(pattern_name, radius, samples, ray_count)
    ]


def write_waypoints_csv(path: Path, waypoints: Sequence[Waypoint]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "index", "stroke_id", "phase", "face", "pattern",
            "u_m", "v_m", "normal_offset_m",
            "x_m", "y_m", "z_m", "nx", "ny", "nz",
            "roll_deg", "pitch_deg", "yaw_deg",
            "roll_rad", "pitch_rad", "yaw_rad", "pen_down",
        ])
        for waypoint in waypoints:
            roll, pitch, yaw = waypoint.rpy_deg
            writer.writerow([
                waypoint.index,
                waypoint.stroke_id,
                waypoint.phase,
                waypoint.face,
                waypoint.pattern,
                f"{waypoint.local[0]:.6f}",
                f"{waypoint.local[1]:.6f}",
                f"{waypoint.local[2]:.6f}",
                f"{waypoint.xyz[0]:.6f}",
                f"{waypoint.xyz[1]:.6f}",
                f"{waypoint.xyz[2]:.6f}",
                f"{waypoint.normal[0]:.6f}",
                f"{waypoint.normal[1]:.6f}",
                f"{waypoint.normal[2]:.6f}",
                f"{roll:.6f}",
                f"{pitch:.6f}",
                f"{yaw:.6f}",
                f"{math.radians(roll):.9f}",
                f"{math.radians(pitch):.9f}",
                f"{math.radians(yaw):.9f}",
                waypoint.pen_down,
            ])


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Generate 2D drawing trajectories on cube faces.")
    parser.add_argument("--top-center-x", type=float, default=0.280)
    parser.add_argument("--top-center-y", type=float, default=-0.032)
    parser.add_argument("--top-center-z", type=float, default=0.119)
    parser.add_argument("--side-length", type=float, default=0.060)
    parser.add_argument("--face", choices=FACE_NAMES, default="top")
    parser.add_argument("--faces", default=None, help="Comma-separated faces, or 'all'. Overrides --face.")
    parser.add_argument("--pattern", choices=PATTERN_NAMES, default="circle")
    parser.add_argument("--face-patterns", default="", help="Example: top:circle,front:triangle,right:star")
    parser.add_argument("--radius", type=float, default=0.020)
    parser.add_argument("--samples", type=int, default=96)
    parser.add_argument("--point-spacing", type=float, default=0.002)
    parser.add_argument("--ray-count", type=int, default=8)
    parser.add_argument("--normal-offset", type=float, default=0.0)
    parser.add_argument("--approach-height", type=float, default=0.020)
    parser.add_argument("--roll-deg", type=float, default=22.688)
    parser.add_argument("--pitch-deg", type=float, default=175.755)
    parser.add_argument("--yaw-deg", type=float, default=83.736)
    parser.add_argument("--output", type=Path, default=None)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    surfaces = build_axis_aligned_cube_surfaces(
        top_center=(args.top_center_x, args.top_center_y, args.top_center_z),
        side_length=args.side_length,
    )
    selected_faces = parse_faces(args.faces or args.face)
    face_pattern_overrides = parse_face_patterns(args.face_patterns)

    waypoints: List[Waypoint] = []
    next_stroke_id = 0
    pattern_cache: Dict[str, Pattern2D] = {}
    used_patterns = []

    for face in selected_faces:
        if (args.faces or "").strip().lower() == "all" and not face_pattern_overrides:
            pattern_name = DEFAULT_FACE_PATTERNS[face]
        else:
            pattern_name = face_pattern_overrides.get(face, args.pattern)
        if pattern_name not in pattern_cache:
            pattern_cache[pattern_name] = resampled_pattern(
                pattern_name, args.radius, args.samples, args.ray_count, args.point_spacing
            )

        face_waypoints = generate_pattern_on_face(
            surface=surfaces[face],
            pattern=pattern_cache[pattern_name],
            pattern_name=pattern_name,
            rpy_deg=(args.roll_deg, args.pitch_deg, args.yaw_deg),
            normal_offset=args.normal_offset,
            approach_height=args.approach_height,
            index_start=len(waypoints),
            stroke_id_start=next_stroke_id,
        )
        waypoints.extend(face_waypoints)
        next_stroke_id = max((waypoint.stroke_id for waypoint in waypoints), default=-1) + 1
        used_patterns.append((face, pattern_name))

    if args.output:
        output = args.output
    elif len(selected_faces) == 1:
        output = Path(f"generated/{used_patterns[0][1]}_{selected_faces[0]}_face.csv")
    else:
        output = Path("generated/all_faces_patterns.csv")

    write_waypoints_csv(output, waypoints)
    print(f"Wrote {len(waypoints)} waypoints to {output}")
    print("Face jobs: " + ", ".join(f"{face}:{pattern}" for face, pattern in used_patterns))
    print(f"Total strokes: {next_stroke_id}")
    if len(waypoints) >= 3:
        p = waypoints[2].xyz
        print(f"First draw point: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m")


if __name__ == "__main__":
    main()
