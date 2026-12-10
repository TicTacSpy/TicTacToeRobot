"""Add pen-contact geometry to a copied Webots HTML animation export."""

import argparse
import html.parser
import json
import math
import re
import shutil
from pathlib import Path


OVERLAY_START = b"<!-- PEN_MARKS_OVERLAY_START -->"
OVERLAY_END = b"<!-- PEN_MARKS_OVERLAY_END -->"
OVERLAY_BLOCK_RE = re.compile(
    re.escape(OVERLAY_START) + rb".*?" + re.escape(OVERLAY_END), re.DOTALL
)
MARK_WIDTH_M = 0.005
MARK_THICKNESS_M = 0.0008
MARK_HEIGHT_M = 0.0004
MAX_SEGMENT_LENGTH_M = 0.0025
INITIAL_HIDDEN_Z_M = -0.02


def _nearest_frame(time_ms, frame_ms):
    return int(math.floor(float(time_ms) / frame_ms + 0.5) * frame_ms)


class ExportReferences(html.parser.HTMLParser):
    def __init__(self):
        super().__init__()
        self.scene = None
        self.animation = None

    def handle_starttag(self, tag, attrs):
        if tag != "webots-view":
            return
        attributes = dict(attrs)
        self.scene = attributes.get("data-scene")
        self.animation = attributes.get("data-animation")


def matrix_to_axis_angle(flat_matrix):
    matrix = [flat_matrix[i:i + 3] for i in range(0, 9, 3)]
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))

    if angle < 1e-8:
        return 0.0, 0.0, 1.0, 0.0
    if abs(math.pi - angle) < 1e-6:
        axis = [
            math.sqrt(max(0.0, (matrix[0][0] + 1.0) / 2.0)),
            math.sqrt(max(0.0, (matrix[1][1] + 1.0) / 2.0)),
            math.sqrt(max(0.0, (matrix[2][2] + 1.0) / 2.0)),
        ]
        if matrix[0][1] < 0:
            axis[1] = -axis[1]
        if matrix[0][2] < 0:
            axis[2] = -axis[2]
    else:
        divisor = 2.0 * math.sin(angle)
        axis = [
            (matrix[2][1] - matrix[1][2]) / divisor,
            (matrix[0][2] - matrix[2][0]) / divisor,
            (matrix[1][0] - matrix[0][1]) / divisor,
        ]
    norm = math.sqrt(sum(component * component for component in axis))
    if norm == 0:
        raise ValueError("board rotation matrix has no valid axis")
    return tuple(component / norm for component in axis) + (angle,)


def load_trace_files(paths):
    """Return a shared board header and contact strokes from JSONL traces."""
    header = None
    strokes = []

    for path in paths:
        current_stroke = []
        file_header = None
        with Path(path).open("r", encoding="utf-8") as trace_file:
            for line_number, line in enumerate(trace_file, 1):
                if not line.strip():
                    continue
                try:
                    event = json.loads(line)
                except json.JSONDecodeError as error:
                    raise ValueError(f"{path}:{line_number}: invalid JSON") from error

                if event.get("kind") == "header":
                    if file_header is not None:
                        raise ValueError(f"{path}:{line_number}: duplicate header")
                    file_header = event
                    if header is None:
                        header = event
                    elif not _same_board(header, event):
                        raise ValueError(f"{path}:{line_number}: board pose differs between traces")
                    continue
                if file_header is None:
                    raise ValueError(f"{path}:{line_number}: trace header must come first")

                if event.get("touching"):
                    point = (int(event["time_ms"]), tuple(map(float, event["point"])))
                    if current_stroke and point[0] < current_stroke[-1][0]:
                        raise ValueError(f"{path}:{line_number}: trace time moved backwards")
                    current_stroke.append(point)
                elif current_stroke:
                    strokes.append((file_header, current_stroke))
                    current_stroke = []

        if file_header is None:
            raise ValueError(f"{path}: missing trace header")
        if current_stroke:
            strokes.append((file_header, current_stroke))

    if header is None:
        raise ValueError("no pen trace files were provided")
    return header, strokes


def _same_board(first, second):
    for key in ("board_translation", "board_rotation_matrix"):
        if len(first[key]) != len(second[key]):
            return False
        if any(abs(float(a) - float(b)) > 1e-6 for a, b in zip(first[key], second[key])):
            return False
    return abs(float(first["board_size"]) - float(second["board_size"])) <= 1e-6


def build_mark_segments(strokes, frame_ms, max_time_ms):
    """Densify contact strokes into short, timed 3D mark segments."""
    segments = []
    for header, points in strokes:
        width = float(header["ink_width"])
        color = tuple(float(channel) for channel in header["ink_color"])
        first_time, first_point = points[0]
        initial_time = _nearest_frame(first_time, frame_ms)
        if initial_time <= max_time_ms:
            segments.append({
                "time_ms": initial_time,
                "center": first_point,
                "angle": 0.0,
                "size": (width, width, MARK_THICKNESS_M),
                "color": color,
            })

        for (start_time, start), (end_time, end) in zip(points, points[1:]):
            dx = end[0] - start[0]
            dy = end[1] - start[1]
            distance = math.hypot(dx, dy)
            if distance <= 1e-9:
                continue
            pieces = max(1, int(math.ceil(distance / MAX_SEGMENT_LENGTH_M)))
            for index in range(1, pieces + 1):
                fraction_start = (index - 1) / pieces
                fraction_end = index / pieces
                x0 = start[0] + dx * fraction_start
                y0 = start[1] + dy * fraction_start
                x1 = start[0] + dx * fraction_end
                y1 = start[1] + dy * fraction_end
                length = math.hypot(x1 - x0, y1 - y0)
                draw_time = _nearest_frame(
                    start_time + (end_time - start_time) * fraction_end,
                    frame_ms,
                )
                if draw_time > max_time_ms:
                    continue
                segments.append({
                    "time_ms": draw_time,
                    "center": ((x0 + x1) / 2, (y0 + y1) / 2),
                    "angle": math.atan2(y1 - y0, x1 - x0),
                    "size": (length + 0.0005, width, MARK_THICKNESS_M),
                    "color": color,
                })
    return segments


def add_marks_to_files(scene_path, animation_path, trace_paths):
    header, strokes = load_trace_files(trace_paths)
    with Path(animation_path).open("r", encoding="utf-8") as animation_file:
        animation = json.load(animation_file)
    frame_ms = int(animation["basicTimeStep"])
    if frame_ms <= 0:
        raise ValueError("animation basicTimeStep must be positive")
    max_time_ms = max((int(frame["time"]) for frame in animation["frames"]), default=0)
    trace_end_ms = max(
        (time_ms for _, points in strokes for time_ms, _ in points),
        default=0,
    )
    if trace_end_ms > max_time_ms:
        raise ValueError(
            "pen traces extend beyond the exported animation; export the complete run"
        )
    segments = build_mark_segments(strokes, frame_ms, max_time_ms)
    if not segments:
        raise ValueError("no pen contact samples fall within the exported animation")

    scene_path = Path(scene_path)
    scene = scene_path.read_bytes()
    old_overlay = OVERLAY_BLOCK_RE.search(scene)
    old_ids = set()
    if old_overlay:
        old_ids.update(
            int(value[1:])
            for value in re.findall(rb"\bid=['\"](n\d+)['\"]", old_overlay.group())
        )
        scene = scene[:old_overlay.start()] + scene[old_overlay.end():]

    for frame in animation["frames"]:
        frame["updates"] = [
            update for update in frame["updates"]
            if _numeric_node_id(update.get("id")) not in old_ids
        ]

    ids = [
        int(value)
        for value in re.findall(rb"\bid=['\"]n(\d+)['\"]", scene)
    ]
    next_id = max(ids, default=1) + 1

    def allocate_id():
        nonlocal next_id
        value = f"n{next_id}"
        next_id += 1
        return value

    axis_angle = matrix_to_axis_angle(header["board_rotation_matrix"])
    board_translation = tuple(float(value) for value in header["board_translation"])
    root_id = allocate_id()
    xml = [
        OVERLAY_START.decode("ascii"),
        f"<Transform id='{root_id}' translation='{_vector(board_translation)}' "
        f"rotation='{_vector(axis_angle)}'>",
    ]
    scheduled_updates = {0: []}

    for segment in segments:
        transform_id = allocate_id()
        shape_id = allocate_id()
        appearance_id = allocate_id()
        box_id = allocate_id()
        x, y = segment["center"]
        z = MARK_HEIGHT_M
        length, width, thickness = segment["size"]
        angle = segment["angle"]
        color = _vector(segment["color"])
        xml.extend([
            f"<Transform id='{transform_id}' translation='{_vector((x, y, INITIAL_HIDDEN_Z_M))}' "
            f"rotation='0 0 1 {_number(angle)}'>",
            f"<Shape id='{shape_id}'>",
            f"<PBRAppearance id='{appearance_id}' baseColor='{color}' roughness='1' metalness='0'/>",
            f"<Box id='{box_id}' size='{_vector((length, width, thickness))}'/>",
            "</Shape></Transform>",
        ])
        scheduled_updates[0].append({
            "id": int(transform_id[1:]),
            "translation": _vector((x, y, INITIAL_HIDDEN_Z_M)),
            "rotation": f"0 0 1 {_number(angle)}",
        })
        scheduled_updates.setdefault(segment["time_ms"], []).append({
            "id": int(transform_id[1:]),
            "translation": _vector((x, y, z)),
            "rotation": f"0 0 1 {_number(angle)}",
        })

    xml.extend(["</Transform>", OVERLAY_END.decode("ascii")])
    scene_end = scene.rfind(b"</Scene>")
    if scene_end < 0:
        raise ValueError(f"{scene_path} has no closing Scene element")
    scene = scene[:scene_end] + "\n".join(xml).encode("utf-8") + scene[scene_end:]
    scene_path.write_bytes(scene)

    frames_by_time = {}
    for frame in animation["frames"]:
        frames_by_time[int(frame["time"])] = frame
    for time_ms, updates in scheduled_updates.items():
        frame = frames_by_time.get(time_ms)
        if frame is None:
            frame = {"time": time_ms, "updates": []}
            animation["frames"].append(frame)
            frames_by_time[time_ms] = frame
        frame["updates"].extend(updates)
    animation["frames"].sort(key=lambda frame: int(frame["time"]))
    Path(animation_path).write_text(
        json.dumps(animation, indent=2) + "\n",
        encoding="utf-8",
    )
    return len(segments)


def _number(value):
    return f"{float(value):.8g}"


def _numeric_node_id(value):
    if isinstance(value, str) and value.startswith("n"):
        value = value[1:]
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _vector(values):
    return " ".join(_number(value) for value in values)


def _copy_export_bundle(html_path, output_dir):
    source_dir = html_path.parent.resolve()
    output_dir = output_dir.resolve()
    if output_dir == source_dir or source_dir in output_dir.parents:
        raise ValueError("output directory must be outside the source export directory")
    shutil.copytree(source_dir, output_dir)
    return output_dir / html_path.name


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Add recorded pen-contact marks to a copied Webots HTML export."
    )
    parser.add_argument("html", type=Path, help="exported HTML file (extract ZIP first)")
    parser.add_argument(
        "--trace",
        action="append",
        type=Path,
        help="pen trace JSONL file; may be supplied more than once",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="destination for a complete copy of the export bundle",
    )
    args = parser.parse_args(argv)

    html_path = args.html.resolve()
    if not html_path.is_file():
        parser.error(f"HTML export not found: {html_path}")
    references = ExportReferences()
    references.feed(html_path.read_text(encoding="utf-8"))
    if not references.scene or not references.animation:
        parser.error("HTML file must contain webots-view data-scene and data-animation attributes")

    trace_paths = args.trace
    if trace_paths is None:
        output_dir = Path(__file__).resolve().parents[1] / "output"
        trace_paths = [
            output_dir / "pen_trace_A.jsonl",
            output_dir / "pen_trace_B.jsonl",
        ]
    missing = [path for path in trace_paths if not path.is_file()]
    if missing:
        parser.error(
            "trace file(s) missing; run the simulation with the updated controller first: "
            + ", ".join(str(path) for path in missing)
        )

    if args.output_dir is None:
        destination = html_path.parent.with_name(html_path.parent.name + "_with_marks")
        suffix = 2
        while destination.exists():
            destination = html_path.parent.with_name(
                f"{html_path.parent.name}_with_marks_{suffix}"
            )
            suffix += 1
    else:
        destination = args.output_dir
    try:
        output_html = _copy_export_bundle(html_path, destination)
        count = add_marks_to_files(
            output_html.parent / references.scene,
            output_html.parent / references.animation,
            trace_paths,
        )
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    print(f"Added {count} 3D pen-mark segments to {output_html}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
