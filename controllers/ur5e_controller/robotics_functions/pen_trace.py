"""Record actual pen contact points for the HTML animation post-processor."""

import json
from pathlib import Path

import numpy as np


PEN_MAX_DISTANCE_M = 0.01
PEN_LEAD_SIZE_M = 0.005
BOARD_PENETRATION_TOLERANCE_M = 0.001


def board_local_contact(tip_position, board_translation, board_rotation,
                        board_size, max_distance=PEN_MAX_DISTANCE_M):
    """Return the pen-tip (x, y) on the board plane when it can leave ink."""
    tip = np.asarray(tip_position, dtype=float)
    center = np.asarray(board_translation, dtype=float)
    rotation = np.asarray(board_rotation, dtype=float).reshape(3, 3)
    local = rotation.T @ (tip - center)

    half_size = float(board_size) / 2
    if abs(local[0]) > half_size or abs(local[1]) > half_size:
        return None
    if not -BOARD_PENETRATION_TOLERANCE_M <= local[2] <= max_distance:
        return None
    return float(local[0]), float(local[1])


class PenTraceRecorder:
    """Write contact events and the board pose to a per-robot JSONL file."""

    def __init__(self, path, robot, board_translation, board_rotation,
                 board_size, ink_color):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("w", encoding="utf-8")
        self._board_translation = np.asarray(board_translation, dtype=float)
        self._board_rotation = np.asarray(board_rotation, dtype=float).reshape(3, 3)
        self._board_size = float(board_size)
        self._touching = False

        self._write({
            "kind": "header",
            "robot": str(robot),
            "board_translation": self._board_translation.tolist(),
            "board_rotation_matrix": self._board_rotation.reshape(-1).tolist(),
            "board_size": self._board_size,
            "ink_color": [float(channel) for channel in ink_color],
            "ink_width": PEN_LEAD_SIZE_M,
        })

    def update(self, time_seconds, tip_position):
        """Record contact samples; emit a break when the pen leaves the board."""
        point = board_local_contact(
            tip_position,
            self._board_translation,
            self._board_rotation,
            self._board_size,
        )
        time_ms = int(round(float(time_seconds) * 1000))

        if point is None:
            if self._touching:
                self._write({"time_ms": time_ms, "touching": False})
            self._touching = False
            return

        self._write({
            "time_ms": time_ms,
            "touching": True,
            "point": list(point),
        })
        self._touching = True

    def close(self):
        if not self._file.closed:
            self._file.close()

    def _write(self, record):
        self._file.write(json.dumps(record, separators=(",", ":")) + "\n")
        self._file.flush()
