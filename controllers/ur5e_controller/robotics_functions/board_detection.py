"""Find the board in a wrist-camera frame with edge detection, and turn it
into a board pose and size on the table (SPEC V3, D6). The game then draws
where the camera saw the board; the Supervisor only gives the true pose to
measure the error (Experiments 1 and 2).

Detection (detect_board):
    1. Grayscale, 5x5 Gaussian blur.
    2. Canny edges (it uses Sobel gradients inside) with FIXED thresholds
       CANNY_LOW / CANNY_HIGH. The edge strength depends on the light: dim or
       coloured light lowers the contrast between the white board, the black
       lines and the brown table, so the result really changes with the
       lighting condition.
    3. Blank out the gripper fingers (x >= FINGER_X), dilate the edges by
       1 px so the outline is closed, and find all contours. The outer scene
       contour can merge with the board, so nested contours must be checked too.
    4. The board is the largest contour whose minimum-area rectangle is
       square (aspect 0.8-1.25) and filled (contour area / rectangle area
       >= MIN_FILL). If the outer border is outside the frame, infer the full
       board from the spacing and centre of the visible internal grid lines.
    Returns the 4 corners (image order: top-left, top-right, bottom-right,
    bottom-left), centre, side and angle in pixels, and the edge strength
    (90th percentile of the Sobel gradient magnitude along the outline, or
    along visible edges when the outline is clipped).

Pixels -> table (board_from_detection): a pinhole camera looking straight
down. Camera centre = flange + CAM_X along the flange x axis, CAM_Z above
the flange; principal point (320, 240); focal length 554.26 px (60 deg FOV,
640 px wide). Image right = -flange x, image down = +flange y. CAM_X, CAM_Z
and SIDE_OFFSET_PX were calibrated on real Webots frames of the 0.24 m
board at the view pose (centre at (263, 240.5) px, cells 102.8 px apart,
detected outline 314.5 px).
"""

import math

import cv2
import numpy as np

import frames

CANNY_LOW, CANNY_HIGH = 50, 150
FINGER_X = 488            # the gripper fingers cover x > ~495 px
MIN_SIDE_PX = 60
MIN_FILL = 0.97

FOCAL_PX = 320 / math.tan(math.radians(30))   # 554.26 px
PRINCIPAL_PX = (320.0, 240.0)
CAM_X = 0.0496            # m, camera centre along the flange x axis (toolSlot (-0.05, 0, 0))
CAM_Z = 0.0038            # m, camera centre above the flange
SIDE_OFFSET_PX = 6.1      # detected outline minus the true board side (border line + dilation)


def _order_corners(pts):
    """Sort 4 points as top-left, top-right, bottom-right, bottom-left."""
    pts = np.array(pts, dtype=np.float32)
    s = pts.sum(axis=1)
    d = pts[:, 1] - pts[:, 0]
    return np.array([pts[np.argmin(s)], pts[np.argmin(d)], pts[np.argmax(s)], pts[np.argmax(d)]],
                    dtype=np.float32)


def _grid_cell_geometry(edges):
    """Estimate the board centre, cell spacing and angle from visible grid lines."""
    height, width = edges.shape
    min_length = max(80, min(height, width) // 4)
    segments = cv2.HoughLinesP(edges, 1, math.pi / 180, threshold=80,
                               minLineLength=min_length, maxLineGap=25)
    if segments is None:
        return None

    horizontal, vertical, horizontal_angles = [], [], []
    for segment in segments:
        x1, y1, x2, y2 = (float(v) for v in segment.ravel())
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        angle = math.degrees(math.atan2(dy, dx))
        if abs(angle) <= 15 or abs(angle) >= 165:
            if angle > 90:
                angle -= 180
            y = y1 + dy * (height / 2 - y1) / dx
            horizontal.append((y, length))
            horizontal_angles.append((angle, length))
        elif abs(abs(angle) - 90) <= 15:
            x = x1 + dx * (height / 2 - y1) / dy
            vertical.append((x, length))

    def centres(lines):
        groups = []
        tolerance = max(8, min(height, width) * 0.025)
        for position, weight in sorted(lines):
            if groups and position - groups[-1][-1][0] <= tolerance:
                groups[-1].append((position, weight))
            else:
                groups.append([(position, weight)])
        return [
            sum(position * weight for position, weight in group)
            / sum(weight for _, weight in group)
            for group in groups
            if sum(weight for _, weight in group) >= min_length
        ]

    xs, ys = centres(vertical), centres(horizontal)
    if len(xs) not in (2, 4) or len(ys) != len(xs):
        return None

    x_gaps, y_gaps = np.diff(xs), np.diff(ys)
    x_cell, y_cell = float(np.median(x_gaps)), float(np.median(y_gaps))
    cell = (x_cell + y_cell) / 2
    if cell < MIN_SIDE_PX / 3 or abs(x_cell - y_cell) > 0.2 * cell:
        return None
    if (np.ptp(x_gaps) > 0.2 * cell or np.ptp(y_gaps) > 0.2 * cell):
        return None

    angle = sum(a * weight for a, weight in horizontal_angles) \
        / sum(weight for _, weight in horizontal_angles)
    return (float(np.mean(xs)), float(np.mean(ys))), cell, angle


def detect_board(img_bgr):
    """Find the board. Returns a dict (corners_px, center_px, side_px,
    angle_deg, edge_strength) or None if no square outline was found."""
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blur, CANNY_LOW, CANNY_HIGH)
    edges[:, FINGER_X:] = 0
    edges = cv2.dilate(edges, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

    best = None
    for c in contours:
        rect = cv2.minAreaRect(c)
        (_, _), (w, h), _ = rect
        if min(w, h) < MIN_SIDE_PX or not 0.8 < w / h < 1.25:
            continue
        if cv2.contourArea(c) / (w * h) < MIN_FILL:
            continue
        if best is None or w * h > best[1][0] * best[1][1]:
            best = rect
    grid = _grid_cell_geometry(edges)
    if grid is not None and (best is None or
                             (best[1][0] + best[1][1]) / 2 < 2.5 * grid[1]):
        center, cell, angle = grid
        side = 3 * cell + SIDE_OFFSET_PX
        a = math.radians(angle)
        right = np.array([math.cos(a), math.sin(a)]) * side / 2
        down = np.array([-math.sin(a), math.cos(a)]) * side / 2
        c = np.array(center)
        corners = _order_corners([c - right - down, c + right - down,
                                  c + right + down, c - right + down])
    elif best is not None:
        corners = _order_corners(cv2.boxPoints(best))
        top = corners[1] - corners[0]
        angle = math.degrees(math.atan2(top[1], top[0]))
        side = (best[1][0] + best[1][1]) / 2
    else:
        return None

    # Edge strength: Sobel gradient magnitude along the outline.
    gx = cv2.Sobel(gray.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray.astype(np.float32), cv2.CV_32F, 0, 1, ksize=3)
    band = np.zeros(gray.shape, np.uint8)
    cv2.polylines(band, [corners.astype(np.int32)], True, 255, thickness=7)
    outline_strength = np.hypot(gx, gy)[band > 0]
    if not outline_strength.size:
        outline_strength = np.hypot(gx, gy)[edges > 0]
    strength = float(np.percentile(outline_strength, 90))

    return {"corners_px": corners,
            "center_px": tuple(float(v) for v in corners.mean(axis=0)),
            "side_px": float(side),
            "angle_deg": angle,
            "edge_strength": strength}


def pixel_to_base(u, v, T06, board_z):
    """Point on the board plane (height board_z, base frame) seen at pixel
    (u, v), with the flange pose T06 (4x4, base frame, flange z vertical)."""
    R, F = T06[:3, :3], T06[:3, 3]
    cam = F + CAM_X * R[:, 0]
    depth = F[2] + CAM_Z - board_z
    right, down = -R[:, 0], R[:, 1]
    p = cam + ((u - PRINCIPAL_PX[0]) * right + (v - PRINCIPAL_PX[1]) * down) * depth / FOCAL_PX
    p[2] = board_z
    return p


def board_from_detection(det, T06, robot_name, nominal):
    """Board estimate in the frames.board() format (centre in world, size,
    yaw) from a detection, the flange pose T06 when the frame was taken,
    and the nominal board (for its height and to pick the right one of the
    four 90-degree-symmetric yaws)."""
    board_z = frames.world_to_base(np.array(nominal["center"], dtype=float), robot_name)[2]
    R, F = T06[:3, :3], T06[:3, 3]
    depth = F[2] + CAM_Z - board_z
    center = pixel_to_base(*det["center_px"], T06, board_z)
    size = (det["side_px"] - SIDE_OFFSET_PX) * depth / FOCAL_PX

    # The board's top edge in the image, as a direction in the base frame.
    a = math.radians(det["angle_deg"])
    edge = math.cos(a) * -R[:, 0] + math.sin(a) * R[:, 1]
    phi = math.atan2(edge[1], edge[0])
    nominal_phi = frames.board_yaw_base(robot_name, board=nominal)
    k = round((nominal_phi - phi) / (math.pi / 2))
    yaw_base = phi + k * math.pi / 2
    base_yaw = math.atan2(frames.base_pose(robot_name)[1][1, 0], frames.base_pose(robot_name)[1][0, 0])
    yaw = math.atan2(math.sin(yaw_base + base_yaw), math.cos(yaw_base + base_yaw))
    return {"center": frames.base_to_world(center, robot_name), "size": float(size), "yaw": yaw}
