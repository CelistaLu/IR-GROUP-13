"""Offline: call A's own unique_pose on synthetic corners of the board at known poses.

Camera: 320x240, hfov 1.047 rad (tb3_rgb.sdf.xacro), ideal pinhole, no distortion.
Board centre 0.22 m above the optical axis. 'yaw' = camera turned away from facing the board
(0 = board centred and fronto-parallel). Corners are rounded to integer pixels like approxPolyDP
contour points, with a random sub-pixel placement per trial; optional extra corner jitter.
"""
import math, sys
from types import SimpleNamespace
import numpy as np
import cv2

sys.path.insert(0, sys.argv[1])  # A's vision directory (ea4a210)
from sign_detection_node import unique_pose  # noqa: E402  (A's function, unmodified)
from pnp_probe import BOARD, MAX_RMS_PX  # noqa: E402

W, H, HFOV = 320, 240, 1.047
f = W / (2 * math.tan(HFOV / 2))
K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.]])
info = SimpleNamespace(k=K.ravel().tolist(), d=[])
rng = np.random.default_rng(7)


def corners(depth, yaw_deg, jitter_px, lateral):
    # Board frame -> camera optical frame (x right, y down, z forward), board facing the camera.
    yaw = math.radians(yaw_deg)
    R_cam = np.array([[math.cos(yaw), 0, -math.sin(yaw)], [0, 1, 0], [math.sin(yaw), 0, math.cos(yaw)]])
    centre = np.array([lateral, -0.22, depth])
    pts = (R_cam @ (BOARD + centre).T).T          # camera rotated about its vertical axis
    uv = (K @ pts.T).T
    uv = uv[:, :2] / uv[:, 2:]
    uv = np.round(uv + rng.uniform(-.5, .5, 2)) + rng.normal(0, jitter_px, uv.shape)
    return uv


print(f"A's MAX_RMS_PX = {MAX_RMS_PX}; fx = {f:.1f} px")
print("outcome per 300 trials: accepted (exactly one IPPE solution) / ambiguous (two qualify) / none")
for jitter in (0.0, 0.7):
    print(f"\n-- extra corner jitter sigma {jitter} px")
    for depth in (1.0, 1.4, 2.0):
        row = []
        for yaw_deg in (0, 3, 6, 8, 9.5, 12, 15, 20):
            n_ok = n_two = n_none = 0
            for _ in range(300):
                uv = corners(depth, yaw_deg, jitter, rng.uniform(-.02, .02))
                d = {"corners_tl_tr_br_bl": uv.tolist()}
                _, rots, trans, _ = cv2.solvePnPGeneric(BOARD, uv.astype(np.float64), K, None, flags=cv2.SOLVEPNP_IPPE)
                result = unique_pose(d, info)
                if result is not None:
                    n_ok += 1
                else:
                    # Count how many IPPE solutions qualify, using A's own criteria.
                    q = 0
                    for rvec, tvec in zip(rots, trans):
                        R, _ = cv2.Rodrigues(rvec)
                        proj, _ = cv2.projectPoints(BOARD, rvec, tvec, K, None)
                        rms = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - uv) ** 2, axis=1))))
                        if (BOARD @ R.T + tvec.ravel())[:, 2].min() > 0 and rms <= MAX_RMS_PX:
                            q += 1
                    n_two += q >= 2
                    n_none += q == 0
            row.append(f"{yaw_deg:>4}deg {n_ok*100//300:3d}/{n_two*100//300:3d}/{n_none*100//300:3d}%")
        print(f"  depth {depth} m: " + "  ".join(row))


def board_tilted(depth, alpha_deg):
    """Robot facing the board centre, board itself turned by alpha (oblique incidence)."""
    a = math.radians(alpha_deg)
    R_board = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    pts = (R_board @ BOARD.T).T + np.array([0, -0.22, depth])
    uv = (K @ pts.T).T
    uv = uv[:, :2] / uv[:, 2:]
    return np.round(uv + rng.uniform(-.5, .5, 2))


print("\n-- board turned by incidence angle (camera centred on it), no extra jitter: accepted %")
for depth in (1.4, 1.8, 2.0, 2.5):
    row = []
    for alpha in (0, 10, 20, 30, 40, 50):
        ok = sum(unique_pose({"corners_tl_tr_br_bl": board_tilted(depth, alpha).tolist()}, info) is not None
                 for _ in range(300))
        row.append(f"{alpha:>2}deg {ok*100//300:3d}%")
    print(f"  depth {depth} m: " + "  ".join(row))
