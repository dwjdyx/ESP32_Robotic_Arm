"""Pixel-to-table coordinate conversion using homography.

Mode A (homography, default):
    Pixel (u,v) → H → (X, Y) on table. Z = TABLE_Z.
    Requires: H computed by compute_homography.py, camera FIXED.

Mode B (plane ray intersection, legacy):
    Pixel → undistort → camera ray → intersect table plane.
    Requires: camera intrinsics, hand-eye X, FK.
    Set USE_HOMOGRAPHY = False to use this mode.
"""

import numpy as np
from pathlib import Path

# ================= CONFIG =================

BASE_DIR = Path(__file__).resolve().parent
HOMOGRAPHY_FILE = BASE_DIR / "table_homography.npz"
CAMERA_FILE = BASE_DIR / "camera_calib_params.npz"
HAND_EYE_FILE = BASE_DIR / "hand_eye_result.npz"

# Desktop Z coordinate in robot base frame (mm)
TABLE_Z = -80.0

# True = use homography (simple, no FK/K/X needed)
# False = use ray-plane intersection (legacy, needs camera calib + hand-eye + FK)
USE_HOMOGRAPHY = True

# Fixed camera pose (only used in ray-plane mode)
INIT_THETA = [14.0, -84.0, -204.0, -90.0, -90.0]

# ===========================================


def _load_homography():
    if not HOMOGRAPHY_FILE.is_file():
        raise FileNotFoundError(
            f"Homography file not found: {HOMOGRAPHY_FILE}\n"
            f"Run compute_homography.py first to generate it."
        )
    with np.load(HOMOGRAPHY_FILE) as d:
        H = np.asarray(d["H"], dtype=np.float64)
    if H.shape != (3, 3):
        raise ValueError(f"H must be 3x3, got {H.shape}")
    return H


def _load_camera_params():
    if not CAMERA_FILE.is_file():
        raise FileNotFoundError(f"Camera params not found: {CAMERA_FILE}")
    with np.load(CAMERA_FILE) as d:
        K = np.asarray(d["mtx"], dtype=np.float64)
        dist = np.asarray(d["dist"], dtype=np.float64)
    return K, dist


def _load_hand_eye():
    if not HAND_EYE_FILE.is_file():
        raise FileNotFoundError(f"Hand-eye result not found: {HAND_EYE_FILE}")
    with np.load(HAND_EYE_FILE) as d:
        T = np.asarray(d["T_cam2gripper"], dtype=np.float64)
    return T


# ---- Mode A: Homography ----

def _pixel_to_table_homography(u, v):
    H = _load_homography()
    p = H @ np.array([u, v, 1.0], dtype=np.float64)
    X, Y = p[0] / p[2], p[1] / p[2]
    return np.array([X, Y, TABLE_Z], dtype=np.float64)


# ---- Mode B: Ray-plane intersection (legacy) ----

def _pixel_to_table_ray(u, v):
    import cv2

    K, dist = _load_camera_params()
    T_gripper_camera = _load_hand_eye()

    from homogeneous_transform import forward_kinematics
    T_base_gripper = np.asarray(forward_kinematics(INIT_THETA)[0], dtype=np.float64)
    T_base_camera = T_base_gripper @ T_gripper_camera

    pixel = np.array([[[u, v]]], dtype=np.float64)
    normalized = cv2.undistortPoints(pixel, K, dist)
    x, y = normalized[0, 0]

    d_camera = np.array([x, y, 1.0], dtype=np.float64)
    R = T_base_camera[:3, :3]
    origin = T_base_camera[:3, 3]
    d_base = R @ d_camera

    if abs(d_base[2]) < 1e-8:
        raise ValueError("Camera ray nearly parallel to table")

    lam = (TABLE_Z - origin[2]) / d_base[2]
    if lam <= 0:
        raise ValueError("Table intersection behind camera")

    P = origin + lam * d_base
    P[2] = TABLE_Z
    return P


# ---- Unified entry point ----

def pos_calculate(pixel):
    """Convert image pixel (u, v) to base-frame coordinates (X, Y, Z_table).

    Args:
        pixel: (u, v) tuple of image coordinates.

    Returns:
        numpy array [X, Y, Z] in mm, or None on failure.
    """
    try:
        u, v = float(pixel[0]), float(pixel[1])

        if USE_HOMOGRAPHY:
            P = _pixel_to_table_homography(u, v)
        else:
            P = _pixel_to_table_ray(u, v)

        np.set_printoptions(precision=4, suppress=True)
        print(f"\nPixel: ({u:.1f}, {v:.1f})")
        print(f"Base coords (mm): [{P[0]:.1f}, {P[1]:.1f}, {P[2]:.1f}]")
        return P

    except Exception as e:
        print(f"pos_calculate error: {e}")
        return None


if __name__ == "__main__":
    # Quick test
    test = (320, 180)
    result = pos_calculate(test)
    if result is not None:
        print(f"Result: {result}")