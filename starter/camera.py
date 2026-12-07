"""CP2 · Camera → pixel (slide 15–26).

Hệ camera {C} theo quy ước optical: x sang phải, y xuống, z ra trước.
K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]. Mảng điểm có dạng (N, 3), mảng pixel (N, 2).
"""
from __future__ import annotations

import numpy as np


def normalize(K, uv) -> np.ndarray:
    """Pixel (N, 2) → toạ độ chuẩn hoá (N, 2): x = (u - cx) / fx, y = (v - cy) / fy. (cho sẵn, đã sửa B1)"""
    uv = np.atleast_2d(np.asarray(uv, float))
    K = np.asarray(K, float)
    x = (uv[:, 0] - K[0, 2]) / K[0, 0]  # B1 đã sửa: cx là K[0,2], fx là K[0,0]
    y = (uv[:, 1] - K[1, 2]) / K[1, 1]  # cy là K[1,2], fy là K[1,1]
    return np.column_stack([x, y])


def project(K, P_C):
    """Chiếu điểm 3D trong {C} lên ảnh.

    Trả (uv, valid): uv (N, 2) là toạ độ pixel; valid (N,) kiểu bool, bằng True khi Z > 0.
    Điểm không hợp lệ (Z ≤ 0) có uv = NaN.
    Ví dụ (slide 19): K có f = 800, (cx, cy) = (640, 360); (1; 0,5; 10) → (720; 400).
    """
    P_C = np.atleast_2d(np.asarray(P_C, float))
    u = K[0, 0] * P_C[:, 0] / P_C[:, 2] + K[0, 2]   # u = fx·X/Z + cx
    v = K[1, 1] * P_C[:, 1] / P_C[:, 2] + K[1, 2]   # v = fy·Y/Z + cy
    valid = P_C[:, 2] > 0
    u = np.where(valid, u, np.nan)
    v = np.where(valid, v, np.nan)
    return np.column_stack([u, v]), valid


def backproject(K, uv, Z) -> np.ndarray:
    """Pixel + độ sâu Z → điểm (N, 3) trong {C}. Dùng normalize().

    Ví dụ: (720; 400) với Z = 10 → (1; 0,5; 10).
    """
    xy = normalize(K, uv)               # toạ độ chuẩn hoá (x, y) = (X/Z, Y/Z)
    return np.column_stack([xy[:, 0] * Z, xy[:, 1] * Z, Z])


def ray(K, uv) -> np.ndarray:
    """Tia đơn vị (N, 3) qua tâm chiếu và pixel (slide 21). Dùng normalize().

    Ví dụ: (720; 400) → hướng (0,1; 0,05; 1) chuẩn hoá. Mọi điểm 3D chiếu vào cùng một pixel đều nằm trên tia này.
    """
    xy = normalize(K, uv)
    d = np.column_stack([xy, np.ones(len(xy))])
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def depth_from_ground(K, v, h) -> np.ndarray:
    """Độ sâu Z (m) của điểm chạm đất ở hàng pixel v, camera cao h (m), trục quang song song mặt đất (slide 22).

    Z = fy·h / (v − cy). NaN khi v ≤ cy (điểm ở trên đường chân trời).
    Ví dụ: h = 0,6; v = 400 → 12 m; v = 440 → 6 m.
    """
    v = np.asarray(v, float)
    cy = K[1, 2]
    fy = K[1, 1]
    Z = fy * h / (v - cy)
    return np.where(v > cy, Z, np.nan)  # v ≤ cy: tia nhìn ngang hoặc hướng lên, không cắt đất


def reprojection_rmse(uv, uv_hat) -> float:
    """Sai số tái chiếu e = sqrt(mean ‖u_i − û_i‖²) (px), bỏ qua cặp có NaN (slide 25).

    Ví dụ: độ lệch 0,3; 0,4; 0,5 px → 0,41 px.
    """
    uv = np.atleast_2d(np.asarray(uv, float))
    uv_hat = np.atleast_2d(np.asarray(uv_hat, float))
    d2 = np.sum((uv - uv_hat) ** 2, axis=1)
    d2 = d2[np.isfinite(d2)]            # bỏ qua cặp có NaN
    return float(np.sqrt(np.mean(d2)))


# ---------------------------------------------------------------- cho sẵn
def height_px(f, H, Z):
    """Chiều cao trong ảnh (px) của vật cao H (m) ở khoảng cách Z (m): h = f·H/Z (slide 20)."""
    return f * np.asarray(H, float) / np.asarray(Z, float)


def distort(xy, k1, k2=0.0) -> np.ndarray:
    """Biến dạng xuyên tâm trên toạ độ chuẩn hoá: (1 + k1·r² + k2·r⁴)·(x, y) (slide 24)."""
    xy = np.atleast_2d(np.asarray(xy, float))
    r2 = np.sum(xy ** 2, axis=1, keepdims=True)
    return (1 + k1 * r2 + k2 * r2 ** 2) * xy
