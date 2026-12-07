"""CP2 · Camera → pixel (slide 15–26).

Hệ camera {C} theo quy ước optical: x sang phải, y xuống, z ra trước.
K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]. Mảng điểm có dạng (N, 3), mảng pixel (N, 2).
"""
from __future__ import annotations

import numpy as np


def normalize(K, uv) -> np.ndarray:
    """Pixel (N, 2) → toạ độ chuẩn hoá (N, 2): x = (u - cx) / fx, y = (v - cy) / fy. (cho sẵn)"""
    uv = np.atleast_2d(np.asarray(uv, float))
    K = np.asarray(K, float)
    # Đã sửa lỗi B1: cx nằm ở K[0, 2] và cy nằm ở K[1, 2] (bản gốc bị tráo hai chỉ số này)
    x = (uv[:, 0] - K[0, 2]) / K[0, 0]
    y = (uv[:, 1] - K[1, 2]) / K[1, 1]
    return np.column_stack([x, y])


def project(K, P_C):
    """Chiếu điểm 3D trong {C} lên ảnh.

    Trả (uv, valid): uv (N, 2) là toạ độ pixel; valid (N,) kiểu bool, bằng True khi Z > 0.
    Điểm không hợp lệ (Z ≤ 0) có uv = NaN.
    Ví dụ (slide 19): K có f = 800, (cx, cy) = (640, 360); (1; 0,5; 10) → (720; 400).
    """
    # Chuyển ma trận nội tham số K và mảng điểm 3D sang mảng float (luôn có dạng 2D (N, 3))
    K = np.asarray(K, dtype=float)
    P_C = np.atleast_2d(np.asarray(P_C, dtype=float))

    # Tách thành phần độ sâu Z; chỉ các điểm nằm phía trước camera (Z > 0) mới chiếu được
    Z = P_C[:, 2]
    valid = Z > 0

    # Khởi tạo mảng pixel (N, 2) bằng NaN cho các điểm không hợp lệ (Z <= 0)
    uv = np.full((P_C.shape[0], 2), np.nan, dtype=float)

    # Mô hình camera pinhole: u = fx * (X / Z) + cx, v = fy * (Y / Z) + cy
    uv[valid, 0] = K[0, 0] * (P_C[valid, 0] / Z[valid]) + K[0, 2]
    uv[valid, 1] = K[1, 1] * (P_C[valid, 1] / Z[valid]) + K[1, 2]
    return uv, valid


def backproject(K, uv, Z) -> np.ndarray:
    """Pixel + độ sâu Z → điểm (N, 3) trong {C}. Dùng normalize().

    Ví dụ: (720; 400) với Z = 10 → (1; 0,5; 10).
    """
    # Đổi pixel (u, v) sang toạ độ chuẩn hoá (x, y) trên mặt phẳng Z = 1
    xy = normalize(K, uv)
    # Chuẩn hoá độ sâu Z thành mảng 1D dài N (hỗ trợ cả Z vô hướng lẫn mảng N phần tử)
    Z_arr = np.broadcast_to(np.asarray(Z, dtype=float), (xy.shape[0],))
    # Khôi phục toạ độ 3D trong hệ camera {C}: X = x * Z, Y = y * Z, Z = Z
    return np.column_stack([xy[:, 0] * Z_arr, xy[:, 1] * Z_arr, Z_arr])


def ray(K, uv) -> np.ndarray:
    """Tia đơn vị (N, 3) qua tâm chiếu và pixel (slide 21). Dùng normalize().

    Ví dụ: (720; 400) → hướng (0,1; 0,05; 1) chuẩn hoá. Mọi điểm 3D chiếu vào cùng một pixel đều nằm trên tia này.
    """
    # Đổi pixel (u, v) sang toạ độ chuẩn hoá (x, y) trên mặt phẳng Z = 1
    xy = normalize(K, uv)
    # Vector hướng chưa chuẩn hoá đi từ tâm quang học (0, 0, 0) qua điểm (x, y, 1)
    dirs = np.column_stack([xy, np.ones(xy.shape[0], dtype=float)])
    # Chia cho độ dài (chuẩn L2) của từng vector để thu được tia đơn vị
    norms = np.linalg.norm(dirs, axis=1, keepdims=True)
    return dirs / norms


def depth_from_ground(K, v, h) -> np.ndarray:
    """Độ sâu Z (m) của điểm chạm đất ở hàng pixel v, camera cao h (m), trục quang song song mặt đất (slide 22).

    Z = fy·h / (v − cy). NaN khi v ≤ cy (điểm ở trên đường chân trời).
    Ví dụ: h = 0,6; v = 400 → 12 m; v = 440 → 6 m.
    """
    # Chuyển K và hàng pixel v sang mảng float
    K = np.asarray(K, dtype=float)
    v_arr = np.asarray(v, dtype=float)
    # Hiệu (v - cy): nếu <= 0 tức là pixel nằm ngang hoặc cao hơn đường chân trời (không cắt mặt đất)
    denom = v_arr - K[1, 2]
    # Tắt cảnh báo chia 0 tạm thời vì np.where sẽ gán NaN cho các phần tử denom <= 0
    with np.errstate(divide="ignore", invalid="ignore"):
        Z = np.where(denom > 0, K[1, 1] * float(h) / denom, np.nan)
    return Z


def reprojection_rmse(uv, uv_hat) -> float:
    """Sai số tái chiếu e = sqrt(mean ‖u_i − û_i‖²) (px), bỏ qua cặp có NaN (slide 25).

    Ví dụ: độ lệch 0,3; 0,4; 0,5 px → 0,41 px.
    """
    # Chuyển hai mảng pixel sang dạng 2D (N, 2)
    uv = np.atleast_2d(np.asarray(uv, dtype=float))
    uv_hat = np.atleast_2d(np.asarray(uv_hat, dtype=float))
    # Tính bình phương khoảng cách Euclid ||u_i - û_i||^2 = (du)^2 + (dv)^2 cho từng cặp điểm
    sq_err = np.sum((uv - uv_hat) ** 2, axis=1)
    # Bỏ qua các cặp chứa NaN hoặc Inf
    sq_err = sq_err[np.isfinite(sq_err)]
    if sq_err.size == 0:
        return float("nan")
    # Căn bậc hai của trung bình bình phương sai số (RMSE, đơn vị pixel)
    return float(np.sqrt(np.mean(sq_err)))


# ---------------------------------------------------------------- cho sẵn
def height_px(f, H, Z):
    """Chiều cao trong ảnh (px) của vật cao H (m) ở khoảng cách Z (m): h = f·H/Z (slide 20)."""
    return f * np.asarray(H, float) / np.asarray(Z, float)


def distort(xy, k1, k2=0.0) -> np.ndarray:
    """Biến dạng xuyên tâm trên toạ độ chuẩn hoá: (1 + k1·r² + k2·r⁴)·(x, y) (slide 24)."""
    xy = np.atleast_2d(np.asarray(xy, float))
    r2 = np.sum(xy ** 2, axis=1, keepdims=True)
    return (1 + k1 * r2 + k2 * r2 ** 2) * xy
