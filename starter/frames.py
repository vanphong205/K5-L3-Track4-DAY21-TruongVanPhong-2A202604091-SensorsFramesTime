"""CP3 · Hệ toạ độ (slide 27–36, 40).

Ký hiệu: T_a_b (4×4) đổi toạ độ của một điểm từ hệ b sang hệ a: p_a = R·p_b + t.
{W} thế giới, {B} đế robot (x ra trước, y sang trái, z lên), {L} LiDAR, {C} camera (optical).
"""
from __future__ import annotations

import numpy as np


def make_T(R, t) -> np.ndarray:
    """Ghép R (3×3) và t (3,) thành T (4×4), hàng cuối [0 0 0 1]."""
    # Tạo ma trận đơn vị 4x4 (có đường chéo chính bằng 1 và hàng cuối sẵn là [0, 0, 0, 1])
    T = np.eye(4, dtype=float)
    # Gán ma trận xoay R (3x3) vào góc trên-trái (3 hàng đầu, 3 cột đầu)
    T[:3, :3] = np.asarray(R, dtype=float)
    # Gán vector tịnh tiến t (x, y, z) vào cột cuối của 3 hàng đầu
    T[:3, 3] = np.asarray(t, dtype=float).reshape(3)
    return T


def rot_z(psi) -> np.ndarray:
    """Ma trận xoay 3×3 quanh trục z một góc psi (rad), chiều dương ngược kim đồng hồ nhìn từ trên.

    Ví dụ (slide 30): rot_z(pi/2) @ (2, 0, 0) = (0, 2, 0).
    """
    # Tính cos và sin của góc xoay psi (đơn vị radian)
    c = float(np.cos(psi))
    s = float(np.sin(psi))
    # Ma trận xoay 3D quanh trục đứng z (chiều dương ngược kim đồng hồ nhìn từ trên xuống):
    # - Trục x mới hướng sang (cos, sin, 0), trục y mới hướng sang (-sin, cos, 0), trục z giữ nguyên
    # Ví dụ: xoay điểm (2, 0, 0) góc +90° (pi/2) sẽ ra (0, 2, 0)
    return np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=float)


def inv_T(T) -> np.ndarray:
    """Nghịch đảo phép biến đổi cứng bằng công thức [Rᵀ, −Rᵀt] (slide 34). Không dùng np.linalg.inv."""
    # Tách phần xoay R (3x3) và phần tịnh tiến t (3,) ra khỏi ma trận T (4x4)
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    t = T[:3, 3]
    # Vì R là ma trận xoay trực giao, nghịch đảo của R chính là chuyển vị R^T (R.T).
    # Từ phương trình đổi điểm: p_a = R @ p_b + t
    # Nhân R^T vào hai vế rồi chuyển vế: p_b = R^T @ p_a - R^T @ t
    # Dùng công thức trực tiếp này giúp chạy nhanh hơn và không cần gọi np.linalg.inv.
    return make_T(R.T, -(R.T @ t))


def lidar_to_camera_T(T_B_L, T_B_C) -> np.ndarray:
    """ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L: đưa điểm từ {L} sang {C} (slide 36). Dùng chain() và inv_T().

    Ví dụ: với calib của lab, ᴸp = (6; −1; −0,6) → ᶜp = (1; 0,3; 5,7).
    """
    # Mục tiêu: đưa điểm từ LiDAR {L} -> đế robot {B} -> camera {C}.
    # - Phép bên phải (chạy trước): T_B_L đưa điểm từ {L} sang {B}.
    # - Phép bên trái (chạy sau): inv_T(T_B_C) chính là T_C_B, đưa điểm từ {B} sang {C}.
    # Ghép lại bằng chain theo thứ tự trái -> phải: T_C_L = T_C_B @ T_B_L.
    return chain(inv_T(T_B_C), T_B_L)


# ---------------------------------------------------------------- cho sẵn
def chain(*Ts) -> np.ndarray:
    """Nhân các phép biến đổi theo đúng thứ tự truyền vào: chain(A, B, C) = A @ B @ C (slide 33). (cho sẵn)"""
    out = np.eye(4)
    for T in Ts:
        # Đã sửa lỗi B2: nhân vào bên phải (out @ T) để giữ đúng thứ tự A @ B @ C.
        # Bản gốc viết T @ out làm thứ tự bị đảo ngược (C @ B @ A).
        out = out @ np.asarray(T, float)
    return out


def transform(T, P) -> np.ndarray:
    """Áp T (4×4) lên các điểm P (N, 3). (cho sẵn)"""
    P = np.atleast_2d(np.asarray(P, float))
    T = np.asarray(T, float)
    return P @ T[:3, :3].T + T[:3, 3]


def R_B_from_C() -> np.ndarray:
    """Ma trận xoay đổi trục {C} optical → {B} body (slide 29): x_B = z_C, y_B = −x_C, z_B = −y_C. (cho sẵn)"""
    # Đã sửa lỗi B3: hàng thứ 2 ứng với trục y_B = -x_C nên phần tử đầu phải là -1.0 (bản gốc ghi +1.0,
    # làm sai dấu y_B và định thức det(R) = -1 bị lật gương thay vì +1).
    return np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
