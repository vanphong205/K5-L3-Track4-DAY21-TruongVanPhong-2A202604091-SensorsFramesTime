"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    # Chuyển trục thời gian odom và các thời điểm cần tra cứu sang mảng float
    t_odom = np.asarray(odom["t"], dtype=float)
    tq = np.asarray(t_query, dtype=float)

    # Kiểm tra ngoại suy: không cho phép truy vấn ngoài khoảng thời gian có dữ liệu của odom
    # (giống cơ chế an toàn của tf2 trong ROS để tránh dự đoán bừa khi mất dữ liệu)
    if tq.size > 0 and (np.any(tq < t_odom[0]) or np.any(tq > t_odom[-1])):
        raise ExtrapolationError(
            f"Thời điểm truy vấn nằm ngoài khoảng odom [{t_odom[0]:.3f}, {t_odom[-1]:.3f}]."
        )

    # Quan trọng: phải unwrap góc yaw trước khi nội suy tuyến tính!
    # Lý do: nếu góc nhảy qua mốc ±pi (ví dụ từ +179° sang -179°), nội suy trực tiếp sẽ ra 0° (quay ngược 180°)
    # thay vì đi qua 180°. Hàm np.unwrap cộng/trừ bội số 2*pi để chuỗi góc liên tục.
    yaw_unwrapped = np.unwrap(np.asarray(odom["yaw"], dtype=float))

    # Nội suy tuyến tính từng thành phần (x, y, yaw) tại các mốc thời gian tq
    x = np.asarray(np.interp(tq, t_odom, np.asarray(odom["x"], dtype=float)), dtype=float)
    y = np.asarray(np.interp(tq, t_odom, np.asarray(odom["y"], dtype=float)), dtype=float)
    yaw = np.asarray(np.interp(tq, t_odom, yaw_unwrapped), dtype=float)
    return x, y, yaw


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    # Chuẩn hoá đầu vào về đúng kích thước (N, 3) cho điểm và (N,) cho hai mảng thời gian
    c_L = np.atleast_2d(np.asarray(c_L, dtype=float))
    t_point = np.atleast_1d(np.asarray(t_point, dtype=float))
    t_cam = np.atleast_1d(np.asarray(t_cam, dtype=float))

    # Bước 1: Đưa tâm cọc từ hệ LiDAR {L} sang hệ đế robot {B} (lắp cố định trên xe)
    p_B_lidar = frames.transform(calib["T_B_L"], c_L)

    # Bước 2: Đưa từ hệ đế robot {B} lúc điểm được quét (t_point) ra hệ thế giới cố định {W}:
    # p_W = R(yaw_1) @ p_B + [x_1, y_1, 0]
    x1, y1, yaw1 = interp_pose(t_point, odom)
    R1 = lib_rot_z_batch(yaw1)
    t1 = np.column_stack([x1, y1, np.zeros_like(x1)])
    p_W = np.einsum("nij,nj->ni", R1, p_B_lidar) + t1

    # Bước 3: Vì robot đã di chuyển giữa t_point và t_cam, đưa điểm từ {W} về lại {B} tại đúng lúc camera chụp (t_cam):
    # p_B_cam = R(yaw_2)^T @ (p_W - [x_2, y_2, 0])  (chỉ số "nji,nj->ni" trong einsum tương đương nhân ma trận chuyển vị R^T)
    x2, y2, yaw2 = interp_pose(t_cam, odom)
    R2 = lib_rot_z_batch(yaw2)
    t2 = np.column_stack([x2, y2, np.zeros_like(x2)])
    p_B_cam = np.einsum("nji,nj->ni", R2, p_W - t2)

    # Bước 4: Đưa từ hệ đế robot {B} sang hệ camera {C} bằng nghịch đảo của T_B_C
    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_B_cam)

    # Bước 5: Chiếu các điểm 3D trong {C} lên ảnh pixel bằng ma trận nội tham số K
    uv, _ = camera.project(calib["K"], p_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    # Nếu không truyền lưới thử nghiệm, tạo lưới mặc định từ -50 ms đến +250 ms, bước 2 ms
    if grid_ms is None:
        grid = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    else:
        grid = np.asarray(grid_ms, dtype=float)

    # Lưu đường cong sai số RMS theo từng đoạn chuyển động và đường tổng hợp để vẽ biểu đồ phân tích
    curves = {"grid_ms": [float(g) for g in grid], **{seg: [] for seg in segments}, "total": []}
    best_coarse_ms = float(grid[0])
    best_coarse_sse = float("inf")

    # Bước 1: Quét lưới thô để tìm vùng có tổng bình phương sai số (sum of squared errors) nhỏ nhất
    for g_ms in grid:
        tau = float(g_ms) / 1000.0  # Đổi từ ms sang giây
        sse = 0.0
        total_n = 0
        for seg in segments:
            rms, n = tau_cost(log, calib, tau, seg)
            curves[seg].append(float(rms))
            # Cộng dồn theo trọng số số điểm: sum(rms^2 * n)
            if n > 0 and np.isfinite(rms):
                sse += (float(rms) ** 2) * n
                total_n += n
        total_rms = float(np.sqrt(sse / total_n)) if total_n > 0 else float("nan")
        curves["total"].append(total_rms)
        if total_n > 0 and sse < best_coarse_sse:
            best_coarse_sse = sse
            best_coarse_ms = float(g_ms)

    # Bước 2: Quét lưới mịn ±3 ms quanh điểm tốt nhất ở bước 1, bước nhảy 0.25 ms để tăng độ chính xác
    fine_grid = np.arange(best_coarse_ms - 3.0, best_coarse_ms + 3.0 + 1e-9, 0.25)
    best_fine_ms = best_coarse_ms
    best_fine_sse = float("inf")
    for g_ms in fine_grid:
        tau = float(g_ms) / 1000.0
        sse = 0.0
        total_n = 0
        for seg in segments:
            rms, n = tau_cost(log, calib, tau, seg)
            if n > 0 and np.isfinite(rms):
                sse += (float(rms) ** 2) * n
                total_n += n
        if total_n > 0 and sse < best_fine_sse:
            best_fine_sse = sse
            best_fine_ms = float(g_ms)

    return float(best_fine_ms) / 1000.0, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    # Lấy tâm các cọc trong hệ LiDAR {L} và tính thời điểm đo ứng với giá trị tau đang thử
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_pt = log.lidar["scan_stamp"][cen["scan_id"]] - float(tau) + cen["t_rel"]
    odom_t0, odom_t1 = float(log.odom["t"][0]), float(log.odom["t"][-1])

    def mean_pole_x_world(seg: str) -> dict[int, float]:
        """Đưa tâm cọc trong một đoạn về hệ thế giới {W} rồi tính trung bình hoành độ x theo từng pole_id."""
        t0, t1 = log.segment(seg)
        # Chỉ giữ các điểm nằm trong đoạn và nằm trong khoảng thời gian hợp lệ của odom
        m = (t_pt >= max(t0, odom_t0)) & (t_pt <= min(t1, odom_t1))
        p_B = frames.transform(calib["T_B_L"], cen["c_L"][m])
        x, y, yaw = interp_pose(t_pt[m], log.odom)
        R = lib_rot_z_batch(yaw)
        p_W = np.einsum("nij,nj->ni", R, p_B) + np.column_stack([x, y, np.zeros_like(x)])
        pids = cen["pole_id"][m]
        return {int(pid): float(p_W[pids == pid, 0].mean()) for pid in np.unique(pids)}

    # Tính vị trí trung bình dọc trục x trong {W} ở đoạn đứng yên (S0) và hai đoạn chạy thẳng (S1, S2)
    x_s0 = mean_pole_x_world("S0")
    x_s1 = mean_pole_x_world("S1")
    x_s2 = mean_pole_x_world("S2")

    # Độ dời trung bình của các cọc thấy ở cả đoạn chạy và đoạn đứng yên S0
    common_s1 = sorted(set(x_s0) & set(x_s1))
    common_s2 = sorted(set(x_s0) & set(x_s2))
    dx_S1_m = float(np.mean([x_s1[pid] - x_s0[pid] for pid in common_s1]))
    dx_S2_m = float(np.mean([x_s2[pid] - x_s0[pid] for pid in common_s2]))

    def seg_speed(seg: str) -> float:
        """Tốc độ trung bình của robot trong đoạn = quãng đường từ đầu đến cuối / thời gian đoạn."""
        t0, t1 = log.segment(seg)
        t0 = max(t0, odom_t0)
        t1 = min(t1, odom_t1)
        x0, y0, _ = interp_pose(t0, log.odom)
        x1, y1, _ = interp_pose(t1, log.odom)
        return float(np.hypot(float(x1) - float(x0), float(y1) - float(y0)) / (t1 - t0))

    v_S1 = seg_speed("S1")
    v_S2 = seg_speed("S2")
    ratio = float(dx_S1_m / dx_S2_m) if abs(dx_S2_m) > 1e-12 else float("nan")

    # Từ công thức dx ≈ v * (tau_thật - tau), suy ra ước lượng tau_thật = tau + dx / v (đổi sang ms)
    return {
        "dx_S1_m": dx_S1_m,
        "dx_S2_m": dx_S2_m,
        "v_S1": v_S1,
        "v_S2": v_S2,
        "ratio": ratio,
        "tau_S1_ms": float((float(tau) + dx_S1_m / v_S1) * 1000.0),
        "tau_S2_ms": float((float(tau) + dx_S2_m / v_S2) * 1000.0),
    }


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    # Bước 1: Đưa toàn bộ điểm trong một vòng quét từ hệ LiDAR {L} sang hệ đế robot {B}
    p_B = frames.transform(calib["T_B_L"], points_L)

    # Bước 2: Mỗi điểm thứ i được bắn tia ở thời điểm khác nhau t_i = t0 + t_rel[i].
    # Nội suy pose của robot tại từng t_i để đưa tất cả các điểm ra hệ thế giới cố định {W}.
    t_pts = float(t0) + np.asarray(t_rel, dtype=float)
    x_i, y_i, yaw_i = interp_pose(t_pts, odom)
    R_i = lib_rot_z_batch(yaw_i)
    p_W = np.einsum("nij,nj->ni", R_i, p_B) + np.column_stack([x_i, y_i, np.zeros_like(x_i)])

    # Bước 3: Đưa toàn bộ các điểm từ {W} về chung một mốc hệ đế robot {B} tại thời điểm t0 (đầu vòng quét).
    # Vì (R0^T @ (p_W - t0_vec)^T)^T = (p_W - t0_vec) @ R0 nên nhân bên phải với R0 cho ngay kết quả (N, 3).
    x0, y0, yaw0 = interp_pose(float(t0), odom)
    R0 = frames.rot_z(float(yaw0))
    t0_vec = np.array([float(x0), float(y0), 0.0], dtype=float)
    return (p_W - t0_vec) @ R0


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    # Đã sửa lỗi B4: phải trả về cam["t_meas"] (thời điểm camera thật sự chụp/giữa lúc phơi sáng).
    # Bản gốc trả về cam["t_recv"] (thời điểm driver nhận được ảnh, trễ hơn 30 ms), khiến tau ước lượng
    # bị sai lệch đúng bằng độ trễ truyền ảnh 30 ms đó.
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
