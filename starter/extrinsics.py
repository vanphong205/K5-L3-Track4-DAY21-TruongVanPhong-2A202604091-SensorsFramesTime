"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    # Lấy khoảng thời gian [t0, t1] của đoạn cần xét (mặc định là "S0" - lúc robot đứng yên)
    t0, t1 = log.segment(segment)

    # Bước 1: Tìm tâm hình trụ của các cọc từ dữ liệu LiDAR (trả về toạ độ 3D trong hệ LiDAR {L})
    cen = scan_centers(log.lidar, calib["pole_radius"])
    # Lấy timestamp của từng vòng quét ứng với từng tâm cọc và lọc các mẫu nằm trong [t0, t1]
    stamps = log.lidar["scan_stamp"][cen["scan_id"]]
    m_lidar = (stamps >= t0) & (stamps <= t1)

    # Tính tâm trung bình theo từng pole_id bên phía LiDAR (vì robot đứng yên nên các vòng quét đo cùng một chỗ)
    lidar_means = {}
    for pid in np.unique(cen["pole_id"][m_lidar]):
        mask_pid = m_lidar & (cen["pole_id"] == pid)
        lidar_means[int(pid)] = cen["c_L"][mask_pid].mean(axis=0)

    # Bước 2: Lọc dữ liệu camera theo thời điểm đo thật t_meas trong đoạn [t0, t1], rồi tính trung bình (u, v) theo pole_id
    cam = log.camera
    m_cam = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_means = {}
    for pid in np.unique(cam["pole_id"][m_cam]):
        mask_pid = m_cam & (cam["pole_id"] == pid)
        cam_means[int(pid)] = np.array([cam["u"][mask_pid].mean(), cam["v"][mask_pid].mean()], dtype=float)

    # Chỉ giữ lại các cọc xuất hiện ở CẢ LiDAR và camera, sắp xếp pole_id tăng dần
    common_ids = sorted(set(lidar_means) & set(cam_means))
    pole_id_arr = np.asarray(common_ids, dtype=int)
    c_L = np.asarray([lidar_means[pid] for pid in common_ids], dtype=float)
    uv_cam = np.asarray([cam_means[pid] for pid in common_ids], dtype=float)

    # Bước 3: Chuyển tâm cọc từ hệ LiDAR {L} sang hệ camera {C} bằng ma trận T_C_L = (T_B_C)^(-1) @ T_B_L
    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    p_C = frames.transform(T_C_L, c_L)

    # Bước 4: Chiếu điểm 3D trong {C} lên ảnh camera (ra toạ độ pixel dự đoán uv_lidar)
    uv_lidar, _ = camera.project(calib["K"], p_C)

    # Độ lệch pixel (LiDAR trừ camera): nếu calib chuẩn thì du và dv phải gần 0
    du = uv_lidar[:, 0] - uv_cam[:, 0]
    dv = uv_lidar[:, 1] - uv_cam[:, 1]

    return {
        "pole_id": pole_id_arr,
        "Z": p_C[:, 2],
        "du": du,
        "dv": dv,
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    # Chuyển độ sâu Z và độ lệch ngang du sang mảng float 1D
    Z = np.asarray(Z, dtype=float)
    du = np.asarray(du, dtype=float)
    f = float(f)

    # Kiểm tra biên: muốn tách hai hệ số a và b trong đường thẳng du = a + b*(1/Z) cần ít nhất 2 khoảng cách khác nhau
    if Z.size < 2 or np.ptp(Z) < 1e-9:
        raise ValueError("Cần ít nhất 2 cọc ở khoảng cách Z khác nhau để phân loại lệch xoay/tịnh tiến.")

    # Lập ma trận thiết kế A có 2 cột [1, 1/Z] để giải bình phương tối thiểu cho du = a*1 + b*(1/Z):
    # - Hệ số a (không phụ thuộc Z) ứng với lệch xoay quanh trục đứng: du ≈ f * tan(theta)
    # - Hệ số b (tỉ lệ với 1/Z) ứng với lệch tịnh tiến ngang: du ≈ f * d / Z
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    (a, b), *_ = np.linalg.lstsq(A, du, rcond=None)
    a, b = float(a), float(b)

    # Đổi ngược từ pixel sang góc (độ) và độ dịch (mét)
    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)

    # Phân loại nguyên nhân chính dựa trên ngưỡng thực nghiệm:
    # - |d| < 1 cm (0.01 m) -> chủ yếu do lệch xoay ("rotation")
    # - |a| < 1 px          -> chủ yếu do lệch tịnh tiến ("translation")
    # - Ngược lại           -> cả hai ("both")
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"

    return {
        "a_px": a,
        "b_px_m": b,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    # Tính sai số pixel hiện tại trên đoạn S0 (gọi 1 lần để lấy c_L và uv_cam dùng lại trong vòng lặp)
    res = pole_residuals(log, calib, "S0")
    rms_before = float(np.sqrt(np.mean(res["du"] ** 2 + res["dv"] ** 2)))

    # Nếu chưa có ước lượng ban đầu từ classify_offset thì tự tính để làm tâm cho lưới tìm kiếm
    K = np.asarray(calib["K"], dtype=float)
    if init is None:
        init = classify_offset(res["Z"], res["du"], float(K[0, 0]))

    # Chuẩn bị sẵn ma trận cũ và T_C_B để bên trong vòng lặp không phải nghịch đảo lại nhiều lần
    T_B_L_old = np.asarray(calib["T_B_L"], dtype=float)
    R_old = T_B_L_old[:3, :3]
    t_old = T_B_L_old[:3, 3]
    T_C_B = frames.inv_T(calib["T_B_C"])
    c_L = res["c_L"]
    uv_cam = res["uv_cam"]

    def build_T_B_L(theta_deg: float, d_m: float) -> np.ndarray:
        """Dựng T_B_L mới từ góc hiệu chỉnh theta_deg (độ) và độ dịch ngang d_m (m) theo quy ước lab."""
        R_new = frames.rot_z(np.radians(theta_deg)) @ R_old
        t_new = t_old + np.array([0.0, d_m, 0.0], dtype=float)
        return frames.make_T(R_new, t_new)

    def cost(theta_deg: float, d_m: float) -> float:
        """Chiếu lại tâm cọc với (theta_deg, d_m) thử nghiệm và trả về sai số RMS pixel."""
        T_C_L = frames.chain(T_C_B, build_T_B_L(theta_deg, d_m))
        p_C = frames.transform(T_C_L, c_L)
        uv_hat, _ = camera.project(K, p_C)
        return camera.reprojection_rmse(uv_cam, uv_hat)

    # Bước 1: Quét lưới thô 31x31 quanh giá trị ước lượng ban đầu
    thetas_coarse = np.linspace(init["theta_deg"] - span_deg, init["theta_deg"] + span_deg, 31)
    ds_coarse = np.linspace(init["d_m"] - span_m, init["d_m"] + span_m, 31)
    best_th, best_d, best_rms = float(init["theta_deg"]), float(init["d_m"]), float("inf")
    for th in thetas_coarse:
        for d in ds_coarse:
            err = cost(float(th), float(d))
            if err < best_rms:
                best_rms, best_th, best_d = err, float(th), float(d)

    # Bước 2: Quét lưới mịn 31x31 quanh điểm tốt nhất vừa tìm được (bước mịn = 1/10 bước thô)
    thetas_fine = np.linspace(best_th - span_deg / 10.0, best_th + span_deg / 10.0, 31)
    ds_fine = np.linspace(best_d - span_m / 10.0, best_d + span_m / 10.0, 31)
    for th in thetas_fine:
        for d in ds_fine:
            err = cost(float(th), float(d))
            if err < best_rms:
                best_rms, best_th, best_d = err, float(th), float(d)

    # Tạo bản sao calib để không sửa đè lên dict calib gốc bên ngoài
    calib_new = dict(calib)
    calib_new["T_B_L"] = build_T_B_L(best_th, best_d)

    info = {
        "theta_deg": float(best_th),
        "d_m": float(best_d),
        "rms_before_px": float(rms_before),
        "rms_after_px": float(best_rms),
    }
    return calib_new, info
