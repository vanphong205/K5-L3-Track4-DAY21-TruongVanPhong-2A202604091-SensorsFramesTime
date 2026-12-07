# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (trợ lý AI) | Lập kế hoạch thực hiện lab, giải thích công thức toán học (camera pinhole, ma trận $SE(3)$, nội suy pose, deskew), hỗ trợ viết mã kèm comment giải thích trong `starter/*.py` và tổng hợp số liệu từ `results/*.json` vào `submission/REPORT.md`. | Không phát hiện gợi ý mã sai sau khi kiểm thử; toàn bộ mã và báo cáo đều được kiểm tra độc lập bằng `pytest` từng checkpoint (`run.py check CP1`–`CP5`), chấm thử (`evaluate.py`) và đối chiếu trực tiếp từng con số với `results/*.json`. |

**Kết quả tự kiểm chứng và cách kiểm tra:**
1. **Kiểm chứng chéo độ lệch thời gian $\tau$ bằng hai phương pháp độc lập (`results/cp5_time.json`):** Phương pháp quét đường cost trên ảnh chiếu (`estimate_tau`) cho kết quả `tau_ms = 97.25 ms`. Kiểm tra lại bằng độ dời trong hệ thế giới `{W}` khi chưa bù thời gian (`world_shift_tau0`): ở đoạn chạy thẳng `S1` (`v_S1 = 1.4999 m/s`), tâm cọc dịch `dx_S1_m = 0.1460 m`, suy ra `dx_S1 / v_S1 = 97.34 ms`; ở `S2` (`v_S2 = 0.7500 m/s`), tâm cọc dịch `dx_S2_m = 0.0753 m`, suy ra `dx_S2 / v_S2 = 100.43 ms`, và tỉ số `dx_S1 / dx_S2 = 1.94` khớp với tỉ lệ vận tốc `2.0`. Sau khi bù `tau = 97.25 ms` (`world_shift_tau_est`), độ dời cọc giảm về gần 0 (`0.0002 m` ở S1 và `0.0023 m` ở S2).
2. **Kiểm chứng tay phép đổi hệ `{L} → {B} → {C}` (`results/cp3_frames.json`):** Tự tính lại điểm ví dụ slide 36 `${}^L p = (6, -1, -0.6)$ sang `{B}` là $(6, -1, 0.3)$ rồi sang `{C}` cho ra `[1.0, 0.3, 5.7]`, khớp hoàn toàn với `slide36_C_p` trong `results/cp3_frames.json`.

## Việc tốn nhiều thời gian nhất

Nắm vững quy ước hệ toạ độ (`{L} → {B} → {W} → {B} → {C}`, thứ tự nhân ma trận từ phải sang trái, đổi trục optical ↔ body) và luồng bù chuyển động theo thời gian ở CP5 (`project_center_at_camera_time`, `deskew_scan`, và lý do phải `np.unwrap` góc yaw trước khi nội suy để không bị nhảy $2\pi$).

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra ngay nguồn timestamp (`t_meas` lúc đo thật so với `t_recv` lúc driver nhận), độ ổn định tần số / khoảng mất mẫu (gaps, jitter) của từng luồng cảm biến, và thu một đoạn log có cả **đứng yên** (nhìn thấy vật ở nhiều khoảng cách gần–xa như S0) lẫn **quay tại chỗ** (như S3) để tách riêng sai số lắp đặt extrinsics khỏi độ trễ thời gian $\tau$ trước khi chạy các bài toán nhận thức 3D.
