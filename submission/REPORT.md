# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | _Có thể do sai số hình học tĩnh và sai cấu hình hệ tọa độ, hệ chuẩn ống kính, hoặc sai lệch về góc quay và khoảng cách của lidar so với robot_ |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | _Nguyên nhân có thể do LiDAR quay cần khoảng 50-100 ms để quét hết một vòng, nhưng robot vẫn đang chạy trong lúc đó. Phần mềm lại gộp toàn bộ điểm vào một khung tọa độ như thể robot đứng yên, nên các điểm đo sau bị lệch so với điểm đo trước đúng bằng quãng đường robot đã đi. Hiện tượng này gọi là méo do chuyển động (motion distortion)_ |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | _lệch góc xoay thì tăng tuyến tính theo khoảng cách, méo do xoay sai góc và méo mó do định tuyến thì tăng bậc hai theo khoảng cách_ |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | _méo do chuyển động làm tăng sai số theo khoảng cách và hướng di chuyển_ |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | _S3 là đoạn có vận tốc góc lớn nhất, do đó méo do chuyển động cũng sẽ lớn nhất_ |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | _IMU vì có tần số cao và khả năng chống nhiễu tốt hơn encoder_ |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29.97 | 2 khoảng (2 khung ảnh bị mất): `t = 6.073 s` (dài `0.067 s`) và `t = 9.640 s` (dài `0.066 s`) | — |
| LiDAR | 10.00 | Không có (0 khoảng) | 96.78 |
| odom | 100.00 | Không có (0 khoảng) | 9.85 |
| GNSS | 10.00 | 1 khoảng: `t = 11.950 s` (dài `3.100 s`) | 2052.14 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 23.55, encoder 0.49, giữ mẫu GNSS cuối 45.00 (quãng đường thật đi được là `45.0 m`; giá trị chính xác trong JSON: `err_imu_m = 23.549 m`, `err_encoder_m = 0.486 m`, `err_gnss_hold_m = 45.000 m`).

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc kế luôn tồn tại sai số tĩnh (bias $b_a$). Khi tích phân một lần theo thời gian để suy ra vận tốc, sai số vận tốc tăng tuyến tính: $\Delta v(t) = b_a t$. Khi tiếp tục tích phân lần thứ hai từ vận tốc sang vị trí, sai số vị trí tích luỹ thành hàm bậc hai theo thời gian: $\Delta p(t) = \int_0^t b_a u\,du = \frac{1}{2} b_a t^2$ (thời gian mất GNSS tăng gấp đôi thì sai số vị trí tăng gấp bốn; trên đoạn 30 s này, bias tương đương $\approx 0.052\text{ m/s}^2$ đã kéo sai số lên `23.55 m`).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 15.35 px (RMS ban đầu ở S0; Δu từ `-11.76 px` ở cọc gần `5.72 m` đến `-16.59 px` ở cọc xa `29.76 m`) | Sai số lắp đặt hình học tĩnh (extrinsics) giữa LiDAR và camera, gồm cả lệch xoay và lệch tịnh tiến (`kind = "both"`) | Đo `Δu` theo khoảng cách `Z` trên đoạn đứng yên `S0` (loại bỏ hoàn toàn ảnh hưởng thời gian) và khớp tuyến tính `Δu = a + b/Z` (`results/fig_cp4_du_vs_Z.png`): hệ số tự do `a = -17.66 px` tách phần lệch xoay không đổi theo `Z`, hệ số góc `b = +33.56 px·m` tách phần lệch tịnh tiến tỉ lệ `1/Z` (cọc gần `5.72 m` lệch `-11.76 px` khác rõ cọc xa `34.68 m` lệch `-16.57 px`) | θ = -1.267°, d = +5.23 cm (`0.0523 m`; ước lượng sơ bộ `classify_offset`: θ = -1.265°, d = +4.19 cm); RMS tái chiếu trước/sau khi sửa: 15.35 / 0.07 px | Giữ nguyên `ᴮT_C` theo quy ước và hiệu chỉnh lại `ᴮT_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0))`, lưu vào `results/calib_corrected.json` | Tệp tham số hiệu chuẩn extrinsics (`calib.json` → `results/calib_corrected.json`), không sửa thuật toán chiếu hay timestamp |
| Khi chạy: lệch 0.146 m ở S1 (`1.50 m/s`) và 0.075 m ở S2 (`0.75 m/s`) trong `{W}`; RMS ảnh ở `τ = 0` đạt `9.64 px` (S1), `1.22 px` (S2), `160.27 px` (S3) | Độ lệch thời gian `τ` giữa `scan_stamp` do driver LiDAR gắn lúc nhận dữ liệu và thời điểm đo thật, kết hợp chưa nội suy pose giữa lúc LiDAR quét và lúc camera chụp | (1) Đưa tâm cọc sang `{W}` tại `τ = 0` và so độ dịch theo vận tốc: ở S1 (`1.50 m/s`) cọc dịch `0.146 m`, ở S2 (`0.75 m/s`) cọc dịch `0.075 m`, tỉ số `ratio = 1.94 ≈ 2.0` (tỉ lệ thuận vận tốc `Δx ≈ v·τ`); (2) Quét đường cost theo `τ` (`results/fig_cp5_cost.png`): đoạn đứng yên `S0` phẳng (`0.84–0.96 px`), còn đoạn quay `S3` có đáy nhọn rơi từ `160.27 px` (tại `τ = 0`) xuống `1.46 px` (quanh `98 ms`) | τ = 97.25 ms; độ dịch ở S1/S2 khi `τ = 0` là `0.146 m / 0.075 m` (`ratio = 1.94`; `tau_S1 = 97.34 ms`, `tau_S2 = 100.43 ms`); sau bù `τ = 97.25 ms` độ dịch còn `0.0002 m / 0.0023 m` và RMS ảnh S1/S2/S3 giảm còn `1.01 / 0.97 / 1.03 px` | Bù độ trễ `t_point = scan_stamp − τ + t_rel`, ghép ảnh bằng `t_meas`, nội suy pose theo chuỗi `{L} → {B}(t_point) → {W} → {B}(t_cam) → {C}`, và deskew vòng quét | Driver gắn timestamp LiDAR (gắn theo thời điểm quét thật hoặc trừ offset cố định `τ`) và pipeline đồng bộ (dùng `t_meas` của camera + bước nội suy pose/deskew) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu điểm LiDAR lên ảnh chỉ phụ thuộc vào phép biến đổi tương đối giữa hai cảm biến là `ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L`. Nếu nhân bên trái cả `ᴮT_L` và `ᴮT_C` với cùng một ma trận cứng `E` bất kỳ (tức cả cụm camera + LiDAR cùng xoay/dịch trên thân robot `{B}`), thì `(E · ᴮT_C)⁻¹ · (E · ᴮT_L) = (ᴮT_C)⁻¹ · E⁻¹ · E · ᴮT_L = ᶜT_L` không đổi. Do không có quan sát trực tiếp hệ `{B}` từ camera/LiDAR khi đứng yên, mọi sai số chung đều triệt tiêu trong `ᶜT_L` nên lab phải giữ cố định `ᴮT_C` và dồn hiệu chỉnh về `ᴮT_L`.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Theo `results/cp5_time.json` (lưới `-50..250 ms`, `s0_curve_n_pairs = 822`) và `results/fig_cp5_cost.png`:
   - `curves.S0` gần như phẳng (`0.840–0.960 px`, tại `τ = 0` là `0.879 px`): robot đứng yên (`v = 0`, `ω = 0`), pose `{W}_T_{B}` không đổi theo thời gian nên thay đổi `τ` không làm điểm cọc dịch chuyển, không đo được `τ`.
   - `curves.S2` có đáy thoải (`0.944–1.537 px`, min `0.944 px` tại `92.0 ms`, tại `τ = 0` là `1.220 px`): robot chạy thẳng chậm (`0.75 m/s`), hướng đi gần trùng với trục quang camera nên dịch chuyển nhỏ theo thời gian chủ yếu làm thay đổi độ sâu `Z`, ít tạo dịch chuyển ngang `Δu` trên ảnh, vì vậy độ nhạy theo `τ` thấp.
   - `curves.S1` rõ hơn `S2` (`1.020–18.974 px`, min `1.020 px` tại `98.0 ms`, tại `τ = 0` là `9.638 px`) vì tốc độ gấp đôi (`1.50 m/s`), tạo sai lệch chiếu rõ hơn khi lệch `τ`.
   - `curves.S3` có đáy chữ V rất nhọn (`1.464–263.539 px`, min `1.464 px` tại `98.0 ms`, tại `τ = 0` là `160.268 px`): robot quay tại chỗ `90°/s` (`0.09°/ms`), chỉ lệch `10 ms` đã làm góc quay sai `0.9°` (~`12.6 px` trên ảnh với `f = 800`), khiến mọi cọc dịch ngang đồng loạt trên trục `u`, xác định cực tiểu `curves.total` (`1.030 px` tại `98.0 ms`, lưới mịn `τ = 97.25 ms`) với độ chính xác cao nhất.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Log đứng yên chỉ giúp tìm được extrinsics tương đối `ᶜT_L` (`θ, d`), nhưng **không đo được** độ lệch thời gian `τ` và cũng **không kiểm chứng được** deskew vì robot không chuyển động. Muốn hiệu chuẩn lại đầy đủ sau va chạm, log thu thập cần có: (1) một đoạn **đứng yên** nhìn thấy nhiều cọc ở các khoảng cách gần/xa khác nhau để tách và sửa `θ, d` của extrinsics mà không bị nhiễu thời gian; (2) một đoạn **quay tại chỗ** (như `S3`) để đo `τ` với độ nhạy cao nhất và kiểm tra độ thẳng tường sau deskew; (3) một hoặc hai đoạn **chạy thẳng ở tốc độ khác nhau** (như `S1, S2`) để kiểm tra chéo `Δx ≈ v·τ` trong `{W}` và xác nhận sai số tái chiếu giảm về mức ~1 px.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 105.75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 8.50 ms (`8.499999999999993 ms`). Giải thích kết quả: Trong đoạn quay `S3` (`ω = 90°/s = 0.09°/ms`), sai số góc tĩnh chưa sửa `θ = -1.267°` (`a = -17.66 px`) tạo ra một độ lệch ngang không đổi giống như tác động của độ lệch thời gian. Bộ tối ưu `estimate_tau` đã tự động dịch `τ` thêm `+8.50 ms` (`105.75 - 97.25 = 8.50 ms`) để dùng góc quay của robot bù tạm cho sai số góc lắp đặt tĩnh (tuy nhiên vẫn để lại sai số ở đoạn chạy thẳng). Điều này chứng minh phải hiệu chuẩn extrinsics trên dữ liệu đứng yên trước khi ước lượng `τ`.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: `AssertionError: normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)` — ra `[0.45, -0.3]` thay vì `[0.1, 0.05]` (kéo theo `test_backproject_roundtrip`, `test_ray_slide21` fail) | Tráo hai chỉ số tâm ảnh trong `K`: dùng `K[1, 2]` (`cy`) cho `x` và `K[0, 2]` (`cx`) cho `y` | Sửa `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]` |
| B2 `frames.chain` | `test_chain_order_b2` fail: `AssertionError: chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)` — cột tịnh tiến ra `[1.0, 2.0]` thay vì `[-1.0, 0.0]` | Nhân ma trận ngược thứ tự (`out = np.asarray(T, float) @ out`), làm `chain(A, B) = B @ A` | Đổi thành `out = out @ np.asarray(T, float)` để giữ đúng thứ tự `A @ B @ C` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: `AssertionError: (1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)` — ra `[10., 1., -0.5]` | Hàng thứ 2 ghi `[1.0, 0.0, 0.0]` (`y_B = +x_C`), sai dấu quy ước `y_B = −x_C` và làm `det(R) = -1` (lật gương) | Đổi hàng thứ 2 thành `[-1.0, 0.0, 0.0]` để `y_B = -x_C` và `det(R) = +1` |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: `AssertionError: ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)` — ra `[1.03, 2.03]` thay vì `[1.0, 2.0]`; `test_estimate_tau` trên P1/P2 bị lệch đúng `~30 ms` (`0.06975` vs `0.1` và `0.05` vs `0.08`) | Trả về `cam["t_recv"]` (thời điểm driver nhận ảnh, trễ hơn thời điểm chụp `30 ms`) thay vì `cam["t_meas"]` | Sửa `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).
1. **Câu 1 (Đứng yên vẫn lệch): Đúng.** Đúng là do sai số hình học tĩnh (`extrinsics`) giữa LiDAR và camera: `θ = -1.267°` và `d = +5.23 cm`, làm RMS tái chiếu ở đoạn đứng yên `S0` lên tới `15.35 px`, sau khi sửa `ᴮT_L` giảm còn `0.07 px`.
2. **Câu 2 (Khi chạy lệch thêm theo hướng chạy): Đúng một phần (chỉ nêu méo trong vòng quét, thiếu nguyên nhân chính là độ trễ timestamp `τ`).** Trong 1 vòng quét 100 ms đúng là có méo do chuyển động (wall RMS ở `S3` là `0.141 m`, sau deskew còn `0.017 m`), nhưng độ lệch tâm cọc dọc hướng chạy giữa LiDAR và camera/thế giới chủ yếu đến từ độ lệch timestamp `τ = 97.25 ms` của driver LiDAR và chưa nội suy pose về `t_cam` (ở `S1` lệch `0.146 m`, ở `S2` lệch `0.075 m`; bù `τ` giảm còn `0.0002 m` và `0.0023 m`).
3. **Câu 3 (Loại lệch thay đổi theo khoảng cách `Z`): Sai.** Dự đoán cho rằng lệch xoay tăng tuyến tính theo khoảng cách (đó là sai số mét trong không gian 3D, không phải độ lệch pixel trên ảnh). Trên ảnh pixel (`results/cp4_extrinsics.json`, `results/fig_cp4_du_vs_Z.png`), **lệch xoay `θ`** cho `Δu ≈ f·tan(θ) = -17.66 px` gần như không đổi theo `Z`, còn **lệch tịnh tiến `d`** mới thay đổi theo `Z` và **giảm theo `1/Z`** (`Δu ≈ f·d/Z` với `b = +33.56 px·m`, nên cọc gần `5.72 m` có `du = -11.76 px` khác hẳn cọc xa `34.68 m` có `du = -16.57 px`).
4. **Câu 4 (Loại lệch thay đổi theo vận tốc): Đúng một phần.** Đúng là sai lệch do chuyển động tăng theo vận tốc, cụ thể độ lệch thời gian `τ = 97.25 ms` gây độ dịch không gian tỉ lệ thuận vận tốc `Δx ≈ v·τ`: ở `S1` (`1.50 m/s`) cọc dịch `0.146 m`, gần gấp đôi `S2` (`0.75 m/s`, dịch `0.075 m`, tỉ số `1.94`); ở `S3` (`90°/s`) RMS trên ảnh khi `τ = 0` tăng vọt lên `160.27 px`.
5. **Câu 5 (Đoạn đo `τ` rõ nhất): Đúng.** Đoạn `S3` (quay tại chỗ `90°/s`) đo `τ` rõ nhất vì tốc độ góc lớn làm điểm cọc dịch ngang theo trục `u` rất nhạy với `τ`: `curves.S3` tạo đáy chữ V nhọn từ `263.54 px` (min `1.46 px` tại `98.0 ms`), sắc nét hơn hẳn `S1` (min `1.02 px`, max `18.97 px`), `S2` (đáy thoải `0.94–1.54 px`) và `S0` (phẳng `0.84–0.96 px`).
6. **Câu 6 (Mất GNSS 30 s, nguồn nào đáng tin nhất): Sai.** Dù IMU có tần số cao nhất (`200 Hz`), việc tích phân hai lần gia tốc có bias làm sai số vị trí tăng theo $t^2$, dẫn tới sai số tới `23.55 m` sau `30 s` (`results/cp1_sensors.json`). Nguồn đáng tin nhất là **encoder** với sai số chỉ `0.49 m` (tích phân vận tốc/quãng đường theo tỉ lệ bánh xe chỉ tăng sai số tuyến tính), còn giữ nguyên mẫu GNSS cuối sai `45.00 m`.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0.141 / 0.017 m (`0.1406 / 0.0166 m` trên `32` vòng quét đoạn `S3`, `results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì:
- **Sửa được:** Méo hình học **trong phạm vi một vòng quét 100 ms** do robot di chuyển/quay trong lúc tia LiDAR quét từng góc (ví dụ khi robot quay `90°/s` ở `S3`, mặt tường phẳng bị uốn cong với RMS `0.141 m`, sau khi đưa từng tia về cùng mốc `{B}` tại đầu vòng quét `t0` thì tường thẳng lại còn `0.017 m`, `results/fig_cp5_deskew.png`).
- **Không sửa được:** Sai số lắp đặt tĩnh `extrinsics` (`θ, d`), độ lệch đồng hồ `τ` giữa LiDAR và camera (nếu `t0` vẫn dùng `scan_stamp` chưa trừ `τ` thì cả đám mây đã deskew vẫn bị xoay/dịch lệch so với camera), sai số của chính odometry (trượt bánh xe), và méo do **vật thể bên ngoài tự di chuyển** (người đi bộ đang bước đi trong lúc LiDAR quét).

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
1. **Vật chuẩn đứng yên vs người đi bộ di chuyển:** Lab thay người đi bộ bằng các cọc phản quang đứng yên trong `{W}`. Trên robot thật, người đi bộ tự chuyển động nên ngay cả khi đã hiệu chuẩn đúng `extrinsics`, `τ` và deskew theo chuyển động tự thân của robot (`ego-motion`), điểm LiDAR vẫn có thể lệch khỏi bounding box nếu camera và LiDAR không chụp cùng thời điểm (hoặc người chạy cắt ngang trong 100 ms quét).
2. **Dữ liệu đã phân đoạn sẵn và hình học lý tưởng:** Điểm LiDAR đã có nhãn sẵn (`label`) phân biệt tường và từng cọc, tâm cọc được fit hình trụ không bị che khuất hay nhiễu đa tia (multipath), và detector camera đã cho sẵn toạ độ `(u, v)`. Ngoài thực tế, sai số detector 2D, nhiễu cụm điểm 3D và gắn nhầm ID sẽ làm đường cost `τ` và `classify_offset` nhiễu hơn.
3. **Odometry gần như lý tưởng trong mặt phẳng 2D:** Odom trong lab chạy `100 Hz` với nhiễu rất nhỏ (`~2 mm`, `0.03°`) và không trượt bánh trên sàn phẳng. Trên robot thật (đặc biệt khi quay tại chỗ `90°/s` như `S3`), bánh xe có thể trượt làm pose odom sai lệch, khiến hiệu quả của deskew và ước lượng `τ` giảm sút; ngoài ra mặt đường gồ ghề tạo thêm chuyển động 6-DoF (`roll, pitch, z`) chứ không chỉ `(x, y, yaw)`.
4. **Camera lý tưởng và độ trễ hằng số:** Camera mô phỏng không có méo ống kính (`dist = 0`), chụp kiểu global shutter (`t_meas` là một mốc duy nhất), và độ trễ `τ` của LiDAR cố định. Trên robot thật cần hiệu chỉnh thêm méo ống kính, tính đến rolling shutter (các hàng ảnh chụp ở thời điểm hơi khác nhau), và jitter mạng/USB khiến `τ` có thể dao động theo thời gian.
