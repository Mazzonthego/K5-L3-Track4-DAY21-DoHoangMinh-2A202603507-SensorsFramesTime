# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

Họ và tên: Đỗ Hoàng Minh
MSSV: 2A202603507


## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số lắp đặt (extrinsics) giữa LiDAR và camera: góc lệch xoay θ quanh trục đứng và độ dời ngang d của ᴮT_L so với giá trị khai báo trong `calib.json`. Vì robot đứng yên nên độ trễ thời gian không đóng góp gì; phần lệch còn lại đo được ở đoạn S0 hoàn toàn là sai số hình học của chuỗi {L}→{B}→{C}. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do độ trễ thời gian τ của LiDAR: `scan_stamp` do driver gắn lúc nhận dữ liệu nên trễ hơn thời điểm quét thật. Khi chiếu điểm, ta dùng pose ở sai thời điểm, trong khoảng τ đó robot đã đi được một đoạn v·τ theo hướng chạy nên cả cụm điểm bị đẩy theo hướng đó. Đứng yên (v=0) thì đoạn này bằng 0, chạy càng nhanh lệch càng nhiều. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d. Với vật ở độ sâu Z, độ dời ngang d gây lệch pixel Δu ≈ f·d/Z, tức giảm theo 1/Z: cọc càng xa càng ít lệch, cọc càng gần lệch càng rõ. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do thời gian τ. Độ dịch tỉ lệ thuận với vận tốc: Δx ≈ v·τ, nên giảm vận tốc thì độ dịch giảm theo. Khi vận tốc bằng 0 thì độ lệch bằng 0. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ 90°/s) đo rõ nhất. S0 (đứng yên): đường phẳng hoàn toàn. Robot không nhúc nhích → pose lúc quét và pose lúc chụp giống nhau → thay τ không đổi gì. S2 (chạy chậm 0,75 m/s): sai τ 20 ms chỉ làm cọc dịch 1,5 cm → vài pixel. S1 (chạy nhanh 1,5 m/s): dịch gấp đôi S2. S3 (quay 90°/s): khi quay, điểm cách tâm quay r mét bị dịch cung r·ω·Δτ — càng sai τ thì dịch càng lớn nên đáy cost nhọn, đo τ chính xác nhất. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất. Thứ tự: encoder < IMU < giữ GNSS cuối. Giữ mẫu GNSS cuối là sai nghiêm trọng nhất vì robot vẫn chạy 1,5 m/s trong 30 s (~45 m) mà vị trí ước lượng đứng yên. IMU tích phân hai lần gia tốc có bias nên sai số tăng theo t², sau 30 s đã rất lớn. Encoder chỉ sai theo tỉ lệ quãng đường (sai số scale nhỏ), nên sai số tăng tuyến tính và nhỏ nhất. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,01 | 2 khoảng: bắt đầu t ≈ 4,374 s (dài 67,1 ms) và t ≈ 14,207 s (dài 66,7 ms) — tức 2 khung ảnh bị mất | — |
| LiDAR | 10,00 | không có | 99,6 |
| odom | 100,00 | không có | 9,8 |
| GNSS | 10,00 | 1 khoảng: bắt đầu t ≈ 11,95 s, dài 3,10 s (robot đi dưới mái che) | 2018,8 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 27,28, encoder 0,59, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²:

- IMU đo gia tốc có bias b — luôn cộng thêm một lượng cố định.
- Tích phân lần 1: vận tốc sai tăng tuyến tính theo t. Tích phân lần 2: vị trí sai tăng theo t² → Δp = ½·b·t². Thời gian gấp đôi thì sai số gấp 4.
- Số trên log: IMU sai 27,28 m sau 30 s → b ≈ 2·27,28/30² ≈ 0,061 m/s², đúng cấp bias cài vào IMU. Encoder chỉ sai theo scale nên tăng tuyến tính: 0,59 m sau 30 s, nhỏ hơn ~46 lần.
- Gyro cũng vậy: bias 0,00504 rad/s tích phân 1 lần cho trôi yaw 17,3° sau 60 s (`results/fig_cp1_drift.png`).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 13,80 px | LiDAR lắp lệch so với tờ khai calib: xoay θ quanh trục đứng và dịch ngang d theo +y của {B} | Fit du = a + b/Z trên cọc S0: du không đổi theo khoảng cách → lệch xoay (a = f·tanθ); du tỉ lệ 1/Z → lệch tịnh tiến (b = f·d). Dẫn `fig_cp4_du_vs_Z.png` | θ = 0,67°, d = 5,9 cm; RMS tái chiếu trước/sau khi sửa: 13,797 / 0,075 px | ᴮT_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0)); quét lưới (θ, d) cho RMS nhỏ nhất | Sửa ᴮT_L trong calib → `results/calib_corrected.json`; giữ nguyên ᴮT_C theo quy ước lab |
| Khi chạy: lệch 0,093 m (S1, tại τ = 0) | `scan_stamp` do driver gắn lúc nhận dữ liệu, trễ hơn lúc quét thật một khoảng τ → trong khoảng đó robot đi thêm v·τ, cọc bị "đẩy" theo hướng chạy | Độ dịch tỉ lệ vận tốc: dx_S1/dx_S2 = 1,957 ≈ v_S1/v_S2 = 2,00; S0 đứng yên dịch ≈ 0. Dẫn `fig_cp5_cost.png` | τ = 61,5 ms; độ dịch S1/S2 = 0,093 / 0,048 m (tại τ = 0); bù τ xong còn 0,0002 / 0,0013 m ≈ 0 | Quét cost tìm τ, rồi nội suy pose tại t_point = scan_stamp − τ + t_rel khi ghép LiDAR–camera; deskew từng vòng quét | Bước gắn timestamp của LiDAR (hoặc bước nội suy pose khi chiếu); calib giữ nguyên |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

| # | Câu hỏi | Trả lời | Dẫn chứng |
|---|---|---|---|
| 1 | Vì sao chỉ xác định được ᶜT_L, không tách được lỗi ᴮT_L với lỗi ᴮT_C? | Camera chỉ thấy kết quả cuối cùng trên ảnh: đặt sai số ở ᴮT_L hay ở ᴮT_C, điểm LiDAR đều chiếu vào cùng một pixel. Dữ liệu chỉ ràng buộc được tích (ᴮT_C)⁻¹·ᴮT_L = ᶜT_L, nên hai trường hợp sai ở ᴮT_L hoặc sai ở ᴮT_C không phân biệt được. Lab quy ước: coi ᴮT_C đúng, chỉ sửa ᴮT_L. | `results/calib_corrected.json` |
| 2 | Vì sao cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? | S0 đứng yên: pose lúc quét = pose lúc chụp, đổi τ không đổi gì → đường phẳng (RMS ≈ 0,84–0,94 px ở mọi τ; cực tiểu 0,841 px tại 16 ms là vô nghĩa). S2 chạy 0,75 m/s: sai τ một lượng Δ chỉ làm điểm dịch v·Δ nhỏ → đáy thoải. S3 quay 90°/s: điểm cách tâm quay r bị dịch cung r·ω·Δ, lớn và tăng nhanh theo τ → đáy nhọn. | `curves.S0`–`curves.S3` trong `results/cp5_time.json` và `fig_cp5_cost.png`: S2 cực tiểu 0,941 px tại 54 ms; S3 100,8 px tại τ = 0, xuống 1,58 px tại 62 ms; `s0_curve_n_pairs` = số cặp S0 dùng cho đường đối chiếu |
| 3 | Nếu chỉ có log đứng yên: tìm được gì, không tìm được gì? Muốn hiệu chuẩn sau va chạm cần log gì? | Tìm được hiệu chỉnh extrinsics (θ, d) như CP4; không tìm được τ vì cost theo τ phẳng (câu 2). Log cần: đoạn đứng yên (tách θ, d) + ít nhất 2 đoạn chạy thẳng khác vận tốc (độ dịch v·τ cho 2 ước lượng τ độc lập) + 1 đoạn quay nhanh (khoá τ chính xác nhất). | CP4: RMS 13,8 → 0,075 px; `tau_S1_ms`, `tau_S2_ms` trong `results/cp5_time.json` |
| 4 | τ theo calib ban đầu là bao nhiêu, chênh bao nhiêu so với calib đã sửa? Giải thích. | τ_initial = 48,0 ms; chênh lệch = −13,5 ms (so với 61,5 ms của calib đã sửa). Calib sai (θ, d chưa sửa) làm phần lệch pixel do hình học bị tính nhầm thành lệch do thời gian → τ lệch sớm 13,5 ms. Vì vậy phải sửa extrinsics (CP4) trước rồi mới đo τ (CP5). | `tau_initial_calib_ms`, `tau_delta_initial_minus_corrected_ms` trong `results/cp5_time.json` |

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)"; normalize([[720; 400]]) ra (0,45; −0,3) thay vì (0,1; 0,05) | Lấy nhầm cx = K[1,2] và cy = K[0,2] — đảo chéo hàng/cột của K | Lấy đúng theo hàng: cx = K[0,2], fx = K[0,0] cho trục u; cy = K[1,2], fy = K[1,1] cho trục v |
| B2 `frames.chain` | `test_chain_order_b2` fail: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)" | Nhân ngược thứ tự: `out = T @ out` nên chain(A, B) ra B @ A thay vì A @ B | Đổi thành `out = out @ T` — phép sau nhân vào bên phải, đúng "bên phải áp dụng trước" |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)" | Hàng 2 của ma trận là (+1, 0, 0) nghĩa là y_B = +x_C, thiếu dấu trừ của quy tắc y_B = −x_C | Sửa hàng 2 thành (−1, 0, 0); mỗi hàng là một trục của {B} viết trong {C}: x_B = z_C, y_B = −x_C, z_B = −y_C |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)"; camera_time trả [1,03; 2,03] thay vì [1,0; 2,0] | Trả `cam["t_recv"]` — lúc driver nhận ảnh, trễ hơn lúc đo (giữa phơi sáng) đúng 30 ms → τ ước lượng bị lệch thêm 30 ms | Trả `cam["t_meas"]` — thời điểm đo giữa phơi sáng |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).

1. **Đúng.** Đứng yên vẫn lệch do lắp đặt: θ = 0,67°, d = 5,9 cm; RMS 13,80 px, sau sửa còn 0,075 px (`results/cp4_extrinsics.json`).
2. **Đúng.** Lệch thêm khi chạy do τ: tại τ = 0 cọc dịch dx_S1 = 0,093 m ở 1,5 m/s; bù τ = 61,5 ms xong còn 0,0002 m ≈ 0 (`results/cp5_time.json`, `world_shift_tau0` / `world_shift_tau_est`).
3. **Đúng.** Lệch tịnh tiến giảm theo 1/Z: fit du = a + b/Z cho b_px_m = 52,17 → d ≈ 6,5 cm (refine còn 5,9 cm); số hạng hằng a = 9,34 px là lệch xoay. Xem `fig_cp4_du_vs_Z.png`: cọc xa lệch ít hơn cọc gần.
4. **Đúng.** Lệch thời gian tỉ lệ vận tốc: dx_S1/dx_S2 = 1,957 ≈ v_S1/v_S2 = 2,00; S0 dịch ≈ 0 (`world_shift_tau0`).
5. **Đúng.** S3 đo τ rõ nhất: cost S3 đáy nhọn, RMS 100,8 px (τ = 0) → 1,58 px tại 62 ms; S0 phẳng (không đo được); S2 đáy thoải nhất (cực tiểu 0,941 px tại 54 ms). Dẫn `curves.S0`–`curves.S3`, `fig_cp5_cost.png`.
6. **Đúng.** Mất GNSS 30 s: encoder 0,59 m < IMU 27,28 m < giữ GNSS cuối 45,00 m (`results/cp1_sensors.json`, `outage`); IMU trôi t² do bias gia tốc b ≈ 0,061 m/s².

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: **0,140 / 0,017 m** (`results/cp5_deskew.json`; trung vị trên 32 vòng quét ở S3, robot quay 90°/s).

- **Deskew sửa được:** méo trong phạm vi một vòng quét. Vòng quét kéo dài 100 ms; trong lúc đó robot (S3) quay được ~9°, nên mỗi điểm thuộc một pose khác nhau. Đưa từng điểm về {B} tại thời điểm đầu vòng (t0 = scan_stamp − τ) làm tường thẳng lại — RMS giảm ~8 lần, đạt ngưỡng ≤ 3 cm.
- **Deskew không sửa được:** sai lệch giữa các vòng quét — extrinsics (θ, d) sai, τ toàn cục sai, odom sai. Nếu τ hay ᴮT_L sai, deskew chỉ làm tường "thẳng" theo tham số sai đó. Cũng không thay thế được việc bù độ trễ khi ghép với ảnh.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?

| Khác biệt so với robot thật | Ảnh hưởng tới kết luận |
|---|---|
| Odom được coi là pose chuẩn (nhiễu 2 mm, 0,03°). Robot thật: odom trôi (trượt bánh) | τ, độ dịch dx, deskew đều dựa trên pose → kém chính xác; τ có thể bị đánh đổi với lỗi odom |
| Cọc phản quang đứng yên thay người đi bộ | Mọi lệch chỉ từ cảm biến. Trên thật, vật chuyển động tạo lệch giống hệt lệch τ → dễ nhầm nguyên nhân; kết luận "dịch tỉ lệ vận tốc" chỉ đúng với vật đứng yên |
| Điểm LiDAR đã gắn nhãn sẵn (cọc/tường), tâm cọc fit từ trụ bán kính đã biết | Trên thật phải chạy segmentation + phát hiện vật → thêm lỗi tâm cọc; RMS sau sửa khó đạt 0,075 px |
| Mặt đường phẳng tuyệt đối, robot không roll/pitch | `depth_from_ground` và suy độ sâu từ mặt đất (CP2) chỉ đúng với giả định này; mặt nhấp nhô làm Z sai |
| Nhiễu mô phỏng "sạch" (Gaussian), không multi-path GNSS, không rung khi quét | τ = 61,5 ms chính xác tới 0,18 ms là mức trần; trên thật đáy cost rộng hơn, τ chỉ chính xác cỡ chục ms |
| Đồng bộ phần cứng hoàn hảo ngoài τ cài sẵn | Trên thật có jitter timestamp từng mẫu → `stream_stats` sẽ hiện jitter p95 lớn hơn và gap detection nhạy hơn |

Kết luận: các kết luận về **cơ chế** (tách θ/d theo 1/Z, độ dịch tỉ lệ v, S3 đo τ nhọn nhất, IMU trôi t²) vẫn đúng trên robot thật; còn **độ chính xác số liệu** (RMS < 1 px, τ sai số sub-ms) là mức tốt nhất của mô phỏng, không kỳ vọng được trên thật.
