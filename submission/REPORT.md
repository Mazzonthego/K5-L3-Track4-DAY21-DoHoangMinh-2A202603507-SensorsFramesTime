# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số lắp đặt (extrinsics) giữa LiDAR và camera: góc lệch xoay θ quanh trục đứng và độ dời ngang d của ᴮT_L so với giá trị khai báo trong `calib.json`. Vì robot đứng yên nên độ trễ thời gian không đóng góp gì; phần lệch còn lại đo được ở đoạn S0 hoàn toàn là sai số hình học của chuỗi {L}→{B}→{C}. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do độ trễ thời gian τ của LiDAR: `scan_stamp` do driver gắn lúc nhận dữ liệu nên trễ hơn thời điểm quét thật. Khi chiếu điểm, ta dùng pose ở sai thời điểm, trong khoảng τ đó robot đã đi được một đoạn v·τ theo hướng chạy nên cả cụm điểm bị đẩy theo hướng đó. Đứng yên (v=0) thì đoạn này bằng 0, chạy càng nhanh lệch càng nhiều. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d. Với vật ở độ sâu Z, độ dời ngang d gây lệch pixel Δu ≈ f·d/Z, tức giảm theo 1/Z: cọc càng xa càng ít lệch, cọc càng gần lệch càng rõ. Ngược lại lệch xoay θ cho Δu ≈ f·tanθ gần như không đổi theo khoảng cách. Đây là cơ sở để tách hai loại: fit Δu theo a + b/Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do thời gian τ. Độ dịch tỉ lệ thuận với vận tốc: Δx ≈ v·τ, nên giảm nửa vận tốc thì độ dịch còn khoảng một nửa (S2 chạy 0,75 m/s kỳ vọng lệch ~nửa S1 chạy 1,5 m/s). Vận tốc bằng 0 thì hết lệch, nên đoạn S0 không đo được τ. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ 90°/s) đo rõ nhất. Khi quay, chỉ một sai số nhỏ của τ cũng làm điểm ở xa tâm quay dịch một cung dài, nên cost theo τ có đáy nhọn và xác định τ chính xác. S0 hoàn toàn không đo được (cost phẳng), S1 đo được nhưng kém hơn S3, S2 yếu nhất trong hai đoạn chạy thẳng vì vận tốc chỉ bằng nửa S1. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất. Giữ mẫu GNSS cuối là sai nghiêm trọng nhất vì robot vẫn chạy 1,5 m/s trong 30 s (~45 m) mà vị trí ước lượng đứng yên. IMU tích phân hai lần gia tốc có bias nên sai số tăng theo t², sau 30 s đã rất lớn. Encoder chỉ sai theo tỉ lệ quãng đường (sai số scale nhỏ), nên sai số tăng tuyến tính và nhỏ nhất. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,01 | 2 khoảng: bắt đầu t ≈ 4,374 s (dài 67,1 ms) và t ≈ 14,207 s (dài 66,7 ms) — tức 2 khung ảnh bị mất | — |
| LiDAR | 10,00 | không có | 99,6 |
| odom | 100,00 | không có | 9,8 |
| GNSS | 10,00 | 1 khoảng: bắt đầu t ≈ 11,95 s, dài 3,10 s (robot đi dưới mái che) | 2018,8 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 27,28, encoder 0,59, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: IMU đo gia tốc có bias b; vị trí là tích phân hai lần nên sai số dồn thành Δp = ½·b·t² — thời gian gấp đôi thì sai số gấp bốn. Số chứng minh trên log: sau 30 s mất GNSS, IMU sai 27,28 m; suy ra bias gia tốc b ≈ 2·27,28/30² ≈ 0,061 m/s², đúng cấp bias được cài vào IMU. So với encoder (sai số scale nên tăng tuyến tính theo quãng đường) chỉ sai 0,59 m — chênh 2 chữ số sau dấu phẩy nhưng gấp ~46 lần. Cùng bản chất ở gyroscope: bias 0,00504 rad/s tích phân một lần cho trôi yaw tuyến tính, ngoại suy 60 s là 17,3° (`results/fig_cp1_drift.png`).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 13,80 px | Sai số lắp đặt của LiDAR so với giá trị khai báo trong calib: góc lệch xoay θ quanh trục đứng và độ dời ngang d theo +y của {B} (ᴮT_L khai báo là I và t = (0; 0; 0,9)) | Fit du = a + b/Z theo các cọc ở S0: du gần không đổi theo khoảng cách → lệch xoay (a = f·tanθ); du tỉ lệ 1/Z → lệch tịnh tiến (b = f·d). Dẫn `fig_cp4_du_vs_Z.png` | θ = 0,67°, d = 5,9 cm; RMS tái chiếu trước/sau khi sửa: 13,797 / 0,075 px | ᴮT_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0)) — quét lưới (θ, d) cực tiểu RMS pixel trên S0 | Sửa ᴮT_L trong calib (kết quả lưu `results/calib_corrected.json`); giữ nguyên ᴮT_C theo quy ước lab |
| Khi chạy: lệch 0,093 m (S1, tại τ = 0) | Độ trễ thời gian τ của LiDAR: `scan_stamp` do driver gắn lúc nhận dữ liệu nên trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng τ; trong khoảng đó robot đi được v·τ, nên tâm cọc bị "đẩy" theo hướng chạy khi dùng pose sai thời điểm | Độ dịch tỉ lệ thuận với vận tốc: dx_S1/dx_S2 = 1,957 ≈ v_S1/v_S2 = 1,4993/0,7495 = 2,00; S0 đứng yên có độ dịch ≈ 0. Dẫn `fig_cp5_cost.png` | τ = 61,5 ms; độ dịch ở S1/S2 = 0,093 / 0,048 m (tại τ = 0); sau khi bù τ ≈ 61,5 ms còn 0,0002 / 0,0013 m ≈ 0 | Ước lượng τ bằng quét cost (rms²·n) trên S1–S3, rồi nội suy pose tại t_point = scan_stamp − τ + t_rel khi ghép LiDAR–camera; deskew từng vòng quét để bù méo trong vòng | Bước ghép timestamp trong pipeline: driver gắn timestamp của LiDAR (hoặc bước nội suy pose khi chiếu); calib giữ nguyên |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? — Vì camera chỉ quan sát được hiệu ứng **hợp** của hai phép biến đổi lên ảnh: cùng một điểm LiDAR chiếu vào cùng một pixel dù sai số đặt ở ᴮT_L hay ở ᴮT_C, nên dữ liệu cặp điểm ảnh–LiDAR chỉ ràng buộc tích (ᴮT_C)⁻¹·ᴮT_L = ᶜT_L. Hai nghiệm khác nhau (ᴮT_L sai, ᴮT_C đúng) và (ᴮT_L đúng, ᴮT_C sai cùng loại) cho cùng dự đoán pixel, không phân biệt được. Vì vậy lab quy ước coi ᴮT_C đúng và chỉ sửa ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? — Ở S0 robot đứng yên: pose lúc t_point và lúc t_cam như nhau nên đổi τ không đổi vị trí chiếu, đường cost phẳng (RMS ≈ 0,84–0,94 px ở mọi τ, cực tiểu 0,841 px tại 16 ms là vô nghĩa). Ở S2 chạy 0,75 m/s: sai τ một lượng Δ làm điểm dịch v·Δ nhỏ nên đáy thoải (cực tiểu 0,941 px tại 54 ms). Ở S3 quay 90°/s: điểm cách tâm quay r bị dịch cung r·ω·Δ — lớn và tăng theo τ, nên đáy nhọn (RMS tại τ = 0 là 100,8 px, giảm còn 1,58 px tại 62 ms). Dẫn `curves.S0`–`curves.S3` trong `results/cp5_time.json` và `fig_cp5_cost.png`; `s0_curve_n_pairs` = số cặp S0 dùng cho đường đối chiếu.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? — Chỉ có log đứng yên: tìm được hiệu chỉnh extrinsics (θ, d của ᶜT_L, như CP4 đã làm với RMS 13,8 → 0,075 px), nhưng **không** tìm được τ vì cost theo τ phẳng (câu 2). Muốn hiệu chuẩn sau va chạm, log cần: đoạn đứng yên (tách (θ, d)), ít nhất hai đoạn chạy thẳng với vận tốc khác nhau (độ dịch v·τ cho hai ước lượng τ độc lập, như tau_S1/tau_S2) và một đoạn quay nhanh (S3) để khoá τ chính xác nhất.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 48,0 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −13,5 ms. Giải thích kết quả: với calib ban đầu chưa sửa (θ, d còn sai), RMS pixel cực tiểu rơi ở τ = 48 ms — lệch sớm hơn 13,5 ms so với τ = 61,5 ms khi dùng `results/calib_corrected.json`. Nghĩa là sai số hình học của extrinsics "nuốt" một phần độ trễ thời gian: phần lệch pixel do θ, d bị giải thích nhầm thành lệch do thời gian. Vì vậy phải sửa extrinsics (CP4) trước rồi mới ước lượng τ (CP5), đúng thứ tự pipeline của lab.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)"; normalize([[720; 400]]) ra (0,45; −0,3) thay vì (0,1; 0,05) | Lấy nhầm cx = K[1,2] và cy = K[0,2] — đảo chéo hàng/cột của K | Lấy đúng theo hàng: cx = K[0,2], fx = K[0,0] cho trục u; cy = K[1,2], fy = K[1,1] cho trục v |
| B2 `frames.chain` | `test_chain_order_b2` fail: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)" | Nhân ngược thứ tự: `out = T @ out` tích lũy từ trái, nên chain(A, B) ra B @ A thay vì A @ B | Đổi thành `out = out @ T` — phép truyền sau nhân vào bên phải, đúng "bên phải áp dụng trước" |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)" | Hàng 2 của ma trận là (+1, 0, 0) nghĩa là y_B = +x_C, thiếu dấu trừ của quy tắc y_B = −x_C | Sửa hàng 2 thành (−1, 0, 0); mỗi hàng là một trục của {B} viết trong {C}: x_B = z_C, y_B = −x_C, z_B = −y_C |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)"; camera_time trả [1,03; 2,03] thay vì [1,0; 2,0] | Trả `cam["t_recv"]` — thời điểm driver nhận ảnh, trễ hơn thời điểm đo (giữa phơi sáng) đúng 30 ms; ghép cặp theo t_recv làm τ ước lượng bị lệch thêm 30 ms | Trả `cam["t_meas"]` — thời điểm đo giữa phơi sáng |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo). _(điền)_

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,140 / 0,017 m (`results/cp5_deskew.json`, trung vị trên 32 vòng quét ở S3, robot quay 90°/s).

Deskew sửa được gì, không sửa được gì: Deskew sửa được méo **trong phạm vi một vòng quét** — trong 100 ms quét, robot quay một góc đáng kể nên các điểm được đo ở các thời điểm khác nhau thuộc các pose khác nhau; đưa từng điểm về {B} tại thời điểm đầu vòng quét (t0 = scan_stamp − τ) làm tường thẳng lại (RMS giảm ~8 lần, đạt ngưỡng ≤ 3 cm). Deskew **không** sửa được: sai lệch tồn tại giữa các vòng quét — sai extrinsics (θ, d), sai τ toàn cục, hoặc sai pose của odom; nếu τ hoặc ᴮT_L sai thì deskew chỉ "thẳng hoá" theo tham số sai đó. Cũng không thay thế được việc bù độ trễ khi ghép với ảnh.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? _(điền)_
