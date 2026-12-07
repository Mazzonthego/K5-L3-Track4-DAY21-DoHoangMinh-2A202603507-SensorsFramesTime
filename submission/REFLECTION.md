# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Trợ lý AI (agent code, mô hình DeepSeek/GLM qua DeepSeek Harness) | Gợi ý khung code cho 21 TODO và cách tìm 4 lỗi cài sẵn B1–B4; giải thích khái niệm (quy ước `T_a_b`, chuỗi {L}→{B}→{W}→{B}→{C} của slide 49, deskew); hướng dẫn chạy `run.py check/all` và lấy số từ `results/*.json` vào báo cáo | (1) Đường `curves["total"]` của `estimate_tau`: AI để tổng thô Σ rms²·n (đơn vị px²·mẫu), trong khi docstring yêu cầu rms tính bằng px → đọc lại docstring trong `starter/timing.py`, sửa thành RMS hợp nhất sqrt(Σ rms²·n / Σ n). (2) AI đoán tuổi p95 của mẫu GNSS khi có ảnh cỡ vài chục ms, nhưng `results/cp1_sensors.json` cho 2018,8 ms → kiểm lại: p95 tính tại các thời điểm camera (`t_meas`) rơi vào/gần khoảng mất GNSS 12–15 s, lúc đó mẫu GNSS mới nhất đã cũ ~2 s. |

Kết quả tôi tự kiểm chứng:

| Thông số | Kỳ vọng từ hình học/cơ chế | Số đo được trên log | Kết luận |
|---|---|---|---|
| θ, d (lệch lắp đặt) | a_px ≈ f·tanθ; b_px_m ≈ f·d | check `classify_offset` trên 5 cọc S0: a = 9,34 px ↔ 800·tan(0,67°); b = 52,17 ≈ 800·0,059 (chưa trừ khoảng cách 0,3 m giữa hai cảm biến) → d = 5,9 cm sau refine | Khớp |
| τ (kiểm 1: qua độ dịch) | dx_S1 ≈ v_S1·τ = 1,4993 × 0,0615 = 0,092 m | dx_S1 = 0,093 m | Khớp |
| τ (kiểm 2: hai đoạn độc lập) | tau_S1_ms ≈ tau_S2_ms nếu τ đúng | 61,96 vs 63,33 ms (chênh 1,4 ms) | Khớp |
| Test máy | — | 34/34 test CP1–CP5 pass; `python run.py check CP0`–`CP5` ĐẠT | Đạt |

Giải thích: θ và d được kiểm bằng chính công thức hình học của lab (Δu ≈ f·tanθ + f·d/Z) áp ngược lại vào số fit; τ được kiểm bằng hai đường độc lập (độ dịch ở S1 so với công thức v·τ, và hai ước lượng tau_S1/tau_S2 từ hai đoạn chạy khác vận tốc) — cả hai đều chỉ về cùng một giá trị, nên tin được kết quả.

## Việc tốn nhiều thời gian nhất

Hiểu và làm đúng chuỗi biến đổi theo thời gian của CP5: mỗi điểm LiDAR đo lúc `t_point = scan_stamp − τ + t_rel`, phải nội suy pose tại đúng thời điểm đó rồi đưa về {B} lúc camera chụp; cùng chạy lại `python run.py all` nhiều lần để sinh `results/` và đối chiếu từng số với báo cáo.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Timestamp: đo lại τ như CP5 (quay robot tại chỗ với vận tốc góc đã biết, so cụm điểm giữa các vòng quét), vì mọi bước ghép ảnh–LiDAR, deskew và nội suy pose đều phụ thuộc pose tại đúng thời điểm đo.
