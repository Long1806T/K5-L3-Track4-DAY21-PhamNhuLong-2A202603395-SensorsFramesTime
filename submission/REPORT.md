# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do lắp LiDAR bị lệch (sai extrinsics). Robot đứng yên thì thời gian không gây lệch được, nên chỉ còn sai vị trí/góc lắp. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do độ trễ thời gian: timestamp của LiDAR lệch so với lúc đo thật, robot đã đi thêm một đoạn nên điểm bị kéo theo hướng chạy. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến: càng xa thì lệch (tính bằng pixel) càng giảm. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do độ trễ: tỉ lệ thuận với vận tốc (độ dời ≈ v·τ). |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay 90°/s). |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | IMU. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,00 (chu kỳ trung vị 33,33 ms, jitter p95 0,58 ms) | 2 khoảng: t = 5,807 s dài 66,3 ms; t = 14,407 s dài 67,0 ms (mỗi khoảng mất 1 khung) | — |
| LiDAR | 10,00 (chu kỳ 100,0 ms) | không có | 89,3 |
| odom | 100,0 | không có | 9,8 |
| GNSS | 10,0 | 1 khoảng: t = 11,95 s dài 3,10 s (mất tín hiệu dưới mái che) | 2018,9 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 13,38, encoder 0,56, giữ mẫu GNSS cuối 45,00.

Vì sao sai số vị trí của IMU tăng theo t²: bias gia tốc b không đổi, tích phân lần một cho sai số vận tốc b·t (tăng tuyến tính), tích phân lần hai cho sai số vị trí ½·b·t². Vì vậy thời gian gấp đôi thì sai số gấp bốn (test `test_dead_reckon_slide13` kiểm p(60 s)/p(30 s) = 4). Với con quay: trên log của tôi, ở đoạn đứng yên S0 (0,20–4,80 s) bias gyro ước lượng là −0,0115 rad/s, yaw trôi −0,053 rad trong ~4,6 s, ngoại suy ra −39,4° sau 60 s.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 14,6 px (RMS ở S0; Δu từ 17,7 px ở cọc gần Z = 5,7 m xuống 13,0 px ở cọc xa Z = 29,7 m; \|Δv\| < 0,2 px) | Sai extrinsics ᴮT_L: LiDAR lắp lệch cả góc yaw θ lẫn tịnh tiến ngang d | Ở S0 robot đứng yên nên độ trễ không gây lệch. Fit Δu = a + b/Z trên 5 cọc: a = 11,94 px (phần không đổi theo Z → lệch xoay), b = 32,16 px·m (phần giảm theo 1/Z → lệch tịnh tiến), kết luận `both`. Hình `fig_cp4_du_vs_Z.png` | θ = 0,855°, d = 3,30 cm; RMS tái chiếu trước/sau khi sửa: 14,64 / 0,094 px | Quét lưới (thô rồi mịn) tìm θ, d cực tiểu RMS ở S0, cập nhật ᴮT_L_mới = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)) | Tệp calib: `T_B_L` trong `results/calib_corrected.json` (giữ ᴮT_C) |
| Khi chạy: lệch 0,157 m dọc hướng chạy ở S1 (1,5 m/s), 0,081 m ở S2 (0,75 m/s), với τ = 0 | LiDAR gắn `scan_stamp` trễ hơn thời điểm đo thật một khoảng τ; khi robot chuyển động, dùng pose sai thời điểm làm cọc trong {W} bị dời v·τ | So hai vận tốc: độ dời tỉ lệ với v (tỉ lệ S1/S2 = 1,95 ≈ 2). So cost theo τ: S0 phẳng, S3 đáy nhọn. Hình `fig_cp5_cost.png` | τ = 105,0 ms; độ dịch ở S1/S2 = 0,157 / 0,081 m (τ suy ra từ độ dịch: 104,9 / 107,6 ms); sau khi bù τ: 0,0001 / 0,0020 m. RMS pixel ở S1 giảm từ 10,40 xuống 0,93 px, ở S3 từ 173,2 xuống 1,03 px | Lấy thời điểm đo của điểm = scan_stamp − τ + t_rel, rồi nội suy pose theo thời điểm đó; ghép camera theo `t_meas` | Driver LiDAR (gắn timestamp đúng lúc đo) hoặc tham số bù τ trong bước đồng bộ; bước nội suy pose dùng thời điểm đã bù |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Mọi phép đo trong CP4 đều so điểm LiDAR với pixel camera, tức chỉ phụ thuộc vào tích ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Một sai số ở ᴮT_L có thể bù y hệt bằng một sai số ở ᴮT_C mà tích không đổi, nên phần dư pixel không đổi. Muốn tách được thì cần một tham chiếu thứ ba gắn với {B}, ví dụ odometry khi robot chuyển động hoặc một mốc đo được vị trí trên thân robot.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Độ dời do sai τ một lượng Δ xấp xỉ bằng vận tốc nhân Δ. Ở S0 vận tốc bằng 0 nên đổi τ không đổi gì: trong `curves.S0` RMS chỉ dao động 0,88–1,00 px trên cả dải −50…250 ms. Ở S2 (0,75 m/s) đường có đáy nhưng thoải: 0,92–1,51 px trên cả dải, cách τ ước lượng ±50 ms chỉ lên 1,03 / 1,07 px. Ở S1 (1,5 m/s) dốc hơn: 0,93–17,68 px, ±50 ms lên 5,23 / 5,59 px. Ở S3 (quay 90°/s) cọc ở xa quét ngang trong ảnh rất nhanh, nên đáy nhọn nhất: 1,92–259,4 px, ±50 ms lên 81,8 / 82,1 px. Cực tiểu lưới thô của S1, S3 và tổng đều ở 104 ms; tinh chỉnh cho τ = 105,0 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Từ log đứng yên tìm được extrinsics giữa hai cảm biến (θ, d qua ᶜT_L), tần số, khoảng mất mẫu và bias gyro (trôi yaw), nhưng không tìm được τ vì cost phẳng. Muốn hiệu chuẩn lại sau va chạm thì log cần: một đoạn đứng yên có cọc ở nhiều khoảng cách (gần và xa) để tách θ với d; một đoạn quay tại chỗ để đo τ chính xác; và đoạn chạy thẳng ở hai vận tốc khác nhau để kiểm tra độ dời tỉ lệ với v.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 91,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −13,25 ms. Giải thích kết quả: với calib chưa sửa, phần dư pixel còn chứa lệch hình học khoảng 14 px không phụ thuộc thời gian. Bộ tìm τ cố giảm cả phần dư này bằng cách dịch τ, vì độ dời do chuyển động cũng tạo ra lệch theo u, nên τ bị kéo lệch 13 ms. Phải sửa extrinsics (CP4) trước rồi mới ước lượng τ.

## 5. Bốn lỗi cài sẵn

Thông báo dưới đây lấy bằng cách tạm đưa lại từng lỗi vào mã rồi chạy test của CP tương ứng.

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)"; kết quả (0,45; −0,3) thay vì (0,1; …) | Lấy nhầm cx = K[1,2] và cy = K[0,2] (đảo chỗ). Ảnh vuông có cx = cy nên test ảnh vuông không phát hiện được | Dùng cx = K[0,2], cy = K[1,2] |
| B2 `frames.chain` | "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)" | Vòng lặp tính `out = T @ out`, nên chain(A, B) = B @ A (sai thứ tự) | Đổi thành `out = out @ T`, để chain(A, B, C) = A @ B @ C |
| B3 `frames.R_B_from_C` | "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)"; nhận được y_B = +1 | Hàng thứ hai là [1, 0, 0], tức y_B = +x_C, sai dấu so với quy ước y_B = −x_C | Sửa hàng thứ hai thành [−1, 0, 0] |
| B4 `timing.camera_time` | "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)"; nhận được (1,03; 2,03) thay vì (1,0; 2,0) | Trả về `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (giữa lúc phơi sáng) | Trả về `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).

1. **Đúng.** Ở S0 vẫn lệch 14,64 px (RMS). Sửa riêng ᴮT_L (θ = 0,855°, d = 3,30 cm) thì còn 0,094 px, nên nguyên nhân là extrinsics.
2. **Đúng.** Với τ = 0, cọc trong {W} bị dời 0,157 m ở S1. Bù τ = 105,0 ms thì độ dời còn 0,0001 m.
3. **Đúng một nửa.** Lệch tịnh tiến giảm theo 1/Z (b = 32,16 px·m). Nhưng tôi không nêu phần lệch xoay: phần này gần như không đổi theo khoảng cách (a = 11,94 px). Trên log của tôi có cả hai: Δu đi từ 17,7 px ở cọc gần (5,7 m) xuống 13,0 px ở cọc xa (29,7 m), không giảm về 0.
4. **Đúng.** Độ dời ở S1 (1,5 m/s) là 0,157 m, ở S2 (0,75 m/s) là 0,081 m. Tỉ lệ 1,95 ≈ 2, đúng bằng tỉ lệ vận tốc.
5. **Đúng.** Đường cost của S3 nhọn nhất: RMS từ 1,92 px ở đáy lên khoảng 82 px khi τ lệch ±50 ms. S1 chỉ lên khoảng 5,4 px, S2 khoảng 1,05 px, còn S0 phẳng (0,88–1,00 px).
6. **Sai.** Sau 30 s, encoder chỉ sai 0,56 m, IMU sai 13,38 m, giữ mẫu GNSS cuối sai 45,0 m. Tôi đánh giá IMU quá cao. Tích phân hai lần gia tốc có bias làm sai số tăng theo t², còn encoder đo trực tiếp quãng đường nên sai số tăng chậm.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,141 / 0,017 m (`results/cp5_deskew.json`, đoạn S3, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: deskew đưa mọi điểm trong một vòng quét về hệ {B} tại cùng một thời điểm (đầu vòng quét thật), nên sửa được méo do robot chuyển động trong 100 ms của vòng quét (khi quay 90°/s, tường bị cong rõ, RMS 14,1 cm giảm còn 1,7 cm). Deskew không sửa được: sai τ (nếu thời điểm đầu vòng sai thì cả vòng vẫn lệch, nên phải ước lượng τ trước), sai extrinsics, sai số của chính odometry, và chuyển động của vật trong cảnh. Nó chỉ có tác dụng trong phạm vi một vòng quét.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? Odometry trong lab được coi là pose chuẩn (nhiễu 2 mm, 0,03°). Trên robot thật odometry trượt bánh và trôi, nên sai số pose sẽ lẫn vào τ và deskew. Điểm LiDAR đã được phân đoạn sẵn và cọc là hình trụ biết bán kính. Thực tế phải tự phân đoạn, có nhiễu, che khuất và vật phản xạ kém, nên tâm cọc kém chính xác hơn. τ trong lab là hằng số. Thực tế độ trễ có thể dao động (jitter mạng, tải CPU) và đồng hồ các cảm biến trôi so với nhau, nên cần đồng bộ phần cứng (PTP) hoặc ước lượng lại định kỳ. Camera không có méo (dist = 0) và K đúng, nên mọi phần dư đều quy được cho ᴮT_L. Thực tế sai K hoặc méo ống kính sẽ lẫn vào θ và d. Lab chỉ có lệch yaw và lệch ngang. Robot thật có thể lệch cả 6 bậc tự do, cần thêm đoạn chuyển động và cọc ở nhiều độ cao để quan sát được.
