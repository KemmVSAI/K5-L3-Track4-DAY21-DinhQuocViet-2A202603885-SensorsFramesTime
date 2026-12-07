# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

MSHV: 2A202603885 — Đinh Quốc Việt. Mọi số đo dưới đây lấy từ `results/` sinh bằng `python run.py all` trên log của MSHV 2A202603885.

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Lệch lắp đặt giữa LiDAR và camera (extrinsics ᴮT_L sai): có thể là góc xoay nhỏ θ quanh trục đứng hoặc độ dịch ngang d của LiDAR. Robot đứng yên nên không phải do thời gian; lệch này là hằng số theo từng cọc. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Độ trễ thời gian: driver gắn timestamp cho vòng quét LiDAR lúc nhận dữ liệu (scan_stamp), trễ hơn thời điểm đo thật một khoảng τ. Trong lúc đó robot đã đi thêm v·τ, nên tâm cọc bị đẩy theo hướng chạy. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: chiếu lên ảnh cho Δu ≈ f·d/Z, nên càng gần (Z nhỏ) lệch càng lớn, càng xa càng nhỏ. Lệch xoay θ cho Δu ≈ f·tanθ gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do độ trễ thời gian: độ dịch trong thế giới thực ≈ v·τ, nên tỉ lệ thuận với vận tốc. Chạy 1,5 m/s lệch gấp đôi chạy 0,75 m/s; đứng yên thì không có lệch phần này. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay tại chỗ 90°/s): xoay làm điểm trên ảnh dịch mạnh nhất theo góc xoay trong khoảng τ, nên đường cost theo τ có đáy sắc nhất, τ tìm được chính xác nhất. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder: đo trực tiếp quãng đường nên sai số nhỏ và tăng tuyến tính. IMU tích phân hai lần sẽ có sai số tăng theo t² do bias gia tốc. Giữ mẫu GNSS cuối thì sai số bằng đúng quãng đường đã đi (1,5 m/s × 30 s = 45 m), lớn nhất. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,0 | (9,207 s; 66,7 ms) và (18,674 s; 66,9 ms) — 2 khung ảnh mất | — |
| LiDAR | 10,0 | không có | 71,3 |
| odom | 100,0 | không có | 9,9 |
| GNSS | 10,0 | (11,95 s; 3,1 s) — mất tín hiệu dưới mái che | 2 051,9 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 29,35, encoder 0,67, giữ mẫu GNSS cuối 45,0.

Vì sao sai số vị trí của IMU tăng theo t²: bias gia tốc hằng b bị tích phân hai lần. Lần một cho vận tốc sai tăng tuyến tính Δv = b·t; lần hai cho vị trí sai Δp = ½·b·t². Thời gian gấp đôi thì sai số vị trí gấp bốn: Δp(2t) = 4·Δp(t) (test `dead_reckon` kiểm đúng tỉ số 4,0).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 11,5–15,7 px (du), nhiều ở cọc gần | Sai extrinsics: vừa xoay θ vừa dịch d (classify cho `kind = "both"`) | Fit du = a + b/Z theo 6 cọc có Z từ 5,7 m đến 34,7 m: số hạng hằng a là xoay, số hạng 1/Z b là tịnh tiến (hình `fig_cp4_du_vs_Z.png`: đường fit dốc, cọc #1 gần lệch ~15,7 px, cọc #6 xa chỉ ~11,5 px) | θ = −0,77°, d = −2,9 cm; RMS tái chiếu trước/sau khi sửa: 12,86 / 0,075 px | Cập nhật ᴮT_L: ᴮT_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0)) | File calib (đã lưu `results/calib_corrected.json`); trên robot thật là bước hiệu chuẩn lại extrinsics |
| Khi chạy: lệch ~0,18 m ở 1,5 m/s | Độ trễ τ của timestamp LiDAR: driver gắn scan_stamp lúc nhận, muộn hơn lúc đo | Hai phép thử: (1) so độ dịch S1/S2 — τ sai Δ thì dịch v·Δ, nên giảm nửa vận tốc phải giảm nửa độ dịch; (2) quét cost theo τ — đáy tại τ đúng, S3 sắc nhất (hình `fig_cp5_cost.png`) | τ = 123 ms; độ dịch ở S1/S2 = 0,184 / 0,092 m (ratio 1,99 ≈ 2); sau khi bù τ, dx ≈ 0,0005 m | Bù τ khi ghép: t_point = scan_stamp − τ + t_rel; về lâu dài sửa driver gắn timestamp lúc đo | Driver gắn timestamp (nguồn gốc); bước nội suy/ghép trong pipeline (bù tạm) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Vì dữ liệu chỉ cho ta cặp tương ứng "điểm trong {L} ↔ pixel trong ảnh", tức chỉ giúp hợp thành ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Một sai số ở ᴮT_L và một sai số thích hợp ở ᴮT_C cho cùng một hiệu ứng trên ảnh (cùng một ᶜT_L), nên không có thông tin nào phân biệt được hai bên. Vì vậy lab quy ước coi ᴮT_C đúng và gộp toàn bộ sai số vào ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Ở S0 robot đứng yên: pose lúc t_point và lúc t_cam như nhau, đổi τ chỉ đổi thời điểm lấy pose nhưng pose không đổi, nên RMS gần hằng (0,87–0,97 px trên toàn dải −50…250 ms — đường `curves.S0`, 822 cặp). Ở S2 (0,75 m/s) một sai Δτ chỉ dịch điểm v·Δτ ≈ 0,0075 m/1 ms, nên lòng chảo rộng, đáy thoải (S2 giảm từ 1,74 px xuống 1,20 px). Ở S3 quay 90°/s, quét 100 ms trong một vòng là 9° xoay: điểm LiDAR đổi tư thế mạnh, sai Δτ làm lệch pixel lớn (RMS tại τ = 0 lên tới 203 px), nên đáy nhọn — giảm từ 291,9 px xuống 1,86 px chỉ trong vài ms quanh τ = 123 ms (đường `curves.S3`).
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Chỉ có log đứng yên: tìm được extrinsics (θ, d — vì độ trễ không gây lệch khi đứng yên), không tìm được τ (cost phẳng, mọi τ như nhau). Sau va chạm cần: (a) một đoạn đứng yên để đo lại θ, d; (b) ít nhất một đoạn chuyển động, tốt nhất là đoạn quay tại chỗ như S3 để đo lại τ với đáy cost nhọn; có thêm đoạn chạy thẳng với hai vận tốc khác nhau để kiểm tra chéo bằng tỉ số độ dịch ≈ tỉ số vận tốc.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 133,5 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 10,5 ms. Giải thích kết quả: với calib sai (θ = −0,77°, d = −2,9 cm), phép chiếu LiDAR bị lệch hình học có sẵn; bước cực tiểu hoá cost theo τ dùng một phần dịch thời gian để "bù" lệch hình học đó trên các đoạn chuyển động, nên τ ước từ calib ban đầu bị đẩy lệch thêm 10,5 ms. Khi calib đã sửa, phần hình học đã đúng nên τ = 123,0 ms là giá trị thuần thời gian; giá trị này khớp với ước lượng độc lập từ độ dịch thế giới thực (tau_S1 = 123,0 ms, tau_S2 = 123,9 ms từ world_shift tại τ = 0). Kết luận: lỗi extrinsics làm đo τ sai, nên phải sửa calib trước rồi mới ước τ.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: normalize(K, [[720, 400]]) phải ra (0,1; 0,05) | Lấy nhầm chỉ số K: cx lấy từ K[1,2] (thực chất là cy) và cy lấy từ K[0,2] (thực chất là fx... cột 2 của hàng 0) — hai thành phần tâm ảnh bị hoán đổi chéo giữa hai hàng | x = (u − K[0,2])/K[0,0], y = (v − K[1,2])/K[1,1]. Ảnh vuông (fx = fy, cx = cy) không phát hiện được vì hoán đổi vẫn ra đúng số |
| B2 `frames.chain` | `test_chain_order_b2` fail: chain(A, B) ≠ A @ B | Vòng lặp nhân `out = T @ out` — ma trận mới nhân vào bên trái, đảo ngược thứ tự so với yêu cầu chain(A, B, C) = A @ B @ C | Đổi thành `out = out @ T` để ma trận sau nhân vào bên phải |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: (1; 0,5; 10) trong {C} ra (10; 0,5; −0,5) thay vì (10; −1; −0,5) | Hàng 2 của ma trận là [1, 0, 0] tức y_B = +x_C, trong khi quy ước slide 29 là y_B = −x_C; ma trận này có định thức −1, không phải phép xoay hợp lệ | Đổi hàng 2 thành [−1, 0, 0]: x_B = z_C, y_B = −x_C, z_B = −y_C |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: camera_time trả t_recv (1,03; 2,03) thay vì t_meas | Dùng thời điểm driver nhận ảnh thay vì thời điểm đo (giữa phơi sáng); t_recv trễ hơn t_meas đúng 30 ms độ trễ truyền, nên τ tìm được lệch thêm đúng 30 ms | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Đứng yên vẫn lệch 11,5–15,7 px do extrinsics; sửa θ = −0,77°, d = −2,9 cm thì RMS từ 12,86 px xuống 0,075 px (`cp4_extrinsics.json`).
2. **Đúng.** τ = 123 ms; tại τ = 0 cọc bị đẩy theo hướng chạy 0,184 m ở S1 (1,5 m/s); bù τ = 123 ms thì độ dịch còn ~0,0005 m ≈ 0 (`cp5_time.json`).
3. **Đúng.** Fit du = a + b/Z cho a = −10,75 px (thành phần xoay, không đổi theo Z) và b = −28,13 px·m (thành phần tịnh tiến, tỉ lệ 1/Z): cọc #1 ở 5,7 m lệch 15,66 px, cọc #6 ở 34,7 m chỉ lệch 11,45 px — phần chênh 4,2 px là thành phần 1/Z.
4. **Đúng.** Độ dịch tỉ lệ vận tốc: dx_S1 = 0,184 m tại 1,5 m/s, dx_S2 = 0,092 m tại 0,75 m/s, ratio = 1,99 ≈ 2; đứng yên S0 thì không có độ dịch (`world_shift_tau0`).
5. **Đúng.** Đường cost S3 có đáy nhọn nhất (291,9 px → 1,86 px, dốc nhất quanh τ = 123 ms); S0 phẳng hoàn toàn, không đo được τ (`fig_cp5_cost.png`).
6. **Đúng.** Encoder sai 0,67 m < IMU 29,35 m < giữ mẫu GNSS cuối 45,0 m; trung bình IMU + encoder (15,0 m) vẫn tệ hơn dùng riêng encoder vì IMU kéo xuống (`outage_report`).

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,140 / 0,017 m (`results/cp5_deskew.json`, 32 vòng quét ở S3).

Deskew sửa được gì, không sửa được gì: Deskew đưa mọi điểm của một vòng quét về cùng một mốc thời gian t0, nên sửa được méo do robot chuyển động **trong phạm vi một vòng quét** (ở S3, giữa đầu và cuối vòng quét robot quay ~9°, khiến tường cong đi 14 cm RMS). Không sửa được: (1) lệch thời gian giữa các vòng quét với camera — đó là việc của τ; (2) sai extrinsics; (3) nhiễu đo và lỗi segmentation; (4) méo do robot chuyển động giữa các vòng quét khác nhau. Deskew cũng phụ thuộc τ đúng (t0 = scan_stamp − τ), nên τ sai thì deskew cũng lệch theo.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm sau, và ảnh hưởng tới kết luận:

1. **Cảm biến "sạch" hơn thật:** cọc phản quang đứng yên, được phân đoạn sẵn (label có sẵn), lens distortion = 0, odom chuẩn (nhiễu 2 mm, 0,03°). Nhờ đó RMS sau sửa chỉ còn 0,075 px và τ sắc nét đến ±1 ms — trên robot thật các con số này xấu hơn nhiều, nhưng **quy trình chẩn đoán** (fit a + b/Z, quét cost theo τ, so độ dịch giữa hai vận tốc) vẫn áp dụng được.
2. **Odom được coi là pose chuẩn:** mọi ước lượng (θ, d, τ, deskew) đều dựa trên odom. Trên robot thật odom trôi (đặc biệt yaw của IMU trôi 41,9°/60 s với bias đo được — nếu lấy IMU thay odom thì mọi kết quả sai theo), nên cần SLAM/GNSS-RTK làm mốc trước khi tin các con số.
3. **Không có thời gian phơi sáng, motion blur, jitter cảm biến thật:** τ ở đây là một hằng số duy nhất; trên thật mỗi khung ảnh có thời điểm phơi sáng khác nhau, τ có thể dao động — khi đó cần ghép theo t_meas từng khung và ước τ theo từng khoảng.
4. **Mất GNSS đơn giản (1 trục, bias hằng):** kết luận "encoder đáng tin nhất" phụ thuộc giả định encoder scale lỗi 1% ; trên thật cần thêm đo đạc để kết luận nguồn nào tốt nhất cho từng loại đoạn đường.

Kết luận của lab (lệch đứng yên do extrinsics, lệch khi chạy do τ, deskew sửa méo trong một vòng quét) là đúng trong mô hình; áp lên robot thật cần làm lại phép thử với dữ liệu thật thay vì tin trực tiếp các con số.
