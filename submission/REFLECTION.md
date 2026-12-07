# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (Opus 5) | Giải thích đề, viết các hàm TODO trong `starter/` (sensors, camera, frames, extrinsics, timing), sửa 4 lỗi B1–B4, chạy test, điền báo cáo | Lần 1: khi viết `R_B_from_C`, AI đặt hàng 2 của ma trận là [0, 1, 0] (y_B = +y_C) — test `test_R_B_from_C_slide29_b3` fail vì (1; 0,5; 10) trong {C} ra (10; 0,5; −0,5) thay vì (10; −1; −0,5); phát hiện bằng cách so với bảng đổi trục slide 29 (y_B = −x_C) rồi sửa thành [−1, 0, 0]. Lần 2: trong `world_shift`, AI dùng nhầm biến góc `_` làm mảng xoay và đánh chỉ số boolean lệch chiều — IndexError ngay khi chạy test; sửa bằng cách đặt tên biến đúng và lọc theo `cen["pole_id"][m] == pid`. Mọi mã nộp đã được đọc lại và chạy qua test công khai (34 test) trước khi nộp |

Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra: Bước chiếu LiDAR → camera được kiểm chứng độc lập bằng ví dụ slide 36: điểm ᴸp = (6; −1; −0,6) phải cho ᶜp = (1; 0,3; 5,7) và pixel (780,35; 402,11) — chạy `python run.py all` thấy đúng trong `results/cp3_frames.json` (`slide36_C_p`, `slide36_uv`). Ngoài ra dùng ngược: chiếu lại 2 pixel có độ sâu Z cho sẵn qua `backproject` và so với điểm gốc (test roundtrip), sai số < 1e-6.

## Việc tốn nhiều thời gian nhất

CP5, cụ thể là phần `estimate_tau` và `project_center_at_camera_time`: phải ghép đúng thứ tự 4 phép biến đổi ({L}→{B} lúc t_point, {B}→{W} lúc t_point, {W}→{B} lúc t_cam, {B}→{C}), xử lý batch (N, 3, 3) bằng einsum, và hiểu vì sao cost S0 phẳng còn S3 nhọn. Ba lỗi cài sẵn B2, B3, B4 đều nằm đúng những chỗ này nên phải sửa xong mới đo được τ đúng (B4 làm τ lệch đúng 30 ms).

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra quy ước trục và thời điểm đo của từng cảm biến trước khi tin extrinsics: đọc datasheet xem trục y của camera chỉ xuống hay lên, driver LiDAR gắn timestamp lúc đo hay lúc nhận (độ trễ truyền), và camera báo t_capture (giữa phơi sáng) hay t_receive. Cả hai loại sai quy ước này đều tạo lệch có quy luật giống lỗi lắp đặt, và cách duy nhất phân biệt là chạy đúng phép thử của lab này: fit du = a + b/Z trên cọc gần/xa khi đứng yên, và quét cost theo τ trên đoạn quay tại chỗ.
