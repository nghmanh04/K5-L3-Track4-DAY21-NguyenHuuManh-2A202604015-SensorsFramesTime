# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Codex (AI coding assistant) | Gợi ý cách triển khai các TODO, rà lại công thức và hỗ trợ viết báo cáo | AI từng gợi ý dùng `np.linalg.inv` cho `inv_T`. Tôi phát hiện sai vì yêu cầu LO3 và rubric ghi rõ phải dùng công thức [Rᵀ, −Rᵀt]; tôi kiểm tra lại bằng ví dụ slide 34 và test CP3 nên đã thay bằng công thức tường minh. |

Tôi tự kiểm chứng kết quả bằng cách chạy `python run.py check CP1` đến `CP5`, chạy toàn bộ pytest và đối chiếu từng con số trong báo cáo với các tệp JSON trong `results/`. Ví dụ, τ = 74,25 ms không chỉ lấy từ `estimate_tau` mà còn được kiểm tra chéo bằng hai ước lượng độc lập từ `world_shift`: 74,7 ms ở S1 và 75,8 ms ở S2. Tương tự, θ = 1,14° và d = 2,38 cm được xác nhận bởi RMS tái chiếu giảm từ 18,14 px xuống 0,062 px.

## Việc tốn nhiều thời gian nhất

Việc tốn nhiều thời gian nhất là tách ảnh hưởng của sai số hiệu chuẩn khỏi sai số thời gian ở CP5. Ban đầu tôi đo τ khi ᴮT_L vẫn còn sai và nhận được 58,5 ms; đường cost vẫn có cực tiểu rõ nên rất dễ tin. Chỉ sau khi sửa extrinsics ở CP4 và chạy lại mới thấy τ đổi thành 74,25 ms, còn hai ước lượng từ độ dịch theo vận tốc mới khớp nhau. Bài học là phải hiệu chuẩn hình học trước rồi mới đo thời gian, và luôn kiểm tra chéo bằng một phép đo độc lập.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Đầu tiên tôi sẽ kiểm tra timestamp thật của từng driver: camera dùng `t_meas` hay `t_recv`, LiDAR gắn `scan_stamp` lúc bắt đầu hay lúc nhận xong vòng quét, và đồng hồ của các driver có cùng nguồn hay không. Sau đó tôi sẽ cho robot quay tại chỗ chậm và đều để xem cost theo τ có đáy nhọn đúng một giá trị hay bị trôi, vì đó là phép thử nhanh nhất phát hiện lệch đồng bộ trước khi đổ lỗi cho extrinsics.
