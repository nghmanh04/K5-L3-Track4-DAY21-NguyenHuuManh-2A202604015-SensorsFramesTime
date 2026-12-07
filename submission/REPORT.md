# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Dự đoán cho log của MSHV `2A202604015`, ghi trước khi cài đặt CP1–CP5.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Vì sao điểm LiDAR vẫn lệch khi robot đứng yên? | Góc hoặc vị trí lắp tương đối giữa LiDAR và camera sai. Ở S0, dịch thời điểm đo vẫn cho cùng một pose. |
| 2 | Vì sao cọc lệch thêm theo hướng chạy? | Timestamp LiDAR trễ khiến phép đổi sang hệ thế giới dùng vị trí robot đã đi quá thời điểm đo. |
| 3 | Thành phần nào thay đổi theo khoảng cách? | Cùng một độ dịch ngang sẽ chiếm nhiều pixel hơn ở cọc gần, xấp xỉ tỉ lệ với 1/Z. Thành phần do yaw gần trục quang gần như hằng. |
| 4 | Thành phần nào thay đổi theo vận tốc? | Với độ trễ cố định, độ dịch của cọc trong hệ thế giới xấp xỉ vτ. Giảm nửa tốc độ sẽ giảm nửa độ dịch. |
| 5 | Đoạn nào cho thấy độ trễ rõ nhất? | S3. Khi quay nhanh, hướng nhìn tới cọc đổi ngay cả với cọc xa, nên sai vài mili giây cũng làm tăng sai số pixel. |
| 6 | Nguồn nào đáng tin nhất khi mất GNSS 30 s? | Encoder, nếu bánh bám đường. Encoder vẫn đo được quãng đường, mẫu GNSS cuối đứng yên còn bias gia tốc tích lũy qua hai lần tích phân. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,005 | 10,340 s (0,067 s) và 10,407 s (0,066 s) | không áp dụng |
| LiDAR | 10,000 | không có | 86,70 |
| odom | 100,000 | không có | 9,82 |
| GNSS | 10,000 | 11,950 s (3,100 s) | 2051,99 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 26,059, encoder 0,612, giữ mẫu GNSS cuối 45,000.

Vì sao sai số vị trí của IMU tăng theo t²: gia tốc có bias b bị tích phân một lần thành vận tốc sai b·t, rồi tích phân lần nữa thành vị trí sai ½·b·t². Vì vậy tăng gấp đôi thời gian mất GNSS thì sai số tăng gấp bốn, đúng với quan hệ Δp(2t) = 4·Δp(t).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch trung vị 17,4 px (trung bình 18,1 px, khoảng 16,7–20,7 px) | Sai lắp đặt tương đối giữa LiDAR và camera: lệch xoay θ và lệch ngang d | Fit du = a + b/Z trên các cọc ở S0. Lệch xoay cho a gần hằng; lệch tịnh tiến cho b/Z giảm khi Z tăng. du giảm từ 20,7 px ở Z = 5,68 m xuống 16,7 px ở Z = 34,70 m, nên có cả hai thành phần: a = 15,90 px, b = 27,39 px·m | θ = 1,14°, d = 2,38 cm; RMS tái chiếu trước/sau khi sửa: 18,14/0,062 px | Giữ nguyên ᴮT_C theo quy ước, hiệu chuẩn lại ᴮT_L: xoay thêm rot_z(θ) và dịch (0, d, 0) | `starter/extrinsics.py` (`refine_extrinsics`), kết quả trong `results/calib_corrected.json` |
| Khi chạy: lệch khoảng 0,11 m ở S1 (1,5 m/s) | Timestamp LiDAR trễ τ so với thời điểm đo thật; pose dùng để bù chuyển động bị lấy muộn hơn | Quét cost theo τ trên S1, S2, S3. Nếu là lỗi thời gian, cost có cực tiểu tại cùng một τ và độ dịch trong hệ thế giới tỉ lệ với vận tốc | τ = 74,25 ms; độ dịch ở S1/S2 = 0,113/0,0569 m (tỉ số 1,98 so với tỉ số tốc độ 2,00); sau khi bù còn 0,0007/0,0012 m | Nội suy pose tại t_point = scan_stamp − τ + t_rel, rồi mới đưa điểm qua {W} về {B} ở thời điểm camera | `starter/timing.py` (`estimate_tau`, `project_center_at_camera_time`, `deskew_scan`); sửa timestamp tại driver nếu có quyền truy cập |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Phép chiếu chỉ phụ thuộc vào phép biến đổi tổng hợp ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nếu nhân thêm một sai số chung vào bên trái, ví dụ dịch hoặc xoay cả cụm camera–LiDAR trong {B}, thì hiệu ứng lên pixel triệt tiêu trong tích. Cùng một bộ sai số pixel có thể được giải thích bằng cách dịch camera theo chiều này và dịch LiDAR theo chiều ngược lại. Muốn tách riêng cần một nguồn đo độc lập, ví dụ pose chuẩn của robot hoặc một target calibration có toạ độ đã biết trong {B}.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Ở S0 robot đứng yên nên mọi τ cho cùng một pose, cost gần như không đổi: 0,93 px ở −50 ms, 0,93 px ở 74 ms và 0,92 px ở 250 ms. Ở S2 vận tốc chỉ 0,75 m/s nên độ dịch v·τ nhỏ, đáy nông: 1,35 px ở −50 ms, cực tiểu 0,90 px quanh 56 ms và 1,67 px ở 250 ms. Ở S3 robot quay 90°/s nên hướng tới cọc đổi nhanh, cost tăng mạnh khi τ sai: 205,6 px ở −50 ms, cực tiểu 1,17 px tại 74 ms và 309,4 px ở 250 ms. Hình `results/fig_cp5_cost.png` và các mảng `curves.S0`–`curves.S3` trong `results/cp5_time.json` thể hiện đúng ba hình dạng này.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Chỉ với log đứng yên, ta tìm được hình học lắp đặt (θ, d) và kiểm tra được K, vì mọi cặp LiDAR–camera đều ở cùng một pose. Ta không tìm được τ vì không có chuyển động để tạo độ dịch tỉ lệ với thời gian; đường cost theo τ phẳng. Muốn hiệu chuẩn lại sau va chạm, log cần có một đoạn đứng yên (S0) để đo lại θ và d, ít nhất hai đoạn chạy thẳng ở hai tốc độ khác nhau (S1, S2) để kiểm tra τ và tính tỉ lệ theo vận tốc, và một đoạn quay tại chỗ (S3) để τ hiện rõ nhất.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 58,50 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −15,75 ms. Giải thích: khi ᴮT_L còn sai 2,38 cm, tâm cọc bị đẩy lệch trong ảnh theo hướng phụ thuộc khoảng cách. Bộ tối ưu τ dùng hình học sai đó nên một phần sai số lắp đặt bị hấp thụ vào độ trễ thời gian. Sau khi sửa extrinsics, τ mới là 74,25 ms và khớp với hai ước lượng độc lập từ độ dịch trong hệ thế giới: 74,7 ms ở S1 và 75,8 ms ở S2. Thứ tự đúng là hiệu chuẩn hình học trước, rồi mới đo thời gian.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Test backproject/ray lệch ở ảnh không vuông; ví dụ pixel (720, 400) không trả về (1; 0,5) | Hoán đổi tâm chiếu: dùng `K[1, 2]` (cy) cho trục u và `K[0, 2]` (cx) cho trục v | Dùng đúng `K[0, 2]` cho x và `K[1, 2]` cho y |
| B2 `frames.chain` | Ví dụ slide 33 sai thứ tự; `chain(A, B)` cho B·A thay vì A·B | Tích lũy bằng `out = T @ out`, tức áp phép biến đổi mới nhất về bên trái | Đổi thành `out = out @ T` để phép bên phải được áp dụng trước |
| B3 `frames.R_B_from_C` | Ví dụ đổi trục slide 29: (1; 0,5; 10) cho y_B = +1 thay vì −1 | Hàng thứ hai ghi `[1, 0, 0]` thay vì `[−1, 0, 0]`, sai dấu trục y_B = −x_C | Sửa hàng 2 thành `[-1, 0, 0]` |
| B4 `timing.camera_time` | Cost theo τ lệch khoảng 30 ms; ghép ảnh với pose tại lúc nhận thay vì lúc phơi sáng | Trả `cam["t_recv"]` thay vì `cam["t_meas"]` | Trả `cam["t_meas"]`, thời điểm giữa phơi sáng |

## 6. Đối chiếu dự đoán

1. Đúng. Lệch khi đứng yên do extrinsics: hiệu chuẩn lại cho θ = 1,14° và d = 2,38 cm, đưa RMS từ 18,14 px xuống 0,062 px. Thành phần du hằng 15,90 px đúng là do lệch xoay.
2. Đúng. Nguyên nhân là timestamp LiDAR trễ; τ đo được 74,25 ms. Ở 1,5 m/s, độ dịch trong hệ thế giới là 0,113 m, đúng bậc v·τ = 1,5 × 0,074 = 0,111 m.
3. Đúng. Thành phần tịnh tiến cho du ≈ f·d/Z, giảm theo 1/Z. Số đo du giảm từ 20,7 px ở Z = 5,68 m xuống 16,7 px ở Z = 34,70 m; fit cho b = 27,39 px·m, tức d = b/f = 3,4 cm trước khi tinh chỉnh.
4. Đúng. Độ dịch tỉ lệ với vận tốc: dx_S1/dx_S2 = 1,98, trong khi v_S1/v_S2 = 1,4997/0,7504 = 2,00. Sau khi bù τ, cả hai độ dịch đều gần 0.
5. Đúng. S3 cho cost nhọn nhất: 205,6 px ở −50 ms xuống 1,17 px tại 74 ms rồi 309,4 px ở 250 ms. S0 phẳng gần như hoàn toàn.
6. Đúng. Sau 30 s mất GNSS, encoder sai 0,61 m, IMU sai 26,06 m, giữ mẫu GNSS cuối sai 45,00 m. Encoder là nguồn đáng tin nhất trong log này.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1395 / 0,0162 m (`results/cp5_deskew.json`).

Deskew sửa được méo do robot chuyển động trong một vòng quét: mỗi điểm được đưa về {B} tại thời điểm đầu vòng quét bằng pose nội suy tại t0 + t_rel, nên tường trong S3 thẳng lại và RMS giảm gần chín lần. Deskew không sửa được sai số hiệu chuẩn (θ, d), không sửa được timestamp trễ τ nếu chưa ước lượng đúng, và không sửa được méo của chuyển động nhanh hơn giả thiết hoặc méo phi cứng giữa các vòng quét.

## 8. Giới hạn

Log mô phỏng này lý tưởng hơn robot thật ở nhiều điểm: camera không có méo ảnh, không có rolling shutter hay nhoè chuyển động; nhãn cọc và tường đã tách sẵn; odometry được coi là pose chuẩn với nhiễu rất nhỏ; các cọc đứng yên tuyệt đối; không có phản xạ đa đường hay mất điểm do vật liệu. Vì vậy θ, d và τ ở đây sạch hơn thực tế, và kết luận "sửa calib rồi đo thời gian" vẫn đúng về nguyên lý nhưng trên robot thật cần thêm bước hiệu chuẩn méo ảnh, đồng bộ đồng hồ giữa các driver và kiểm tra độ trễ theo từng cảm biến. Nếu bỏ qua các bước đó, sai số còn lại có thể bị quy sai cho extrinsics hoặc cho timestamp.
