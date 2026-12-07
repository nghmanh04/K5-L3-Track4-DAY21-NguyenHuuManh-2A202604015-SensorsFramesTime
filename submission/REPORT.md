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
| camera | _(điền)_ | _(điền)_ | — |
| LiDAR | _(điền)_ | _(điền)_ | _(điền)_ |
| odom | _(điền)_ | _(điền)_ | _(điền)_ |
| GNSS | _(điền)_ | _(điền)_ | _(điền)_ |

Sai số vị trí sau 30 s mất GNSS (m): IMU _(điền)_, encoder _(điền)_, giữ mẫu GNSS cuối _(điền)_.

Vì sao sai số vị trí của IMU tăng theo t²: _(điền)_

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch _(điền)_ px | _(điền)_ | _(điền)_ | θ = _(điền)_°, d = _(điền)_ cm; RMS tái chiếu trước/sau khi sửa: _(điền)_ px | _(điền)_ | _(điền)_ |
| Khi chạy: lệch _(điền)_ m | _(điền)_ | _(điền)_ | τ = _(điền)_ ms; độ dịch ở S1/S2 = _(điền)_ | _(điền)_ | _(điền)_ |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? _(điền)_
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. _(điền)_
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? _(điền)_
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là _(điền)_ ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là _(điền)_ ms. Giải thích kết quả: _(điền)_

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | _(điền)_ | _(điền)_ | _(điền)_ |
| B2 `frames.chain` | _(điền)_ | _(điền)_ | _(điền)_ |
| B3 `frames.R_B_from_C` | _(điền)_ | _(điền)_ | _(điền)_ |
| B4 `timing.camera_time` | _(điền)_ | _(điền)_ | _(điền)_ |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo). _(điền)_

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: _(điền)_ / _(điền)_ m (`results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì: _(điền)_

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? _(điền)_
