# Báo cáo Day 24 · Hợp nhất cảm biến và dự đoán chuyển động

**Học viên:** Nguyễn Quốc Việt · **MSSV:** 2A202603556  
**Nhánh chính:** AV · **Nhánh phụ:** Robot  
**Python:** 3.11 · **Commit AV trước reveal:** `9510900` · **Commit Robot trước reveal:** `e93b818`  
Các lượt chạy được ghi dưới commit `4a4051f` (AV) và `61c3f79` (Robot). Kết quả nằm trong `src/av/results/` và `src/robot/results/`.

## AV · Kết quả thí nghiệm

### A · Lag và độ tươi

Dự đoán trước thí nghiệm: timestamp cảm biến sau hiệu chỉnh sẽ giảm sai số vị trí so với thời điểm đến, nhất là khi mục tiêu chuyển động nhanh. Với v ≈ 11 m/s, lệch thời gian 0,10 s tương ứng khoảng 1,1 m dọc hướng chuyển động; số đo cũ có thể lệch cổng liên kết và bị bỏ.

Chọn trên tuning: **timestamp, lag 0,00 s**. Trung bình bốn seed eval:

| Cấu hình đã chọn | RMSE vị trí (m) | RMSE vận tốc (m/s) | NIS trung bình | HOTA | Số đo đến muộn |
|---|---:|---:|---:|---:|---:|
| Timestamp, lag 0,00 s | 0,503 | 0,416 | 1,089 | 0,733 | 0 |

Trong tuning, timestamp tại lag 0,00 s cho RMSE vị trí trung bình thấp nhất trong các ứng viên được quét. Kết quả không ủng hộ việc tự động dùng lag lớn hơn: buffer làm số đo cũ hơn và có thể tăng sai số theo điều kiện mô phỏng.

### B · Quỹ đạo và quyết định phanh

Dự đoán trước thí nghiệm: CTRV phù hợp hơn CV khi xe rẽ ổn định; đa mode giảm bỏ sót khi xe đổi làn nhưng kết quả quyết định còn phụ thuộc hiệu chuẩn xác suất và ngưỡng cảnh báo.

Tuning chọn **đa mode, p* = 0,20**. Trung bình bốn seed eval:

| Mô hình/cấu hình | ADE (m) | FDE 1 s (m) | FDE 3 s (m) | FDE 6 s (m) | Tỷ lệ miss | minFDE 6 s (m) | Brier-minFDE 6 s |
|---|---:|---:|---:|---:|---:|---:|---:|
| Đa mode, p* = 0,20 | 0,705 | 0,343 | 0,646 | 1,190 | 0,176 | 0,815 | 0,956 |

Trên eval, luật cảnh báo có trung bình 5,0 đơn vị chi phí và 4 báo giả mỗi lượt; ba trong bốn lượt có cảnh báo. ADE/FDE đánh giá độ gần quỹ đạo, còn chi phí phạt riêng bỏ sót và báo giả, nên không thể suy ra chất lượng quyết định phanh chỉ từ ADE. Xác suất ba mode là xác suất mô hình đơn giản, chưa được chứng minh hiệu chuẩn tốt trên dữ liệu ngoài mô phỏng.

### C · Chẩn đoán lỗi

Dự đoán trước: bias kéo innovation cùng chiều; độ trễ tạo residual có tương quan với đạo hàm phép đo; dropout chủ yếu được nhận ra qua khoảng trống timestamp và thời gian coast của track. Chẩn đoán được lưu lúc `12:08:02 +07:00`; reveal được thực hiện sau commit `9510900`.

| Seed eval | Ground truth sau reveal | Chẩn đoán trước reveal | Sai số onset (s) | Đúng cảm biến/loại |
|---|---|---|---:|---|
| `11884049575813435750` | Camera, latency, 11,32 s | Camera, latency, 11,45 s | 0,13 | Có |
| `4232211000983130353` | Camera, dropout, 9,12 s | Camera, dropout, 16,05 s | 6,93 | Có |
| `12698913831259665063` | Camera, latency, 10,17 s | Camera, latency, 10,25 s | 0,08 | Có |
| `3033390524325843413` | LiDAR, latency, 8,32 s | LiDAR, latency, 8,40 s | 0,08 | Có |

Với cấu hình chẩn đoán đã chọn, NIS trung bình trước/sau sửa lần lượt là 1,089/1,034. MOTA trung bình trước/sau là 0,821/0,657; trung bình sau sửa giảm do một seed dropout có MOTA sau sửa âm. Ở seed này, dù nhãn đánh giá `correct` là đúng cho phân loại cảm biến/loại lỗi, bước chọn ứng viên sửa lại áp dụng **radar bias** thay vì camera dropout; đây là giới hạn của pipeline ứng viên và là lý do kết quả tracking giảm mạnh. Ba onset latency gần thời điểm lỗi, còn dropout bị phát hiện muộn vì khoảng trống đầu tiên đủ dài chỉ xuất hiện sau thời điểm bắt đầu dropout. Coast giữ track hữu hạn và gating có thể loại số đo khác thường; cả hai không khôi phục quan sát bị mất.

## Giới hạn và tái lập · AV

1. Đây là mô phỏng FusionNight với mô hình cảm biến và vận tốc quy định; các kết quả không dự báo hiệu năng xe thật.
2. Chẩn đoán dùng innovation bỏ-một-cảm-biến cùng giả định nhiễu đã biết; lỗi đồng thời hoặc sai mô hình có thể bị nhầm với bias/latency.
3. Dropout chỉ quan sát được khi có khoảng trống timestamp đủ lớn; thời điểm báo động không đồng nhất với thời điểm bắt đầu lỗi.

Kiểm tra TODO ban đầu: `27 passed, 4 skipped`; verifier `--rerun` cuối: **60/60 mục PASS**, gồm tái lập A–C và chẩn đoán.

## Nhánh phụ · Robot

### A · Offset thời gian LiDAR

Dự đoán trước: nội suy pose tại timestamp đã trừ offset giảm ATE/NIS; sai số góc khi quay gây lệch beacon theo khoảng cách. Ví dụ với Δt = 0,10 s, v = 0,5 m/s, ω = 0,4 rad/s, r = 3 m: v·Δt = **0,05 m** và ω·Δt·r ≈ **0,12 m**.

Tuning chọn **compensated, không dùng gyro**. Trên 20 dòng eval của sweep offset: ATE trung bình 0,0228 m, NIS trung bình 2,050 (2 bậc tự do), tỉ lệ NIS trong dải 95% là 0,946, NEES trong dải là 0,812, số scan bị bỏ trung bình 0,45. Trong nhiều seed, ATE thấp hơn rõ ở cấu hình bù offset; khi offset lớn 0,20 s sai số có xu hướng tăng. Các metric được tổng hợp theo lượt chạy, nên phép tính trên là minh họa độ nhạy chứ không phải phép đo thay thế sweep.

### B · Dự đoán người đi bộ và dừng

Dự đoán trước: CTRV hợp với người đi đều, mô hình đứng yên có lợi trong đoạn dừng, và sai số tăng theo horizon. Chọn σₐ = **2,0** trên tuning. Eval tổng hợp theo mô hình và horizon:

| Mô hình | Horizon | ADE (m) | FDE (m) | Miss |
|---|---:|---:|---:|---:|
| CTRV | 1 s | 0,346 | 0,602 | 0,482 |
| CTRV | 2 s | 0,684 | 1,389 | 0,823 |
| CTRV | 3 s | 1,079 | 2,266 | 0,932 |
| CV | 1 s | 0,362 | 0,645 | 0,564 |
| CV | 2 s | 0,759 | 1,625 | 0,874 |
| CV | 3 s | 1,269 | 2,860 | 0,961 |
| Đứng yên | 1 s | 0,620 | 1,087 | 0,908 |
| Đứng yên | 2 s | 1,120 | 2,034 | 0,944 |
| Đứng yên | 3 s | 1,574 | 2,822 | 0,977 |

CTRV tốt hơn CV trong sweep này nhưng miss vẫn tăng nhanh khi dự đoán xa; kết quả phụ thuộc giả định vận tốc và không khái quát cho người đi bộ thật. Bốn seed eval, mỗi seed có 448 quan sát luật dừng:

| Luật | C (m) | Dừng sót / nguy hiểm | Dừng thừa | Thiếu track |
|---|---:|---:|---:|---:|
| Xấu nhất | 0,1 | 14 / 64 | 778 | 744 / 1.792 |
| Dự đoán | 0,1 | 18 / 64 | 760 | 744 / 1.792 |
| Xấu nhất | 1,2 | 3 / 64 | 894 | 744 / 1.792 |
| Dự đoán | 1,2 | 4 / 64 | 854 | 744 / 1.792 |

Độ phủ một phía 3σ là 0,980 (227 mẫu CV) cho người đi CV và 0,969 (821 mẫu) cho ba kiểu còn lại; cả hai thấp hơn mốc 99,87%. Dừng xấu nhất giảm dừng sót nhưng làm tăng can thiệp thừa, nhất là khi C = 1,2 m. Track thiếu chiếm 744/1.792 quan sát; chính sách mô phỏng dừng bảo thủ khi thiếu track và tính chúng vào dừng thừa nếu không có nguy hiểm.

### C · Phát hiện trôi

Dự đoán trước: CUSUM tích lũy trôi nhỏ và có thể phát hiện sớm hơn cửa sổ nhưng có nguy cơ báo giả. Tuning chọn **cửa sổ, h = 4,0**. Trên 8 tổ hợp seed/ngưỡng, cửa sổ có loss trung bình 32,51, 2 phát hiện và 4 trường hợp bị kiểm duyệt do không phát hiện; CUSUM có loss 39,36, 6 phát hiện và 1,35 báo giả/phút trung bình. CUSUM bắt được nhiều lượt hơn nhưng chịu phạt báo giả và phân loại sai.

| Seed eval | Ground truth sau reveal | Chẩn đoán (cửa sổ, h = 4) | Độ trễ / kiểm duyệt | Đúng |
|---|---|---|---:|---|
| `11884049575813435750` | Gyro drift, 22,16 s | Không phát hiện | 37,84 s, kiểm duyệt | Không |
| `4232211000983130353` | LiDAR jump, 21,70 s | LiDAR jump, 21,75 s | 0,057 s | Có |
| `12698913831259665063` | Gyro drift, 23,33 s | Không phát hiện | 36,67 s, kiểm duyệt | Không |
| `3033390524325843413` | Gyro drift, 30,11 s | Không phát hiện | 29,89 s, kiểm duyệt | Không |

Chỉ phát hiện được LiDAR jump trong eval; ba lượt gyro drift không báo động. Điều này cho thấy CUSUM không tự động thắng: ngưỡng và đặc trưng residual hiện tại chưa đủ cho drift ramp yếu.

### Giới hạn và tái lập · Robot

1. Kết quả đến từ world NumPy 2D có pose, beacon và nhiễu đã mô hình hóa; không phải chứng nhận an toàn robot.
2. Bù offset phụ thuộc beacon nhìn thấy và mô hình EKF; khi hình học beacon kém hoặc chuyển động ít, offset khó nhận dạng.
3. Độ phủ 3σ dưới 99,87% và tỉ lệ thiếu track cao cho thấy covariance/tracking chưa đủ tin cậy để dùng làm ngưỡng an toàn thực tế.

Kiểm tra Robot sau khi sửa bonus: `56 passed, 1 skipped`. Verifier xác nhận trình tự, fingerprint, CSV, reveal và commit chẩn đoán; ba cảnh báo hiệu năng còn lại là HOTA 0,19333 < 0,204, diagnosis accuracy 0,25 < 0,4 và detection delay 37,84 s > 19,48 s. Lượt `--rerun cuối hoàn tất với 53/53 mục PASS, gồm tái lập A–C trong dung sai 0,0001. Còn ba cảnh báo hiệu năng nêu trên. Cả hai nhánh lưu JSON/CSV, nhật ký, dự đoán trước thí nghiệm và chẩn đoán trước reveal.
