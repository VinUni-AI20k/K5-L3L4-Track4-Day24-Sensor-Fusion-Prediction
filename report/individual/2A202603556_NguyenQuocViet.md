# Báo cáo Day 24 · Hợp nhất cảm biến và dự đoán chuyển động

**Học viên:** Nguyễn Quốc Việt · **MSSV:** 2A202603556  
**Nhánh chính:** AV · **Nhánh phụ:** Robot  
**Python:** 3.11 · **Commit lời giải và chẩn đoán trước reveal:** `9510900`  
**Commit chạy được ghi trong nhật ký:** `4a4051f` · Kết quả nằm trong `src/av/results/` và `src/robot/results/`.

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

Kiểm tra TODO: `27 passed, 4 skipped` (bonus chưa làm và một kiểm tra nguồn ngoài không cấu hình). Verifier cuối sẽ được ghi sau khi hoàn tất cả hai nhánh.

## Nhánh phụ · Robot

Phần này sẽ được điền cùng các bảng A–C, đánh giá verifier và kết quả tái lập sau khi runner Robot hoàn tất.
