# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

Ghi chú: Codex hỗ trợ toàn bộ triển khai và báo cáo. Sáu dự đoán được AI hỗ trợ lập trước khi viết mã, sau khi đọc tài liệu đề, không phải dự đoán độc lập của học viên. MSHV lấy theo tên fork: **2A202603728**.

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai extrinsics LiDAR-camera do góc hoặc vị trí lắp đặt. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp không đồng bộ khiến pose áp dụng sai thời điểm đo. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến tỷ lệ nghịch độ sâu; lệch xoay gần như không đổi theo độ sâu. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian tạo độ dịch xấp xỉ vận tốc nhân độ trễ. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 quay tại chỗ vì hướng nhìn đổi nhanh nên phép đo nhạy với thời gian. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder trong mô phỏng này: IMU tích lũy bias, giữ GNSS cuối không theo chuyển động. |

## 2. Cảm biến (CP1)

Nguồn: `results/cp1_sensors.json`. Khoảng mất mẫu dưới đây là thời gian giữa hai mẫu còn lại, bao gồm một chu kỳ lấy mẫu bình thường.

| Luồng | Tần số (Hz) | Khoảng mất mẫu (bắt đầu, độ dài giây) | Độ cũ p95 khi có ảnh (ms) |
|---|---:|---|---:|
| camera | 29,9994 | (3,240352; 0,066415), (10,540005; 0,066830) | — |
| LiDAR | 10,0000 | Không | 82,564 |
| odom | 100,0000 | Không | 9,8405 |
| GNSS | 10,0000 | (11,95; 3,10) | 2051,988 |

Camera mất hai khung; GNSS ngừng cung cấp mẫu trong cửa sổ 12–15 s. IMU đạt 200 Hz. Độ cũ LiDAR ở đây tính theo timestamp log, chưa phải tuổi vật lý đã hiệu chỉnh τ.

Sau 30 s mất GNSS, sai số IMU là **19,0696 m**, encoder **0,6632 m**, giữ mẫu GNSS cuối **45 m**. Trung bình IMU và encoder còn sai **9,8664 m**: lấy trung bình tùy ý không bảo đảm tốt hơn nguồn tốt nhất. Encoder tốt nhất trong thí nghiệm này.

Bias gia tốc b tạo sai số vận tốc bt và vị trí b·t²/2. Vì vậy tăng thời gian gấp đôi làm sai số vị trí gấp bốn khi bias không đổi. Gyro có bias ước lượng −0,00976029 rad/s ở S0; ngoại suy 60 s cho trôi yaw −33,5534°. Hình: ![Trôi IMU](../results/fig_cp1_drift.png)

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử phân biệt | Số đo trên log | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên vẫn lệch, RMS 17,1966 px | Sai góc và vị trí lắp LiDAR | Fit du = a + b/Z tại S0; so cọc gần/xa | θ = 1,001128°; d = 4,504091 cm; RMS sau 0,073505 px | Sửa extrinsics, giữ T_B_C theo quy ước đề | T_B_L trong calib, xuất `results/calib_corrected.json` |
| Khi chạy lệch thêm theo vận tốc | Timestamp LiDAR trễ | So độ dịch S1/S2 và cost theo τ ở S0/S3 | τ = 78,25 ms; dx trước bù 0,117255/0,059633 m, tỷ số 1,9663 | Trừ τ khỏi scan_stamp, cộng t_rel và nội suy pose | Driver gắn thời điểm đo; bước ghép thời gian và biến đổi trong pipeline |

Ở S0, cọc gần Z = 5,6793 m lệch 21,5470 px; cọc xa Z = 34,7007 m lệch 15,0481 px. Fit có a = 13,9519 px và b = 42,9127 px·m: có cả thành phần không đổi lẫn thành phần 1/Z, phù hợp `kind=both`. Fit ban đầu chỉ gần đúng (d ≈ 5,3641 cm); quét lưới trên hình học đầy đủ tinh chỉnh xuống 4,5041 cm.

S1 đạt 1,500454 m/s, S2 đạt 0,749775 m/s. Với τ=0, ước lượng từ dx/v lần lượt là 78,1461 và 79,5344 ms. Sau bù τ, dx còn 0,000587 và 0,001109 m. Tỷ số của hai số rất nhỏ sau bù không còn là phép thử tỷ lệ vận tốc đáng tin.

RMS S1 giảm 7,7078 → 0,9530 px; S2 giảm 1,0936 → 0,9262 px; S3 giảm 128,7093 → 1,1205 px. Nguồn: `cp4_extrinsics.json`, `cp5_time.json`.

![Lệch theo độ sâu](../results/fig_cp4_du_vs_Z.png)

![Cost thời gian](../results/fig_cp5_cost.png)

## 4. Đo được và không đo được

1. Quan sát liên cảm biến ràng buộc T_C_L = inv(T_B_C) @ T_B_L. Cùng thay đổi hệ body tham chiếu ở hai extrinsics vẫn cho cùng phép biến đổi tương đối. Không có ràng buộc độc lập thì không quy trách nhiệm riêng cho từng cảm biến; đề giữ T_B_C và chỉ sửa T_B_L.
2. `curves.S0` có RMS 0,8394–0,9723 px trên toàn lưới, gần phẳng so với S3 (1,1783–301,3010 px). S0 lý tưởng không nhạy τ; độ biến thiên nhỏ thực tế còn do cặp ở biên đoạn chuyển động, nhiễu và nội suy. S2 có khoảng 0,9185–1,6165 px, đáy thoải vì chạy chậm; S1 0,9513–21,1418 px nhạy hơn; S3 quay nhanh cho đáy rõ nhất. Đường S0 dùng 804 cặp có pose hợp lệ trên toàn lưới và không tham gia chọn τ. Các khoảng trên là min/max của lưới thô, khác giá trị tại nghiệm quét mịn.
3. Log đứng yên có cọc ở nhiều độ sâu giúp tìm hiệu chuẩn tương đối trong mô hình θ,d, nhưng không xác định τ. Sau va chạm cần thu đoạn đứng yên có cọc gần/xa, chạy thẳng ít nhất hai tốc độ và quay có odom bao phủ thời gian đo. Kiểm lại RMS tái chiếu, tỷ lệ dx/v, cost theo τ và độ thẳng tường; không chỉ xem một ảnh đẹp.
4. Calib ban đầu cho τ = **61,75 ms**; calib đã sửa cho **78,25 ms**, chênh ban đầu trừ đã sửa = **−16,50 ms**. Sai số hình học bị phép tối ưu thời gian hấp thụ một phần khi robot chuyển động. Vì thế cần hiệu chỉnh hình học ở S0 trước khi tìm τ. S0 vẫn không tạo thông tin độc lập về τ.

## 5. Bốn lỗi cài sẵn

Các triệu chứng dưới đây đã được quan sát bằng test trước khi sửa.

| Lỗi | Triệu chứng test | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | Pixel (720,400) cho (0,45; −0,30), kỳ vọng (0,1; 0,05) | Đảo cx và cy | Lấy cx=K[0,2], cy=K[1,2] |
| B2 `frames.chain` | Tịnh tiến chuỗi cho (1,2), kỳ vọng (−1,0) trong ví dụ quay 90° | Nhân thêm ma trận về bên trái, đảo thứ tự | Dùng out = out @ T |
| B3 `frames.R_B_from_C` | (1;0,5;10) thành (10;+1;−0,5), kỳ vọng (10;−1;−0,5) | Sai dấu trục y body | Hàng y là (−1,0,0) |
| B4 `timing.camera_time` | Trả (1,03;2,03), kỳ vọng (1;2); τ lệch khoảng 30 ms trong test | Dùng thời điểm nhận thay thời điểm đo | Trả cam[t_meas] |

Ảnh vuông với cx=cy che giấu B1 vì hoán đổi hai giá trị bằng nhau không đổi kết quả; chỉ ảnh vuông mà cx khác cy vẫn có thể phát hiện lỗi.

## 6. Đối chiếu dự đoán

1. Phù hợp: S0 có cả θ và d khác không, sửa extrinsics giảm RMS 17,1966 → 0,0735 px.
2. Phù hợp: bù τ=78,25 ms giảm độ dịch S1 từ 0,117255 m xuống 0,000587 m.
3. Phù hợp với mô hình gần đúng: fit a=13,9519 px, b=42,9127 px·m; cọc gần lệch nhiều hơn xa. Cần quét lưới vì tuyến tính hóa chưa mô tả đầy đủ hình học.
4. Phù hợp: tốc độ S1 gần gấp đôi S2, độ dịch trước bù có tỷ số 1,9663.
5. Phù hợp: S3 thay đổi cost mạnh hơn S0 và S2, RMS giảm 128,7093 → 1,1205 px sau bù.
6. Phù hợp trong log này: encoder sai 0,6632 m, nhỏ hơn IMU 19,0696 m và giữ GNSS 45 m. Không suy rộng cho trường hợp bánh trượt.

## 7. Deskew

Trên 32 vòng quét S3, trung vị RMS khoảng cách tường trước/sau là **0,140148 / 0,016776 m**, tức **14,0148 / 1,6776 cm**, giảm khoảng 88,0%, đạt ngưỡng 3 cm. Nguồn: `results/cp5_deskew.json`.

Deskew biến đổi từng điểm đo tại t0+t_rel về body tại t0 nhờ pose nội suy, bù méo trong một vòng quét do robot chuyển động. Nó không tự sửa extrinsics, τ sai, odometry sai, vật thể chuyển động hoặc dữ liệu mất; các nguồn đó cần xử lý riêng.

![Deskew tường](../results/fig_cp5_deskew.png)

## 8. Giới hạn

Log dùng cọc và tường tĩnh đã phân đoạn, odometry coi là chuẩn, camera không méo và mô hình lắp đặt chỉ có yaw cùng dịch ngang. Robot thật còn sai ghép cặp, vật thể chuyển động, bánh trượt, odom trôi, sai tiêu cự, méo ảnh, rung, rolling shutter và độ trễ thay đổi. Vì thế residual nhỏ trên mô phỏng không chứng minh hệ thật đã đúng mọi bậc tự do. Cần dữ liệu độc lập, chuyển động đủ đa dạng, đo đồng bộ phần cứng và kiểm residual theo khoảng cách, tốc độ và thời gian.

Trong triển khai này, inv_T dùng [Rᵀ,−Rᵀt], không gọi np.linalg.inv. Yaw được unwrap trước nội suy và truy vấn ngoài odom bị từ chối. Hiệu chuẩn dùng lưới thô rồi mịn theo đề, không dùng đáp án fixture hay hard-code tham số log.
