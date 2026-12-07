# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách phát hiện |
|---|---|---|
| OpenAI Codex | Đọc đề, hỗ trợ sáu dự đoán, triển khai 21 TODO, chẩn đoán và sửa B1–B4, chạy kiểm tra, tổng hợp số đo và soạn báo cáo | Lần chạy CLI đầu chưa đặt PYTHONIOENCODING nên Windows báo UnicodeEncodeError; sửa bằng biến môi trường UTF-8. Các test trước sửa cho thấy B1–B4 và tác động dây chuyền, không coi các hàm cho sẵn là đúng. |

Toàn bộ mã và báo cáo được AI hỗ trợ tạo theo yêu cầu học viên; không khai báo đây là bài làm độc lập không dùng AI. Dự đoán được lập sau khi AI đã đọc tài liệu đề nên không đại diện cho hiểu biết ban đầu độc lập của học viên. Không mở nội dung tests/fixtures để lấy đáp án; bộ test và evaluate tự đọc fixture khi thực thi theo CLI đề bài.

## Kết quả đã kiểm chứng

Codex thực thi kiểm tra: 51 test công khai qua; run.py all báo CP1–CP5 đạt. Đối chiếu JSON cho thấy RMS tái chiếu 17,1966 → 0,0735 px; τ=78,25 ms; độ dịch S1/S2 trước bù có tỷ số 1,9663 gần tỷ số tốc độ 2; RMS tường sau deskew 1,6776 cm. Đây là kiểm chứng do công cụ thực hiện, không phải khẳng định học viên đã tự chạy hoặc hiểu toàn bộ kết quả.

Học viên cần tự kiểm chứng bằng cách chạy lại các lệnh, đối chiếu hình và giải thích một hàm cùng một dòng bảng chẩn đoán trước vấn đáp. Điểm công khai không bảo đảm điểm test ẩn và điểm giảng viên.

## Việc tốn nhiều thời gian nhất

Trong quá trình công cụ thực hiện: chuẩn bị môi trường đúng bản ghim và kiểm tra chuỗi biến đổi tại hai thời điểm. Đảo thứ tự ma trận hoặc dùng t_recv thay t_meas có thể tạo sai lệch nhìn giống lỗi hiệu chuẩn.

## Một điều cần kiểm tra ngay khi làm với robot thật

Kiểm timestamp là thời điểm đo hay lúc driver nhận dữ liệu, đơn vị thời gian và clock domain; sau đó thu log đứng yên và quay để tách sai extrinsics khỏi độ trễ. Không cộng bù thời gian vào calib để làm đẹp một đoạn dữ liệu.
