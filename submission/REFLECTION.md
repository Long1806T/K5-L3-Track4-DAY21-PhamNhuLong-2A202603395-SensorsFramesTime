# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude (Claude Code) | Viết phần lớn mã các TODO trong `starter/` (CP1–CP5), tìm và sửa 4 lỗi cài sẵn B1–B4, chạy `run.py all`, `evaluate.py` và test; điền các mục số liệu của báo cáo từ `results/` | Không có test nào fail sau khi AI viết mã. Có một vấn đề về quy trình: AI sửa B1–B4 trước khi chạy test, nên chưa có thông báo lỗi "trước khi sửa" cho mục 5. Thông báo ở mục 5 được lấy lại bằng cách tạm đưa từng lỗi trở lại rồi chạy test |

Các dự đoán ở mục 1 của báo cáo là câu trả lời của tôi, không phải của AI. Một kết quả đã kiểm chứng: số trong báo cáo được lấy trực tiếp từ các tệp JSON trong `results/`. Sau khi push, repo được clone lại và hash của các tệp bằng chứng được so với `results/run_status.json`: các hash đều khớp. Trên dữ liệu công khai, `evaluate.py` cho 70/70 với sai số P1: Δθ = −0,004°, Δd = +0,07 cm, Δτ = 0,0 ms.

## Việc tốn nhiều thời gian nhất

Cài môi trường. Trên Windows, `run.py` bị lỗi `UnicodeEncodeError` (bảng mã cp1252) khi in tiếng Việt, nên `gen-data` và `preflight` dừng giữa chừng. Đặt `PYTHONIOENCODING=utf-8` thì các lệnh chạy bình thường.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra odometry có bị trượt không. Lab coi odometry là pose chuẩn, nhưng cả việc tìm τ lẫn deskew đều dựa vào pose nội suy từ odometry. Nếu bánh xe trượt thì sai số pose sẽ lẫn vào τ và làm deskew sai.
