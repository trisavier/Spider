# Spider Robot v2 - Hand Gesture Control System

## Giới thiệu (Overview)
Dự án **Spider Robot v2** là một hệ thống điều khiển robot nhện (spider robot) dựa trên Arduino, cho phép tương tác và điều khiển robot thông qua nhận diện cử chỉ tay (Hand Gesture Control). Hệ thống sử dụng thị giác máy tính (Computer Vision) với ngôn ngữ Python kết hợp các thuật toán chống nhiễu mạnh mẽ để đọc cử chỉ một cách ổn định theo thời gian thực và chuyển đổi chúng thành các lệnh điều khiển gửi qua cổng Serial.

## Tính năng nổi bật (Features)
- **Nhận diện cử chỉ tay:** Sử dụng MediaPipe và OpenCV để nhận diện vùng tay, phát hiện và đếm số ngón tay với độ chính xác cao.
- **Chống nhiễu cực mạnh (Ultra Anti-Noise):** 
  - Khung quan sát lớn (Buffer size: 10 frames).
  - Yêu cầu độ tin cậy (Confidence) tối thiểu 80%.
  - Tích hợp bộ đếm độ trễ và khả năng phát hiện dao động giúp robot không bị "giật" lệnh hoặc gửi sai lệnh khi tay người dùng bị rung lắc.
- **Giao diện trực quan:** Hiển thị trực tiếp trên khung hình camera số lượng ngón tay, trạng thái ổn định/dao động, chỉ số FPS, cùng với trạng thái lệnh chờ.
- **Ánh xạ lệnh tự động (Gesture to Command):**
  - **0 ngón:** Ngồi xuống (SIT)
  - **1 ngón:** Đứng lên (STAND)
  - **2 ngón:** Xoay phải (TURN_RIGHT)
  - **3 ngón:** Xoay trái (TURN_LEFT)
  - **4 ngón:** Đi tới (FORWARD)
  - **5 ngón:** Đi lui (BACKWARD)

## Cấu trúc thư mục (Project Structure)
- `run_v2.py`: Script Python thực hiện nhận diện hình ảnh, xử lý ngón tay qua MediaPipe và gửi lệnh tới Arduino thông qua cổng Serial.
- `Spider_robot_v2/`: Chứa mã nguồn Arduino (`Spider_robot_v2.ino`) để cấu hình và điều khiển các động cơ servo của robot nhện dựa trên các lệnh gửi tới.
- `Dieu_khien/`: Thư mục bổ sung chứa các cấu hình hoặc phiên bản code liên quan tới giao thức điều khiển khác.

## Yêu cầu cài đặt (Prerequisites)
- Python 3.x
- Thư viện Python:
  ```bash
  pip install opencv-python mediapipe pyserial
  ```
- Arduino IDE (để nạp code `.ino` cho phần cứng).

## Cách sử dụng (Usage)
1. Kết nối Arduino (Robot) với máy tính qua cáp USB và kiểm tra số cổng COM.
2. Nạp code `Spider_robot_v2.ino` vào Arduino thông qua Arduino IDE.
3. Thay đổi hằng số `SERIAL_PORT` trong file `run_v2.py` tương ứng với cổng COM của Arduino.
4. Chạy file nhận diện cử chỉ:
   ```bash
   python run_v2.py
   ```
5. Đưa tay lên trước webcam, để tay cách camera ở khoảng cách phù hợp và thực hiện các cử chỉ. Chương trình hỗ trợ cả chế độ Demo (không yêu cầu kết nối với Arduino) khi không tìm thấy cổng.
