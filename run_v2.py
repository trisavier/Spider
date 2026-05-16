"""
HAND GESTURE ROBOT CONTROL - CHỐNG NHIỄU CỰC MẠNH
Nhận diện cử chỉ tay với khả năng chống nhiễu vượt trội
"""

import cv2
import mediapipe as mp
import serial
import time
import sys
import math
from collections import deque, Counter

# ========== CẤU HÌNH ==========
SERIAL_PORT = 'COM4'  
BAUD_RATE = 115200
SEND_INTERVAL = 0.2

# CHỐNG NHIỄU CỰC MẠNH
STABLE_FRAMES = 10  # TĂNG LÊN 10 frames (quan trọng!)
MIN_CONFIDENCE = 0.80  # Cần 80% giống nhau
CHANGE_DELAY = 0.5  # BẮT BUỘC đợi 0.5s giữa các lần đổi lệnh

# Ngưỡng cân bằng
FINGER_THRESHOLD = 0.08
THUMB_THRESHOLD = 0.08
IGNORE_THUMB = False

CONTINUOUS_MODE = True
CAMERA_FPS = 60

# ==== CHỐNG NHIỄU POSTURE ====
POSTURE_HOLD_SEC = 1.2  # TĂNG lên 1.2s
MOVE_GRACE_SEC = 0.8    # TĂNG lên 0.8s

# ========== KHỞI TẠO MEDIAPIPE ==========
mp_hands = mp.solutions.hands
mp_drawing = mp.solutions.drawing_utils
hands = mp_hands.Hands(
    static_image_mode=False,
    max_num_hands=2,
    min_detection_confidence=0.7,
    min_tracking_confidence=0.7
)

# ========== KẾT NỐI SERIAL ==========
def connect_serial(port, baudrate):
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        time.sleep(2)
        print(f"Ket noi thanh cong: {port}")
        return ser
    except serial.SerialException as e:
        print(f"Khong the ket noi voi {port}")
        print(f"Loi: {e}")
        print("\nGoi y:")
        print("  - Kiem tra Arduino da duoc cam chua")
        print("  - Kiem tra dung cong COM chua")
        print("  - Dong Arduino IDE Serial Monitor")
        return None
    except Exception as e:
        print(f"Loi khong xac dinh: {e}")
        return None

ser = connect_serial(SERIAL_PORT, BAUD_RATE)
if ser is None:
    print("\n>>> CHE DO DEMO - Khong gui lenh toi Arduino")
    DEMO_MODE = True
else:
    DEMO_MODE = False

# ========== KHỞI TẠO CAMERA ==========
cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

if not cap.isOpened():
    print("Loi: Khong mo duoc camera")
    if not DEMO_MODE:
        ser.close()
    sys.exit(1)

print("Camera da san sang")

# ========== HÀM HỖ TRỢ ==========
def get_hand_distance(hand_landmarks):
    """Tính khoảng cách tay đến camera"""
    landmarks = hand_landmarks.landmark
    wrist = landmarks[0]
    middle_mcp = landmarks[9]
    
    distance = ((wrist.x - middle_mcp.x)**2 + (wrist.y - middle_mcp.y)**2)**0.5
    return distance

# ========== HÀM ĐẾM NGÓN TAY CÂN BẰNG ==========
def count_fingers_balanced(hand_landmarks, base_threshold=0.08):
    """
    Đếm ngón tay CÂN BẰNG - Không quá khắt khe, không quá nhạy
    """
    lm = hand_landmarks.landmark
    
    # Xác định tay trái/phải
    wrist = lm[0]
    thumb_tip = lm[4]
    is_right = thumb_tip.x < wrist.x
    
    fingers = []
    states = {}
    
    # ========== NGÓN CÁI ==========
    thumb_tip = lm[4]
    thumb_ip = lm[3]
    thumb_mcp = lm[2]
    
    # Kiểm tra khoảng cách ngang
    if is_right:
        thumb_extended = (thumb_mcp.x - thumb_tip.x) > 0.07
    else:
        thumb_extended = (thumb_tip.x - thumb_mcp.x) > 0.07
    
    # Kiểm tra không bị cuộn xuống
    thumb_vertical = thumb_tip.y < thumb_ip.y + 0.02
    
    thumb_up = thumb_extended and thumb_vertical
    
    fingers.append(1 if thumb_up else 0)
    states['C'] = '✓' if thumb_up else '✗'
    
    # ========== 4 NGÓN CÒN LẠI ==========
    finger_names = ['T', 'G', 'A', 'U']
    tip_ids = [8, 12, 16, 20]
    pip_ids = [6, 10, 14, 18]
    mcp_ids = [5, 9, 13, 17]
    
    hand_dist = get_hand_distance(hand_landmarks)
    
    for name, tip_id, pip_id, mcp_id in zip(finger_names, tip_ids, pip_ids, mcp_ids):
        tip = lm[tip_id]
        pip = lm[pip_id]
        mcp = lm[mcp_id]
        
        # Điều chỉnh ngưỡng theo khoảng cách
        if hand_dist > 0.25:
            threshold = base_threshold * 0.75
        elif hand_dist < 0.20:
            threshold = base_threshold * 1.15
        else:
            threshold = base_threshold
        
        # Kiểm tra 2 điều kiện
        cond1 = (pip.y - tip.y) > threshold  # Tip cao hơn pip
        cond2 = pip.y < mcp.y + 0.01  # Pip không quá thấp
        
        is_up = cond1 and cond2
        
        fingers.append(1 if is_up else 0)
        states[name] = '✓' if is_up else '✗'
    
    total = sum(fingers)
    return total, states

# ========== BỘ LỌC CHỐNG NHIỄU CỰC MẠNH ==========
class UltraAntiNoiseFilter:
    """
    Bộ lọc chống nhiễu CỰC MẠNH
    - Buffer lớn hơn
    - Yêu cầu confidence cao
    - BẮT BUỘC có delay giữa các lần thay đổi
    - Bỏ qua các dao động nhỏ
    """
    def __init__(self, size=10, min_confidence=0.80, change_delay=0.5):
        self.buffer = deque(maxlen=size)
        self.min_confidence = min_confidence
        self.change_delay = change_delay
        
        self.last_stable = -1
        self.last_change_time = 0
        self.pending_value = None
        self.pending_since = 0
        
        # Lưu lịch sử để phát hiện dao động
        self.history = deque(maxlen=20)
        
    def add(self, value):
        self.buffer.append(value)
        self.history.append(value)
        
    def is_oscillating(self):
        """Kiểm tra có đang dao động không"""
        if len(self.history) < 10:
            return False
        
        recent = list(self.history)[-10:]
        unique_count = len(set(recent))
        
        # Nếu có quá nhiều giá trị khác nhau trong 10 frame gần nhất
        # => đang dao động
        return unique_count >= 4
        
    def get(self):
        now = time.time()
        
        # Chưa đủ dữ liệu
        if len(self.buffer) < self.buffer.maxlen:
            return self.last_stable
        
        # Đếm tần suất
        counter = Counter(self.buffer)
        most_common_value, most_common_count = counter.most_common(1)[0]
        
        confidence = most_common_count / len(self.buffer)
        
        # PHÁT HIỆN DAO ĐỘNG
        if self.is_oscillating():
            # Đang dao động => GIỮ NGUYÊN giá trị cũ
            return self.last_stable
        
        # Nếu confidence không đủ
        if confidence < self.min_confidence:
            # Nhưng nếu giá trị này xuất hiện > 60% thì xem xét
            if confidence >= 0.60:
                # Nếu chưa có pending hoặc pending khác
                if self.pending_value != most_common_value:
                    self.pending_value = most_common_value
                    self.pending_since = now
                
                # Nếu đã pending đủ lâu (0.3s) => chấp nhận
                elif (now - self.pending_since) >= 0.3:
                    if most_common_value != self.last_stable:
                        if (now - self.last_change_time) >= self.change_delay:
                            self.last_stable = most_common_value
                            self.last_change_time = now
                            self.pending_value = None
                            return most_common_value
            
            return self.last_stable
        
        # Confidence đủ cao
        if most_common_value != self.last_stable:
            # BẮT BUỘC có delay giữa các lần thay đổi
            if (now - self.last_change_time) < self.change_delay:
                return self.last_stable
            
            self.last_stable = most_common_value
            self.last_change_time = now
            self.pending_value = None
            return most_common_value
        else:
            # Giá trị giống cũ => trả về luôn
            return most_common_value
    
    def reset(self):
        self.buffer.clear()
        self.history.clear()
        self.pending_value = None
        self.last_change_time = time.time()

# ========== ÁNH XẠ CỬ CHỈ ==========
def gesture_to_command(finger_count):
    """Ánh xạ số ngón tay sang lệnh"""
    commands = {
        0: ("SIT", "Ngoi xuong", (0, 0, 255)),
        1: ("STAND", "Dung len", (0, 255, 0)),
        2: ("TURN_RIGHT", "Xoay phai", (0, 255, 255)),
        3: ("TURN_LEFT", "Xoay trai", (255, 255, 0)),
        4: ("FORWARD", "Di toi", (255, 165, 0)),
        5: ("BACKWARD", "Di lui", (255, 0, 255))
    }
    return commands.get(finger_count, ("UNKNOWN", "Khong xac dinh", (128, 128, 128)))

# ========== GỬI LỆNH ==========
def send_command(command):
    """Gửi lệnh tới Arduino"""
    if DEMO_MODE:
        return True
    try:
        ser.write(f"{command}\n".encode())
        ser.flush()
        return True
    except Exception as e:
        print(f"Loi gui Serial: {e}")
        return False

# ========== ĐỌC PHẢN HỒI ==========
def read_arduino_response():
    """Đọc phản hồi từ Arduino"""
    if DEMO_MODE:
        return
    if ser.in_waiting > 0:
        try:
            response = ser.readline().decode('utf-8').strip()
            if response:
                print(f"   Arduino: {response}")
        except:
            pass

# ========== KHỞI TẠO ==========
stabilizer = UltraAntiNoiseFilter(
    size=STABLE_FRAMES, 
    min_confidence=MIN_CONFIDENCE,
    change_delay=CHANGE_DELAY
)

last_sent = -1
last_time = 0
command_history = deque(maxlen=5)
current_stable_gesture = -1

posture_candidate = None
posture_since = 0.0
last_move_time = 0.0

# ========== IN HƯỚNG DẪN ==========
print("\n" + "="*70)
print("    ROBOT CONTROL - CHỐNG NHIỄU CỰC MẠNH (ANTI-OSCILLATION)")
print("="*70)
print("|  Cử chỉ  |        Lệnh        |      Mô tả        |")
print("|----------|--------------------|-------------------|")
print("| 0 ngón   | SIT                | Ngồi xuống        |")
print("| 1 ngón   | STAND              | Đứng lên          |")
print("| 2 ngón   | TURN_RIGHT         | Xoay phải         |")
print("| 3 ngón   | TURN_LEFT          | Xoay trái         |")
print("| 4 ngón   | FORWARD            | Đi tới            |")
print("| 5 ngón   | BACKWARD           | Đi lui            |")
print("="*70)
print("CHỐNG NHIỄU:")
print("  ✓ Buffer: 10 frames (quan sát lâu hơn)")
print("  ✓ Confidence: 80% (chắc chắn hơn)")
print("  ✓ Change Delay: 0.5s (bắt buộc đợi giữa các lần đổi)")
print("  ✓ Phát hiện dao động: Tự động bỏ qua khi tay rung")
print("  ✓ Pending system: Xác nhận trước khi đổi lệnh")
print("="*70)
print("LƯU Ý:")
print("  - GIỮ CỬ CHỈ ỔN ĐỊNH ÍT NHẤT 1 GIÂY")
print("  - Hệ thống sẽ BỎ QUA các dao động nhỏ tự động")
print("  - Nếu thấy [DAO ĐỘNG!] => giữ tay yên hơn")
print("="*70)
print("PHÍM TẮT:")
print("  q = Thoát | r = Reset | d = Debug")
print("  + = Tăng ngưỡng | - = Giảm ngưỡng")
print("  c = Chế độ liên tục/1 lần")
print("  b = Tăng buffer | n = Giảm buffer")
print("="*70 + "\n")

# ========== VÒNG LẶP CHÍNH ==========
try:
    frame_count = 0
    fps_time = time.time()
    fps = 0
    
    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            print("Khong the doc frame tu camera")
            break
        
        frame_count += 1
        now = time.time()
        
        # Tính FPS
        if frame_count % 30 == 0:
            fps = 30 / (now - fps_time)
            fps_time = now
        
        # Lật ảnh
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        
        # Xử lý nhận diện
        results = hands.process(rgb)
        
        raw_count = 0
        states = {}
        hand_ok = False
        
        if results.multi_hand_landmarks:
            hand_ok = True
            
            # Chọn tay gần camera nhất
            best_lm = None
            best_dist = -1
            
            for hand_lm in results.multi_hand_landmarks:
                d = get_hand_distance(hand_lm)
                if d > best_dist:
                    best_dist = d
                    best_lm = hand_lm
            
            hand_lm = best_lm
            
            # Vẽ landmarks
            mp_drawing.draw_landmarks(
                frame, hand_lm, mp_hands.HAND_CONNECTIONS,
                mp_drawing.DrawingSpec(color=(0,255,0), thickness=2, circle_radius=4),
                mp_drawing.DrawingSpec(color=(255,0,0), thickness=2)
            )
            
            # Đếm ngón tay
            raw_count, states = count_fingers_balanced(hand_lm, FINGER_THRESHOLD)
        
        # Ổn định với bộ lọc chống nhiễu cực mạnh
        if hand_ok:
            stabilizer.add(raw_count)
            stable_count = stabilizer.get()
        else:
            stabilizer.reset()
            stable_count = stabilizer.last_stable if stabilizer.last_stable >= 0 else -1
        
        # Phát hiện dao động
        is_oscillating = stabilizer.is_oscillating()
        
        # Lấy lệnh
        display = stable_count if stable_count >= 0 else raw_count
        cmd_name, cmd_desc, cmd_color = gesture_to_command(display)
        
        # ===== VẼ GIAO DIỆN =====
        panel_height = 240
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (640, panel_height), (0, 0, 0), -1)
        cv2.addWeighted(overlay, 0.65, frame, 0.35, 0, frame)
        
        # Số ngón + trạng thái
        if stable_count >= 0:
            if is_oscillating:
                text = f'Fingers: {stable_count} [DAO DONG!]'
                color = (0, 165, 255)
            else:
                text = f'Fingers: {stable_count} [ON DINH]'
                color = (0, 255, 0)
        else:
            text = f'Fingers: {raw_count} [CHO...]'
            color = (255, 255, 0)
        
        cv2.putText(frame, text, (20, 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 2)
        
        # Hiển thị buffer và confidence
        if len(stabilizer.buffer) > 0:
            buf_list = list(stabilizer.buffer)
            counter = Counter(buf_list)
            
            # Buffer visual
            buf_text = f'Buffer: {buf_list}'
            cv2.putText(frame, buf_text, (20, 70), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
            
            # Confidence
            if len(buf_list) == stabilizer.buffer.maxlen:
                most_common = counter.most_common(1)[0]
                conf = most_common[1] / len(buf_list) * 100
                conf_text = f'Confidence: {conf:.0f}%'
                conf_color = (0, 255, 0) if conf >= 80 else (255, 255, 0)
                cv2.putText(frame, conf_text, (20, 95), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, conf_color, 1)
                
                # Pending status
                if stabilizer.pending_value is not None:
                    pending_time = now - stabilizer.pending_since
                    pending_text = f'Pending: {stabilizer.pending_value} ({pending_time:.1f}s)'
                    cv2.putText(frame, pending_text, (20, 115), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 200, 0), 1)
        
        # Chi tiết từng ngón
        if states:
            c = states.get('C', '?')
            t = states.get('T', '?')
            g = states.get('G', '?')
            a = states.get('A', '?')
            u = states.get('U', '?')
            
            detail = f"[{c}] [{t}] [{g}] [{a}] [{u}]"
            cv2.putText(frame, detail, (20, 140), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(frame, " C   T   G   A   U", (20, 160), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)
        
        # Hiển thị lệnh
        cv2.putText(frame, f'Command: {cmd_name}', (20, 190), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, cmd_color, 2)
        cv2.putText(frame, cmd_desc, (20, 215), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
        
        # Trạng thái bên phải
        hand_color = (0, 255, 0) if hand_ok else (0, 0, 255)
        hand_text = "HAND" if hand_ok else "NO HAND"
        cv2.circle(frame, (600, 30), 15, hand_color, -1)
        cv2.putText(frame, hand_text, (530, 55), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, hand_color, 2)
        
        # Cảnh báo dao động
        if is_oscillating:
            cv2.putText(frame, "! DAO DONG - GIU YEN TAY", (350, 85), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)
        
        # Time since last change
        time_since_change = now - stabilizer.last_change_time
        cv2.putText(frame, f'Last change: {time_since_change:.1f}s ago', 
                    (350, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1)
        
        # Cấu hình
        config_text = f'Buf:{STABLE_FRAMES} Conf:{MIN_CONFIDENCE*100:.0f}% Delay:{CHANGE_DELAY}s'
        cv2.putText(frame, config_text, (350, 135), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)
        
        cv2.putText(frame, f'FPS:{fps:.1f}', (350, 155), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)
        
        # ===== GỬI LỆNH - CHẾ ĐỘ LIÊN TỤC =====
        if CONTINUOUS_MODE:
            if hand_ok and stable_count >= 0 and not is_oscillating:
                moving = (current_stable_gesture >= 2)
                
                if stable_count >= 2:  # Di chuyển liên tục
                    if (now - last_time) > SEND_INTERVAL:
                        if send_command(stable_count):
                            print(f">>> [LIEN TUC] {stable_count} - {cmd_name}")
                            command_history.append((cmd_name, now))
                            last_time = now
                            current_stable_gesture = stable_count
                            last_move_time = now
                    posture_candidate = None
                    posture_since = 0.0
                
                else:  # SIT/STAND
                    if moving:
                        if posture_candidate != stable_count:
                            posture_candidate = stable_count
                            posture_since = now
                        
                        if (now - posture_since) >= POSTURE_HOLD_SEC:
                            if stable_count != last_sent or (now - last_time) > 0.5:
                                if send_command(stable_count):
                                    print(f">>> [HOLD] {stable_count} - {cmd_name}")
                                    command_history.append((cmd_name, now))
                                    last_sent = stable_count
                                    last_time = now
                                    current_stable_gesture = stable_count
                    else:
                        if stable_count != last_sent or (now - last_time) > 0.8:
                            if send_command(stable_count):
                                print(f">>> [NGAY] {stable_count} - {cmd_name}")
                                command_history.append((cmd_name, now))
                                last_sent = stable_count
                                last_time = now
                                current_stable_gesture = stable_count
                        posture_candidate = None
                        posture_since = 0.0
            else:
                if (now - last_move_time) > MOVE_GRACE_SEC:
                    if current_stable_gesture != -1:
                        current_stable_gesture = -1
                        last_sent = -1
                    posture_candidate = None
                    posture_since = 0.0
        
        # Đọc phản hồi Arduino
        read_arduino_response()
        
        # Hiển thị
        cv2.imshow('Robot Control - ULTRA ANTI-NOISE', frame)
        
        # Xử lý phím
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            print("\nDang thoat...")
            break
        elif key == ord('r'):
            stabilizer.reset()
            last_sent = -1
            current_stable_gesture = -1
            command_history.clear()
            print("Reset thanh cong")
        elif key == ord('d'):
            print(f"\n=== DEBUG INFO ===")
            print(f"Hand: {hand_ok}")
            print(f"Raw: {raw_count}")
            print(f"Stable: {stable_count}")
            print(f"Buffer: {list(stabilizer.buffer)}")
            print(f"History: {list(stabilizer.history)[-10:]}")
            print(f"Oscillating: {is_oscillating}")
            print(f"Pending: {stabilizer.pending_value}")
            if stabilizer.pending_value is not None:
                print(f"Pending since: {now - stabilizer.pending_since:.2f}s")
            print(f"Last change: {now - stabilizer.last_change_time:.2f}s ago")
            print(f"==================\n")
        elif key == ord('+'):
            FINGER_THRESHOLD += 0.01
            FINGER_THRESHOLD = min(0.15, FINGER_THRESHOLD)
            print(f"Tang nguong: {FINGER_THRESHOLD:.2f}")
            stabilizer.reset()
        elif key == ord('-'):
            FINGER_THRESHOLD -= 0.01
            FINGER_THRESHOLD = max(0.04, FINGER_THRESHOLD)
            print(f"Giam nguong: {FINGER_THRESHOLD:.2f}")
            stabilizer.reset()
        elif key == ord('c'):
            CONTINUOUS_MODE = not CONTINUOUS_MODE
            mode = "LIEN TUC" if CONTINUOUS_MODE else "1 LAN"
            print(f"Chuyen sang che do: {mode}")
            stabilizer.reset()
            last_sent = -1
            current_stable_gesture = -1
        elif key == ord('b'):
            STABLE_FRAMES += 2
            STABLE_FRAMES = min(15, STABLE_FRAMES)
            stabilizer = UltraAntiNoiseFilter(
                size=STABLE_FRAMES, 
                min_confidence=MIN_CONFIDENCE,
                change_delay=CHANGE_DELAY
            )
            print(f"Tang buffer: {STABLE_FRAMES} frames (cham hon, on dinh hon)")
        elif key == ord('n'):
            STABLE_FRAMES -= 2
            STABLE_FRAMES = max(5, STABLE_FRAMES)
            stabilizer = UltraAntiNoiseFilter(
                size=STABLE_FRAMES, 
                min_confidence=MIN_CONFIDENCE,
                change_delay=CHANGE_DELAY
            )
            print(f"Giam buffer: {STABLE_FRAMES} frames (nhanh hon)")

except KeyboardInterrupt:
    print("\n\nNgat boi nguoi dung (Ctrl+C)")

except Exception as e:
    print(f"\nLoi: {e}")
    import traceback
    traceback.print_exc()

finally:
    print("\nDong ket noi...")
    cap.release()
    cv2.destroyAllWindows()
    hands.close()
    if not DEMO_MODE:
        ser.close()
    print("Da dong tat ca ket noi")
    print("Chuong trinh ket thuc!")