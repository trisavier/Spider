/*
 * NRF24L01 RECEIVER + ROBOT CONTROL
 * Nhận lệnh từ NRF24L01 và điều khiển robot 4 chân
 * 
 * Kết nối NRF24L01:
 * CE  -> Pin 9
 * CSN -> Pin 10
 * SCK -> Pin 13
 * MOSI -> Pin 11
 * MISO -> Pin 12
 * VCC -> 3.3V (QUAN TRỌNG!)
 * GND -> GND
 */

#include <Servo.h>
#include <FlexiTimer2.h>
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

/* ===== CẤU HÌNH NRF24L01 ===== */
#define CE_PIN 9
#define CSN_PIN 10

RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = "00001";

// Cấu trúc dữ liệu nhận
struct CommandPackage {
  int command;
  unsigned long timestamp;
  int checksum;
} data;

/* ===== CẤU HÌNH SERVO ===== */
Servo servo[4][3];
const int servo_pin[4][3] = { {7, 6, 5}, {15, 16, 17}, {18, 19, 8}, {4, 3, 2} };

/* ===== KÍCH THƯỚC ROBOT ===== */
const float length_a = 55;
const float length_b = 77.5;
const float length_c = 27.5;
const float length_side = 71;
const float z_absolute = -28;

/* ===== THAM SỐ CHUYỂN ĐỘNG ===== */
const float z_default = -50, z_up = -30, z_boot = z_absolute;
const float x_default = 62, x_offset = 0;
const float y_start = 0, y_step = 40;

/* ===== BIẾN CHUYỂN ĐỘNG ===== */
volatile float site_now[4][3];
volatile float site_expect[4][3];
float temp_speed[4][3];
float move_speed;
float speed_multiple = 1;
const float spot_turn_speed = 4;
const float leg_move_speed = 8;
const float body_move_speed = 3;
const float stand_seat_speed = 1;
volatile int rest_counter;

const float KEEP = 255;
const float pi = 3.1415926;

/* ===== THAM SỐ XOAY ===== */
const float temp_a = sqrt(pow(2 * x_default + length_side, 2) + pow(y_step, 2));
const float temp_b = 2 * (y_start + y_step) + length_side;
const float temp_c = sqrt(pow(2 * x_default + length_side, 2) + pow(2 * y_start + y_step + length_side, 2));
const float temp_alpha = acos((pow(temp_a, 2) + pow(temp_b, 2) - pow(temp_c, 2)) / 2 / temp_a / temp_b);

const float turn_x1 = (temp_a - length_side) / 2;
const float turn_y1 = y_start + y_step / 2;
const float turn_x0 = turn_x1 - temp_b * cos(temp_alpha);
const float turn_y0 = temp_b * sin(temp_alpha) - turn_y1 - length_side;

/* ===== BIẾN ĐIỀU KHIỂN ===== */
bool isStanding = false;
int currentCommand = -1;
int lastExecutedCommand = -1;
unsigned long lastCommandTime = 0;
unsigned long lastExecutionTime = 0;
const unsigned long COMMAND_TIMEOUT = 500;  // GIẢM xuống 0.5 giây (nhanh hơn)
const unsigned long EXECUTION_INTERVAL = 50; // GIẢM xuống 50ms (phản ứng nhanh hơn)

/* ===== CHỐNG NHIỄU: KHÔNG TỰ SIT/STAND KHI ĐANG CHẠY ===== */
unsigned long lastMoveActivityTime = 0;
int postureCandidateCmd = -1;
unsigned long postureCandidateSince = 0;
const unsigned long POSTURE_HOLD_MS = 800;   // đang chạy: giữ 0/1 >= 0.8s mới đổi tư thế


void setup() {
  Serial.begin(115200);
  Serial.println("========================================");
  Serial.println("ROBOT WITH NRF24L01 RECEIVER");
  Serial.println("========================================");
  
  // Khởi tạo NRF24L01
  Serial.println("Initializing NRF24L01...");
  
  if (!radio.begin()) {
    Serial.println("ERROR: NRF24L01 not found!");
    while (1) delay(1000);
  }
  
  // KHỚP CẤU HÌNH VỚI TX
  radio.openReadingPipe(1, address);
  radio.setPALevel(RF24_PA_MAX);
  radio.setChannel(76);                 // KHỚP với TX
  radio.setDataRate(RF24_250KBPS);      // KHỚP với TX - 250Kbps
  radio.setRetries(15, 15);
  radio.setAutoAck(true);
  radio.enableAckPayload();
  radio.enableDynamicPayloads();
  radio.setCRCLength(RF24_CRC_16);
  radio.startListening();
  
  // Xóa buffer
  radio.flush_rx();
  radio.flush_tx();
  
  delay(100);
  
  if (radio.isChipConnected()) {
    Serial.println("✓ NRF24L01 initialized");
    Serial.println("Config: PA_MAX | 250Kbps | Ch76");
  } else {
    Serial.println("WARNING: Chip connection unstable");
  }
  
  // Khởi tạo robot
  Serial.println("Initializing robot...");
  
  set_site(0, x_default - x_offset, y_start + y_step, z_boot);
  set_site(1, x_default - x_offset, y_start + y_step, z_boot);
  set_site(2, x_default + x_offset, y_start, z_boot);
  set_site(3, x_default + x_offset, y_start, z_boot);
  
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 3; j++) {
      site_now[i][j] = site_expect[i][j];
    }
  }
  
  FlexiTimer2::set(20, servo_service);
  FlexiTimer2::start();
  
  servo_attach();
  
  Serial.println("✓ Robot initialized");
  Serial.println("========================================");
  Serial.println("Waiting for commands...");
  Serial.println("========================================");
}

void loop() {
  // Kiểm tra có dữ liệu từ NRF24L01
  if (radio.available()) {
    radio.read(&data, sizeof(data));
    
    // Kiểm tra checksum
    int expectedChecksum = data.command + data.timestamp % 1000;
    if (data.checksum == expectedChecksum) {
      currentCommand = data.command;
      lastCommandTime = millis();
      
      // Chỉ in log khi lệnh thay đổi
      if (currentCommand != lastExecutedCommand) {
        Serial.print("Received: ");
        printCommand(data.command);
        Serial.print(" | Time: ");
        Serial.println(data.timestamp);
      }
      i
      // THỰC HIỆN LỆNH LIÊN TỤCx
      executeCommand(data.command);
      lastExecutedCommand = currentCommand;
      lastExecutionTime = millis();
      
    } else {
      Serial.println("Checksum error - data corrupted!");
    }
  }
  
  // Kiểm tra timeout - dừng robot nếu không còn tín hiệu
  if (millis() - lastCommandTime > COMMAND_TIMEOUT) {
    if (currentCommand >= 2) {  // Chỉ reset lệnh di chuyển
      currentCommand = -1;
      lastExecutedCommand = -1;
    }
  }
}

void executeCommand(int cmd) {
  switch(cmd) {
    case 0: // Ngồi (chỉ thực hiện 1 lần)
      if (!isStanding || lastExecutedCommand != 0) {
        sit();
        isStanding = false;
        Serial.println("→ Executing: SIT");
      }
      break;
      
    case 1: // Đứng (chỉ thực hiện 1 lần)
      if (isStanding || lastExecutedCommand != 1) {
        stand();
        isStanding = true;
        Serial.println("→ Executing: STAND");
      }
      break;
      
    case 2: // Xoay phải (LIÊN TỤC)
      if (isStanding) {
        turn_right(1);
        if (lastExecutedCommand != 2) {
          Serial.println("→ Executing: TURN RIGHT [CONTINUOUS]");
          lastMoveActivityTime = millis();
          postureCandidateCmd = -1;
        }
      }
      break;
      
    case 3: // Xoay trái (LIÊN TỤC)
      if (isStanding) {
        turn_left(1);
        if (lastExecutedCommand != 3) {
          Serial.println("→ Executing: TURN LEFT [CONTINUOUS]");
          lastMoveActivityTime = millis();
          postureCandidateCmd = -1;
        }
      }
      break;
      
    case 4: // Tới (LIÊN TỤC)
      if (isStanding) {
        step_forward(1);
        if (lastExecutedCommand != 4) {
          Serial.println("→ Executing: FORWARD [CONTINUOUS]");
          lastMoveActivityTime = millis();
          postureCandidateCmd = -1;
        }
      }
      break;
      
    case 5: // Lùi (LIÊN TỤC)
      if (isStanding) {
        step_back(1);
        if (lastExecutedCommand != 5) {
          Serial.println("→ Executing: BACKWARD [CONTINUOUS]");
          lastMoveActivityTime = millis();
          postureCandidateCmd = -1;
        }
      }
      break;
  }
}

void printCommand(int cmd) {
  switch(cmd) {
    case 0: Serial.print("SIT"); break;
    case 1: Serial.print("STAND"); break;
    case 2: Serial.print("FORWARD"); break;
    case 3: Serial.print("BACKWARD"); break;
    case 4: Serial.print("LEFT"); break;
    case 5: Serial.print("RIGHT"); break;
    default: Serial.print("UNKNOWN"); break;
  }
}

/* ===== CÁC HÀM ĐIỀU KHIỂN SERVO ===== */

void servo_attach(void) {
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 3; j++) {
      servo[i][j].attach(servo_pin[i][j]);
      delay(100);
    }
  }
}

void sit(void) {
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++) {
    set_site(leg, KEEP, KEEP, z_boot);
  }
  wait_all_reach();
}

void stand(void) {
  move_speed = stand_seat_speed;
  for (int leg = 0; leg < 4; leg++) {
    set_site(leg, KEEP, KEEP, z_default);
  }
  wait_all_reach();
}

void turn_left(unsigned int step) {
  move_speed = spot_turn_speed;
  while (step-- > 0) {
    if (site_now[3][1] == y_start) {
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();
      set_site(3, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();
      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_default);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      wait_all_reach();
      set_site(1, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_default);
      set_site(1, x_default + x_offset, y_start, z_up);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    } else {
      set_site(0, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, turn_x0 + x_offset, turn_y0, z_up);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      wait_all_reach();
      set_site(0, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();
      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_default);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      wait_all_reach();
      set_site(2, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();
      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_up);
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

void turn_right(unsigned int step) {
  move_speed = spot_turn_speed;
  while (step-- > 0) {
    if (site_now[2][1] == y_start) {
      set_site(2, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, turn_x0 - x_offset, turn_y0, z_default);
      set_site(1, turn_x1 - x_offset, turn_y1, z_default);
      set_site(2, turn_x0 + x_offset, turn_y0, z_up);
      set_site(3, turn_x1 + x_offset, turn_y1, z_default);
      wait_all_reach();
      set_site(2, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();
      set_site(0, turn_x0 + x_offset, turn_y0, z_default);
      set_site(1, turn_x1 + x_offset, turn_y1, z_default);
      set_site(2, turn_x0 - x_offset, turn_y0, z_default);
      set_site(3, turn_x1 - x_offset, turn_y1, z_default);
      wait_all_reach();
      set_site(0, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_up);
      set_site(1, x_default + x_offset, y_start, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    } else {
      set_site(1, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, turn_x1 + x_offset, turn_y1, z_default);
      set_site(1, turn_x0 + x_offset, turn_y0, z_up);
      set_site(2, turn_x1 - x_offset, turn_y1, z_default);
      set_site(3, turn_x0 - x_offset, turn_y0, z_default);
      wait_all_reach();
      set_site(1, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();
      set_site(0, turn_x1 - x_offset, turn_y1, z_default);
      set_site(1, turn_x0 - x_offset, turn_y0, z_default);
      set_site(2, turn_x1 + x_offset, turn_y1, z_default);
      set_site(3, turn_x0 + x_offset, turn_y0, z_default);
      wait_all_reach();
      set_site(3, turn_x0 + x_offset, turn_y0, z_up);
      wait_all_reach();
      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_default);
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

void step_forward(unsigned int step) {
  move_speed = leg_move_speed;
  while (step-- > 0) {
    if (site_now[2][1] == y_start) {
      set_site(2, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();
      move_speed = body_move_speed;
      set_site(0, x_default + x_offset, y_start, z_default);
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();
      move_speed = leg_move_speed;
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    } else {
      set_site(0, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();
      move_speed = body_move_speed;
      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start, z_default);
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();
      move_speed = leg_move_speed;
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

void step_back(unsigned int step) {
  move_speed = leg_move_speed;
  while (step-- > 0) {
    if (site_now[3][1] == y_start) {
      set_site(3, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();
      move_speed = body_move_speed;
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(1, x_default + x_offset, y_start, z_default);
      set_site(2, x_default - x_offset, y_start + y_step, z_default);
      set_site(3, x_default - x_offset, y_start + y_step, z_default);
      wait_all_reach();
      move_speed = leg_move_speed;
      set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(0, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    } else {
      set_site(1, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default);
      wait_all_reach();
      move_speed = body_move_speed;
      set_site(0, x_default - x_offset, y_start + y_step, z_default);
      set_site(1, x_default - x_offset, y_start + y_step, z_default);
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default);
      set_site(3, x_default + x_offset, y_start, z_default);
      wait_all_reach();
      move_speed = leg_move_speed;
      set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start, z_up);
      wait_all_reach();
      set_site(2, x_default + x_offset, y_start, z_default);
      wait_all_reach();
    }
  }
}

void servo_service(void) {
  sei();
  static float alpha, beta, gamma;
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 3; j++) {
      if (abs(site_now[i][j] - site_expect[i][j]) >= abs(temp_speed[i][j]))
        site_now[i][j] += temp_speed[i][j];
      else
        site_now[i][j] = site_expect[i][j];
    }
    cartesian_to_polar(alpha, beta, gamma, site_now[i][0], site_now[i][1], site_now[i][2]);
    polar_to_servo(i, alpha, beta, gamma);
  }
  rest_counter++;
}

void set_site(int leg, float x, float y, float z) {
  float length_x = 0, length_y = 0, length_z = 0;
  if (x != KEEP) length_x = x - site_now[leg][0];
  if (y != KEEP) length_y = y - site_now[leg][1];
  if (z != KEEP) length_z = z - site_now[leg][2];
  float length = sqrt(pow(length_x, 2) + pow(length_y, 2) + pow(length_z, 2));
  temp_speed[leg][0] = length_x / length * move_speed * speed_multiple;
  temp_speed[leg][1] = length_y / length * move_speed * speed_multiple;
  temp_speed[leg][2] = length_z / length * move_speed * speed_multiple;
  if (x != KEEP) site_expect[leg][0] = x;
  if (y != KEEP) site_expect[leg][1] = y;
  if (z != KEEP) site_expect[leg][2] = z;
}

void wait_reach(int leg) {
  while (1)
    if (site_now[leg][0] == site_expect[leg][0])
      if (site_now[leg][1] == site_expect[leg][1])
        if (site_now[leg][2] == site_expect[leg][2])
          break;
}

void wait_all_reach(void) {
  for (int i = 0; i < 4; i++)
    wait_reach(i);
}

void cartesian_to_polar(volatile float &alpha, volatile float &beta, volatile float &gamma, 
                        volatile float x, volatile float y, volatile float z) {
  float v, w;
  w = (x >= 0 ? 1 : -1) * (sqrt(pow(x, 2) + pow(y, 2)));
  v = w - length_c;
  alpha = atan2(z, v) + acos((pow(length_a, 2) - pow(length_b, 2) + pow(v, 2) + pow(z, 2)) / 2 / length_a / sqrt(pow(v, 2) + pow(z, 2)));
  beta = acos((pow(length_a, 2) + pow(length_b, 2) - pow(v, 2) - pow(z, 2)) / 2 / length_a / length_b);
  gamma = (w >= 0) ? atan2(y, x) : atan2(-y, -x);
  alpha = alpha / pi * 180;
  beta = beta / pi * 180;
  gamma = gamma / pi * 180;
}

void polar_to_servo(int leg, float alpha, float beta, float gamma) {
  if (leg == 0) {
    alpha = 90 - alpha;
    beta = beta;
    gamma += 90;
  } else if (leg == 1) {
    alpha += 90;
    beta = 180 - beta;
    gamma = 90 - gamma;
  } else if (leg == 2) {
    alpha += 90;
    beta = 180 - beta;
    gamma = 90 - gamma;
  } else if (leg == 3) {
    alpha = 90 - alpha;
    beta = beta;
    gamma += 90;
  }
  servo[leg][0].write(alpha);
  servo[leg][1].write(beta);
  servo[leg][2].write(gamma);
}