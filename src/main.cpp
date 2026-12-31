#include <Arduino.h>
#include <ESP32Servo.h>

// 1. ĐỊNH NGHĨA CHÂN PHẦN CỨNG
#define EMG_PIN     34  // Chân OUTPUT của AD8232 nối vào GPIO34 (ADC1)
#define LO_PLUS     35  // Chân kiểm tra tuột điện cực LO+
#define LO_MINUS    32  // Chân kiểm tra tuột điện cực LO-

// Chân điều khiển 5 động cơ Servo MG90S
const int servoPins[5] = {13, 12, 14, 27, 26}; // Cái, Trỏ, Giữa, Áp út, Út
Servo handServos[5];

// Góc mở (duỗi) và góc đóng (nắm) cho từng ngón tay
const int openAngles[5]  = {10, 10, 10, 10, 10};
const int closeAngles[5] = {145, 160, 160, 160, 160};

// 2. THAM SỐ BỘ LỌC KALMAN 1D
float Q = 0.08;   // Nhiễu quá trình (độ bám theo tốc độ co cơ)
float R = 20.0;   // Nhiễu đo lường (độ làm mịn nhiễu cảm biến)
float P = 1.0;    // Sai số ước lượng ban đầu
float X = 0.0;    // Giá trị lực cơ sau lọc Kalman
float K = 0.0;    // Hệ số Kalman Gain

// 3. THAM SỐ NGƯỠNG & THỜI GIAN LẤY MẪU
int baseline = 1850;           // Giá trị nền khi thả lỏng (sẽ tự hiệu chuẩn)
const float THRESHOLD_HIGH = 420.0; // Ngưỡng trên: kích hoạt NẮM TAY
const float THRESHOLD_LOW  = 180.0; // Ngưỡng dưới: kích hoạt DUỖI TAY

bool isHandClosed = false;     // Trạng thái hiện tại của bàn tay
unsigned long lastSampleTime = 0;
const int SAMPLE_INTERVAL = 10; // Chu kỳ lấy mẫu 10ms (100Hz)

// Hàm cập nhật bộ lọc Kalman 1 chiều
float updateKalman(float measurement) {
  P = P + Q;
  K = P / (P + R);
  X = X + K * (measurement - X);
  P = (1.0 - K) * P;
  return X;
}

// Hàm điều khiển trạng thái 5 ngón tay
void setHandState(bool closeHand) {
  for (int i = 0; i < 5; i++) {
    if (closeHand) {
      handServos[i].write(closeAngles[i]);
    } else {
      handServos[i].write(openAngles[i]);
    }
  }
}

// Hàm tự động lấy mức nền (Baseline) khi khởi động
void calibrateBaseline() {
  long sum = 0;
  int validSamples = 0;
  Serial.println("Dang hieu chuan muc nen... Vui long tha long tay trong 2 giay!");
  for (int i = 0; i < 200; i++) {
    sum += analogRead(EMG_PIN);
    validSamples++;
    delay(10);
  }
  if (validSamples > 0) {
    baseline = sum / validSamples;
  }
  Serial.print("Hieu chuan xong! Baseline = ");
  Serial.println(baseline);
}

void setup() {
  Serial.begin(115200);

  pinMode(EMG_PIN, INPUT);
  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);

  // Khởi tạo 5 động cơ Servo và đưa tay về trạng thái mở
  for (int i = 0; i < 5; i++) {
    handServos[i].setPeriodHertz(50);
    handServos[i].attach(servoPins[i], 500, 2400);
  }
  setHandState(false);

  delay(500);
  calibrateBaseline();
}

void loop() {
  if (millis() - lastSampleTime >= SAMPLE_INTERVAL) {
    lastSampleTime = millis();

    // Kiểm tra tuột điện cực
    if ((digitalRead(LO_PLUS) == 1) || (digitalRead(LO_MINUS) == 1)) {
      Serial.println(">CanhBao_TuotDienCuc:1");
      return; // Giữ nguyên trạng thái tay hiện tại để an toàn
    }

    // Bước 1: Đọc tín hiệu sEMG thô
    int raw_val = analogRead(EMG_PIN);

    // Bước 2: Loại bỏ DC và chỉnh lưu toàn sóng
    float rect_val = abs(raw_val - baseline);

    // Bước 3: Lọc nhiễu qua bộ lọc Kalman 1D
    float kalman_val = updateKalman(rect_val);

    // Bước 4: Nhận diện trạng thái hai ngưỡng (Schmitt Trigger)
    if (!isHandClosed && kalman_val > THRESHOLD_HIGH) {
      isHandClosed = true;
      setHandState(true);
    } else if (isHandClosed && kalman_val < THRESHOLD_LOW) {
      isHandClosed = false;
      setHandState(false);
    }

    // Bước 5: Xuất dữ liệu vẽ đồ thị thời gian thực trên VS Code (Teleplot)
    Serial.print(">Raw_EMG:");
    Serial.println(raw_val);
    Serial.print(">Rectified_EMG:");
    Serial.println(rect_val);
    Serial.print(">Kalman_Filtered:");
    Serial.println(kalman_val);
    Serial.print(">Threshold_High:");
    Serial.println(THRESHOLD_HIGH);
    Serial.print(">Threshold_Low:");
    Serial.println(THRESHOLD_LOW);
  }
}