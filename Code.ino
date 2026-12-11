#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "MAX30105.h"
#include "heartRate.h"

// CẤU HÌNH PHẦN CỨNG
#define BUZZER_PIN 4
#define LCD_ADDR 0x27

// NGƯỠNG THAM CHIẾU SINH LÝ & CẢM BIẾN
#define BPM_MIN 60
#define BPM_MAX 100
#define SPO2_MIN 95.0
#define IR_FINGER_THRESHOLD 30000 // Đồng bộ với ledBrightness = 35

LiquidCrystal_I2C lcd(LCD_ADDR, 20, 4);
MAX30105 particleSensor;

// BIẾN TÍNH NHỊP TIM CỤC BỘ (FIRMWARE)
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute = 0;
int beatAvg = 0;
int validBeatCount = 0;

// BIẾN TÍNH SpO2
uint32_t irMax = 0, irMin = 0xFFFFFFFF;
uint32_t redMax = 0, redMin = 0xFFFFFFFF;
double irSum = 0, redSum = 0;
int sampleCount = 0;
const int SPO2_BUFFER_SIZE = 100; // 100 mẫu @ 100Hz = cửa sổ 1 giây
float currentSpO2 = 0.0;

// BIẾN TRẠNG THÁI TOÀN CỤC (TRÁNH XUNG ĐỘT I2C)
uint32_t latestIR = 0;
unsigned long lastLCDUpdate = 0;
unsigned long beepStartTime = 0;
bool isBeeping = false;
const unsigned long BEEP_DURATION = 100;

void setup() {
  Serial.begin(115200);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Wire.begin(21, 22);

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("=== HEART MONITOR ===");
  lcd.setCursor(0, 1);
  lcd.print("Starting up...");

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Error: Sensor not");
    lcd.setCursor(0, 1);
    lcd.print("found: MAX30102!");
    while (1);
  }

  // CẤU HÌNH CHUẨN DSP: ADC 400Hz / Trung bình 4 mẫu => Tần số xuất FIFO fs = 100Hz
  byte ledBrightness = 35;
  byte sampleAverage = 4;
  byte ledMode = 2;       // Red + IR
  int sampleRate = 400;   // Sửa từ 100 lên 400 để đảm bảo fs = 100Hz
  int pulseWidth = 411;
  int adcRange = 16384;

  particleSensor.setup(ledBrightness, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
  lcd.clear();
}

void loop() {
  particleSensor.check(); // Đọc dữ liệu từ cảm biến vào bộ đệm FIFO của thư viện

  while (particleSensor.available()) {
    uint32_t redValue = particleSensor.getFIFORed();
    uint32_t irValue = particleSensor.getFIFOIR();
    latestIR = irValue; // Lưu lại giá trị mới nhất cho LCD và Buzzer sử dụng

    // Xuất mẫu rời rạc x[n] chuẩn 100Hz qua UART lên Edge Gateway (Python)
    Serial.println(irValue);

    // Luôn tiến con trỏ FIFO để xả sạch bộ đệm, tránh tràn dữ liệu cũ
    particleSensor.nextSample();

    // 1. KIỂM TRA NGÓN TAY
    if (irValue < IR_FINGER_THRESHOLD) {
      resetMeasurement();
      digitalWrite(BUZZER_PIN, LOW);
      isBeeping = false;
      continue; // Tiếp tục xả hết mẫu rác trong FIFO nếu còn
    }

    // 2. PHÁT HIỆN NHỊP TIM CỤC BỘ
    if (checkForBeat(irValue) == true) {
      long delta = millis() - lastBeat;
      lastBeat = millis();

      if (delta > 0) {
        beatsPerMinute = 60.0 / (delta / 1000.0);
      }

      if (beatsPerMinute < 220 && beatsPerMinute > 30) {
        rates[rateSpot++] = (byte)beatsPerMinute;
        rateSpot %= RATE_SIZE;

        beatAvg = 0;
        for (byte x = 0; x < RATE_SIZE; x++) {
          beatAvg += rates[x];
        }
        beatAvg /= RATE_SIZE;

        if (validBeatCount < 10) validBeatCount++;

        if (!isNormalState()) {
          digitalWrite(BUZZER_PIN, HIGH);
          beepStartTime = millis();
          isBeeping = true;
        }
      }
    }

    // 3. TÍCH LŨY MẪU TÍNH SpO2
    if (irValue > irMax) irMax = irValue;
    if (irValue < irMin) irMin = irValue;
    if (redValue > redMax) redMax = redValue;
    if (redValue < redMin) redMin = redValue;

    irSum += irValue;
    redSum += redValue;
    sampleCount++;

    if (sampleCount >= SPO2_BUFFER_SIZE) {
      calculateSpO2();
    }
  }

  handleBuzzer();

  if (millis() - lastLCDUpdate >= 500) {
    lastLCDUpdate = millis();
    updateLCD();
  }
}

void calculateSpO2() {
  double irDC = irSum / sampleCount;
  double redDC = redSum / sampleCount;
  double irAC = (double)(irMax - irMin);
  double redAC = (double)(redMax - redMin);

  if (irDC > 0 && redDC > 0 && irAC > 0) {
    double R = (redAC / redDC) / (irAC / irDC);
    float spo2Calc = -45.060 * R * R + 30.354 * R + 94.845;

    if (spo2Calc > 100.0) spo2Calc = 99.9;
    if (spo2Calc < 70.0) spo2Calc = 70.0;

    currentSpO2 = (currentSpO2 == 0) ? spo2Calc : (0.7 * currentSpO2 + 0.3 * spo2Calc);
  }

  irMax = 0; irMin = 0xFFFFFFFF;
  redMax = 0; redMin = 0xFFFFFFFF;
  irSum = 0; redSum = 0;
  sampleCount = 0;
}

bool isNormalState() {
  if (validBeatCount < 4 || currentSpO2 == 0) return true;
  return (beatAvg >= BPM_MIN && beatAvg <= BPM_MAX && currentSpO2 >= SPO2_MIN);
}

void handleBuzzer() {
  if (latestIR < IR_FINGER_THRESHOLD) {
    digitalWrite(BUZZER_PIN, LOW);
    isBeeping = false;
    return;
  }
  if (isBeeping && (millis() - beepStartTime >= BEEP_DURATION)) {
    digitalWrite(BUZZER_PIN, LOW);
    isBeeping = false;
  }
}

void updateLCD() {
  lcd.setCursor(0, 0);
  lcd.print("   HEALTH MONITOR   ");

  if (latestIR < IR_FINGER_THRESHOLD) {
    lcd.setCursor(0, 1); lcd.print("HeartRate: --- BPM  ");
    lcd.setCursor(0, 2); lcd.print("SpO2     : --- %    ");
    lcd.setCursor(0, 3); lcd.print("Place finger        ");
    return;
  }

  if (validBeatCount < 4 || currentSpO2 == 0) {
    lcd.setCursor(0, 1); lcd.print("HeartRate: Measuring");
    lcd.setCursor(0, 2); lcd.print("SpO2     : Measuring");
    lcd.setCursor(0, 3); lcd.print("Keep finger still   ");
    return;
  }

  lcd.setCursor(0, 1);
  lcd.print("HeartRate: "); lcd.print(beatAvg); lcd.print(" BPM    ");

  lcd.setCursor(0, 2);
  lcd.print("SpO2     : "); lcd.print(currentSpO2, 1); lcd.print(" %      ");

  lcd.setCursor(0, 3);
  lcd.print(isNormalState() ? "Status: NORMAL       " : "WARNING: ABNORMAL!   ");
}

void resetMeasurement() {
  beatAvg = 0; beatsPerMinute = 0; validBeatCount = 0; currentSpO2 = 0;
  for (byte x = 0; x < RATE_SIZE; x++) rates[x] = 0;
  rateSpot = 0;
  irMax = 0; irMin = 0xFFFFFFFF;
  redMax = 0; redMin = 0xFFFFFFFF;
  irSum = 0; redSum = 0; sampleCount = 0;
  lastBeat = 0;
}