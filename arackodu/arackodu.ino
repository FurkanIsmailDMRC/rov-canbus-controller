#include <Servo.h>
#include <SPI.h>
#include <Wire.h>
#include <mcp2515.h>
#include <MPU6050.h>

// Pin tanımlamaları
constexpr uint8_t CAN_CS_PIN = 53;
constexpr uint8_t SERVO_PIN  = 12;

constexpr uint8_t PIN_FR = 3;
constexpr uint8_t PIN_FL = 6;
constexpr uint8_t PIN_BR = 9;
constexpr uint8_t PIN_BL = 5;

constexpr uint8_t PIN_UFR = 4;
constexpr uint8_t PIN_UFL = 7;
constexpr uint8_t PIN_UBR = 8;
constexpr uint8_t PIN_UBL = 10;

// ESC ve kontrol sabitleri
constexpr int STOP_THROTTLE_VALUE = 1500;
constexpr int MAX_VALUE           = 400;
constexpr unsigned long ESC_ARM_DELAY_MS = 8000;
constexpr unsigned long LOOP_DELAY_MS    = 50;

// Donanım nesneleri
MCP2515 mcp2515(CAN_CS_PIN);
MPU6050 sensorIvme;
struct can_frame canMsg;

Servo thrusterFR;
Servo thrusterFL;
Servo thrusterBR;
Servo thrusterBL;

Servo UthrusterFR;
Servo UthrusterFL;
Servo UthrusterBR;
Servo UthrusterBL;

Servo myServo;

// CAN-Bus'tan gelen kontrol verileri
int a = 0; // İleri / Geri
int b = 0; // Dikey (Yükselme / Alçalma)
int c = 0; // Dönüş (Yaw)
int d = 0; // Servo kontrolü
int e = 0; // Denge modu seçimi (1: X ekseni, 0: Y ekseni)
int f = 0; // Dikey eksen ince ayar / eğim

// MPU6050 ivme verileri
int16_t ivmeX = 0;
int16_t ivmeY = 0;
int16_t ivmeZ = 0;

void setHorizontalThrusters(int frPwm, int flPwm, int brPwm, int blPwm) {
  thrusterFR.writeMicroseconds(frPwm);
  thrusterFL.writeMicroseconds(flPwm);
  thrusterBR.writeMicroseconds(brPwm);
  thrusterBL.writeMicroseconds(blPwm);
}

void setVerticalThrusters(int frPwm, int flPwm, int brPwm, int blPwm) {
  UthrusterFR.writeMicroseconds(frPwm);
  UthrusterFL.writeMicroseconds(flPwm);
  UthrusterBR.writeMicroseconds(brPwm);
  UthrusterBL.writeMicroseconds(blPwm);
}

void stopAllThrusters() {
  setHorizontalThrusters(
      STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE,
      STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE);
  setVerticalThrusters(
      STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE,
      STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE);
}

void readCanCommands() {
  if (mcp2515.readMessage(&canMsg) == MCP2515::ERROR_OK) {
    Serial.println("Mesaj başarıyla alındı");
    a = -map(canMsg.data[0], 0, 255, -MAX_VALUE, MAX_VALUE);
    b = -map(canMsg.data[1], 0, 255, -MAX_VALUE, MAX_VALUE);
    c =  map(canMsg.data[2], 0, 255, -MAX_VALUE, MAX_VALUE);
    d =  canMsg.data[3];
    f =  map(canMsg.data[4], 0, 255, -MAX_VALUE, MAX_VALUE);
    e =  canMsg.data[5];
  } else {
    Serial.println("Mesaj alınamadı");
    Serial.println(ivmeY);
  }
}

void updateVerticalControl() {
  // Öncelik 1: Manuel dikey hareket (b)
  if (abs(b) > 40) {
    setVerticalThrusters(
        STOP_THROTTLE_VALUE - b,
        STOP_THROTTLE_VALUE - b,
        STOP_THROTTLE_VALUE + b,
        STOP_THROTTLE_VALUE + b);
    return;
  }

  // Öncelik 2: Manuel ikincil dikey kontrol (f)
  if (abs(f) > 50) {
    setVerticalThrusters(
        STOP_THROTTLE_VALUE + f,
        STOP_THROTTLE_VALUE,
        STOP_THROTTLE_VALUE,
        STOP_THROTTLE_VALUE - f);
    return;
  }

  // Öncelik 3: MPU6050 otomatik denge stabilizasyonu
  if (e == 1 && ivmeX > 2500) {
    setVerticalThrusters(
        STOP_THROTTLE_VALUE, 1700,
        STOP_THROTTLE_VALUE, 1300);
  } else if (e == 1 && ivmeX < -2500) {
    setVerticalThrusters(
        1700, STOP_THROTTLE_VALUE,
        1300, STOP_THROTTLE_VALUE);
  } else if (e == 0 && ivmeY < -2000) {
    setVerticalThrusters(
        1300, STOP_THROTTLE_VALUE,
        STOP_THROTTLE_VALUE, 1700);
  } else if (e == 0 && ivmeY > 2000) {
    setVerticalThrusters(
        1700, STOP_THROTTLE_VALUE,
        STOP_THROTTLE_VALUE, 1300);
  } else {
    setVerticalThrusters(
        STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE,
        STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE);
  }
}

void updateHorizontalControl() {
  // Dönüş komutu yoksa ileri/geri kontrolü
  if (abs(c) <= 20) {
    if (a < -20) {
      // İleri
      setHorizontalThrusters(
          STOP_THROTTLE_VALUE + a,
          STOP_THROTTLE_VALUE - a,
          STOP_THROTTLE_VALUE + a,
          STOP_THROTTLE_VALUE - a);
    } else if (a > 20) {
      // Geri
      setHorizontalThrusters(
          STOP_THROTTLE_VALUE + a,
          (STOP_THROTTLE_VALUE - a) - 30,
          STOP_THROTTLE_VALUE + a,
          (STOP_THROTTLE_VALUE - a) - 30);
    } else {
      setHorizontalThrusters(
          STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE,
          STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE);
    }
    return;
  }

  // Dönüş komutu aktifken kontrol
  if (c > 20) {
    if (a > 50 && c > 150) {
      setHorizontalThrusters(
          1400, 1600,
          STOP_THROTTLE_VALUE + c,
          STOP_THROTTLE_VALUE - c);
    } else {
      setHorizontalThrusters(
          STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE,
          STOP_THROTTLE_VALUE + c,
          STOP_THROTTLE_VALUE - c);
    }
  } else { // c < -20
    if (a > 50 && c < -150) {
      setHorizontalThrusters(
          STOP_THROTTLE_VALUE - c,
          STOP_THROTTLE_VALUE + c,
          1400, 1600);
    } else {
      setHorizontalThrusters(
          STOP_THROTTLE_VALUE - c,
          STOP_THROTTLE_VALUE + c,
          STOP_THROTTLE_VALUE, STOP_THROTTLE_VALUE);
    }
  }
}

void updateServo() {
  myServo.write((d == 1) ? 120 : 0);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  sensorIvme.initialize();

  mcp2515.reset();
  mcp2515.setBitrate(CAN_125KBPS);
  mcp2515.setNormalMode();

  Serial.println("------- CAN Read ----------");
  Serial.println("ID  DLC   DATA");

  thrusterFR.attach(PIN_FR);
  thrusterFL.attach(PIN_FL);
  thrusterBR.attach(PIN_BR);
  thrusterBL.attach(PIN_BL);

  UthrusterFR.attach(PIN_UFR);
  UthrusterFL.attach(PIN_UFL);
  UthrusterBR.attach(PIN_UBR);
  UthrusterBL.attach(PIN_UBL);

  myServo.attach(SERVO_PIN);
  myServo.write(0);

  // Tüm ESC'leri başlangıçta durma sinyali ile başlat
  stopAllThrusters();

  Serial.println("Canbus hazır durumda");
  delay(ESC_ARM_DELAY_MS);
}

void loop() {
  sensorIvme.getAcceleration(&ivmeX, &ivmeY, &ivmeZ);
  readCanCommands();

  updateVerticalControl();
  updateHorizontalControl();
  updateServo();

  delay(LOOP_DELAY_MS);
}

// lacivert kablo t200