#include <Wire.h>
#include <SPI.h>
#include <U8g2lib.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>


// OLED SPI pins
const int PIN_OLED_CLK  = 7;  // D8
const int PIN_OLED_MOSI = 9;  // D10
const int PIN_OLED_CS   = 1;  // D0
const int PIN_OLED_DC   = 3;  // D2
const int PIN_OLED_RES  = 4;  // D3

// MPU-6050 I2C & interrupt pins
const int PIN_MPU_SDA   = 5;  // D4
const int PIN_MPU_SCL   = 6;  // D5
const int PIN_MPU_INT   = 2;  // D1

// Shake detection 
const float SHAKE_LIMIT      = 21.0;
const unsigned long MIN_GAP  = 250;
const unsigned long MAX_GAP  = 1500;
const unsigned long COOLDOWN = 800;



//  UART BLE UUIDs
#define NUS_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_TX_UUID      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

U8G2_SH1106_128X64_NONAME_F_4W_HW_SPI display(U8G2_R0, PIN_OLED_CS, PIN_OLED_DC, PIN_OLED_RES);
Adafruit_MPU6050 mpu;

BLEServer *bleServer = nullptr;
BLECharacteristic *txChar = nullptr;
bool phoneConnected = false;

bool oledActive = true;
bool alertActive = false;
unsigned long lastToggleMs = 0;
unsigned long firstHitMs = 0;
unsigned long lastHitMs = 0;
int hits = 0;
int frame = 0;

void notifyPhone(const char* text) {
  if (phoneConnected && txChar != nullptr) {
    txChar->setValue((uint8_t*)text, strlen(text));
    txChar->notify();
  }
}

void wakeScreen(bool alert) {
  oledActive = true;
  alertActive = alert;
  lastToggleMs = millis();
  hits = 0;

  setCpuFrequencyMhz(160);
  display.setPowerSave(0);
  notifyPhone(alert ? "ALERT_ON\n" : "SCREEN_ON\n");
}

void sleepScreen() {
  notifyPhone("SCREEN_OFF\n");

  display.clearBuffer();
  display.setFont(u8g2_font_ncenB12_tr);
  display.drawStr(32, 38, "Bye...");
  display.sendBuffer();
  delay(400);

  display.setPowerSave(1);
  oledActive = false;
  alertActive = false;
  lastToggleMs = millis();
  hits = 0;

  setCpuFrequencyMhz(80);
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    phoneConnected = true;
    notifyPhone(oledActive ? "SCREEN_ON\n" : "SCREEN_OFF\n");
  }
  void onDisconnect(BLEServer* s) override {
    phoneConnected = false;
    BLEDevice::startAdvertising();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String cmd = c->getValue().c_str();
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "FIND" || cmd == "ON") {
      wakeScreen(true);
    } else if (cmd == "OFF") {
      sleepScreen();
    }
  }
};

void setupBLE() {
  BLEDevice::init("XIAO-Keychain");
  BLEDevice::setPower(ESP_PWR_LVL_P9);

  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCallbacks());

  BLEService *service = bleServer->createService(NUS_SERVICE_UUID);
  txChar = service->createCharacteristic(NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  BLECharacteristic *rxChar = service->createCharacteristic(NUS_RX_UUID, BLECharacteristic::PROPERTY_WRITE);
  rxChar->setCallbacks(new RxCallbacks());

  service->start();

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE_UUID);
  adv->setScanResponse(true);
  adv->setMinInterval(0x0190);
  adv->setMaxInterval(0x0230);
  BLEDevice::startAdvertising();
}


void renderScreen() {
  display.clearBuffer();

  if (alertActive) {
    if ((frame / 4) % 2 == 0) {
      display.drawBox(0, 0, 128, 64);
      display.setDrawColor(0);
    } else {
      display.drawRFrame(2, 2, 124, 60, 6);
      display.setDrawColor(1);
    }
    display.setFont(u8g2_font_ncenB12_tr);
    display.drawStr(14, 38, "HERE I AM!");
    display.setDrawColor(1);
  } else {
    int yOffset = (int)(sin(frame * 0.25) * 6.0);

    display.drawRFrame(4, 4, 120, 56, 8);
    display.setFont(u8g2_font_ncenB14_tr);
    display.drawStr(32, 36 + yOffset, "Hello!");

    display.setFont(u8g2_font_5x7_tr);
    display.drawStr(12, 55, phoneConnected ? "BLE: Linked" : "BLE: Tracking");

    int r = 2 + (frame % 4);
    display.drawDisc(110, 52, r);
  }

  display.sendBuffer();
  frame++;
}

void setup() {
  Serial.begin(115200);

  SPI.begin(PIN_OLED_CLK, -1, PIN_OLED_MOSI, PIN_OLED_CS);
  display.begin();
  display.setPowerSave(0);

  Wire.begin(PIN_MPU_SDA, PIN_MPU_SCL);
  if (!mpu.begin(0x68, &Wire)) {
    display.clearBuffer();
    display.setFont(u8g2_font_6x12_tr);
    display.drawStr(10, 32, "MPU6050 Error!");
    display.sendBuffer();
    while (true) delay(10);
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  mpu.enableSleep(false);

  setupBLE();
  lastToggleMs = millis();
}

void loop() {
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);

  float mag = sqrt(
    accel.acceleration.x * accel.acceleration.x +
    accel.acceleration.y * accel.acceleration.y +
    accel.acceleration.z * accel.acceleration.z
  );

  unsigned long now = millis();

  if (now - lastToggleMs > COOLDOWN) {
    if (!oledActive) {
      if (mag > SHAKE_LIMIT) {
        wakeScreen(false);
      }
    } else {
      if (mag > SHAKE_LIMIT) {
        if (hits == 0) {
          hits = 1;
          firstHitMs = now;
          lastHitMs = now;
        } else if (hits == 1 && (now - lastHitMs > MIN_GAP)) {
          if (now - firstHitMs <= MAX_GAP) {
            sleepScreen();
          }
        }
      }

      if (hits == 1 && (now - firstHitMs > MAX_GAP)) {
        hits = 0;
      }
    }
  }

  
  if (oledActive) {
    renderScreen();
    delay(40);
  } else {
    delay(100);
  }
}
