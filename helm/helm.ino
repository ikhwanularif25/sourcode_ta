/**
 * ESP1 HELM — VERSI FINAL SIAP SIDANG (ESP32-C3 / ESP32-S3)
 */

#include <Wire.h>
#include <Adafruit_ADXL345_U.h>
#include <NimBLEDevice.h>

// ===================== PINOUT =====================
#define FSR_PIN      0
#define SDA_PIN      8
#define SCL_PIN      9
#define LED_POWER   -1    
#define LED_BLE     10    

// ===================== BLE UUID =====================
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// ===================== OBJEK =====================
NimBLEServer* pServer = nullptr;
NimBLECharacteristic* pTxCharacteristic = nullptr;
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);

// ===================== KALIBRASI & FILTER =====================
float x_calib = 0, y_calib = 0, z_calib = 0;
float lastMagnitude = 0;
const float MOTION_THRESHOLD = 3.5;          

const int FILTER_SIZE = 5;
int fsrBuffer[FILTER_SIZE] = {0};
int fsrIndex = 0;

#define R_FIXED            10000.0
#define MIN_RFSR           100.0
const float PRESSURE_CONST = 36000000.0;   // konstanta kalibrasi kamu

// Buffer statis (anti dangling pointer)
char payload[32];

// ===================== CALLBACKS =====================
class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
      Serial.printf("Device Connected: %s | Total: %d\n",
                    connInfo.getAddress().toString().c_str(), pServer->getConnectedCount());
      digitalWrite(LED_BLE, HIGH);  

      NimBLEDevice::getAdvertising()->start();
    }

    void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
      Serial.printf("Device Disconnected (reason %d) | Remaining: %d\n",
                    reason, pServer->getConnectedCount());

      if (pServer->getConnectedCount() == 0) {
        digitalWrite(LED_BLE, LOW);
      }

      NimBLEDevice::getAdvertising()->start();  
    }
};

// ===================== BACA TEKANAN (dengan filter) =====================
float readPressure() {
  int raw = analogRead(FSR_PIN);
  fsrBuffer[fsrIndex] = raw;
  fsrIndex = (fsrIndex + 1) % FILTER_SIZE;

  long sum = 0;
  for (int i = 0; i < FILTER_SIZE; i++) sum += fsrBuffer[i];
  int avg = sum / FILTER_SIZE;

  if (avg < 20) return 0.0f;  

  float rFSR = R_FIXED * (4095.0f / (float)avg - 1.0f);
  if (rFSR < MIN_RFSR) rFSR = MIN_RFSR;

  return PRESSURE_CONST / rFSR;
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n\n=== ESP1 HELM — FINAL VERSION ===");

  pinMode(LED_BLE, OUTPUT);
  digitalWrite(LED_BLE, LOW);

  // --- ADXL345 ---
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!accel.begin()) {
    Serial.println("ADXL345 TIDAK TERDETEKSI! (tetap lanjut)");
  } else {
    accel.setRange(ADXL345_RANGE_16_G);
    // Kalibrasi gravitasi (50 sample rata-rata)
    float sx = 0, sy = 0, sz = 0;
    for (int i = 0; i < 50; i++) {
      sensors_event_t e;
      accel.getEvent(&e);
      sx += e.acceleration.x;
      sy += e.acceleration.y;
      sz += e.acceleration.z;
      delay(20);
    }
    x_calib = sx / 50.0f;
    y_calib = sy / 50.0f;
    z_calib = sz / 50.0f;
    Serial.println("ADXL345 terdeteksi & kalibrasi selesai");
  }

  // --- BLE ---
  NimBLEDevice::init("ESP1_Helm");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);  

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  NimBLEService* pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(
                        CHARACTERISTIC_UUID,
                        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
                      );

  pService->start();

  NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setAppearance(0x00);
  pAdvertising->start();

  Serial.println("ESP1 HELM SIAP! Menunggu koneksi ESP2 & HP...");
  Serial.println("LED MERAH = Power ON | LED HIJAU = BLE Connected");
}

// ===================== LOOP =====================
void loop() {
  sensors_event_t event;
  accel.getEvent(&event);

  float pressure = readPressure();

  // Hitung tilt terhadap posisi kalibrasi
  float dot = event.acceleration.x * x_calib +
              event.acceleration.y * y_calib +
              event.acceleration.z * z_calib;

  float magCalib = sqrt(x_calib*x_calib + y_calib*y_calib + z_calib*z_calib);
  float magNow   = sqrt(event.acceleration.x*event.acceleration.x +
                       event.acceleration.y*event.acceleration.y +
                       event.acceleration.z*event.acceleration.z);

  float cosAngle = (magCalib > 0 && magNow > 0) ? dot / (magCalib * magNow) : 0;
  cosAngle = constrain(cosAngle, -1.0f, 1.0f);
  float tiltDeg = acos(cosAngle) * 180.0f / PI;

  bool isMoving = (abs(magNow - lastMagnitude) > MOTION_THRESHOLD);
  lastMagnitude = magNow;

  // Kirim data jika ada yang terkoneksi
  if (pServer->getConnectedCount() > 0) {
    snprintf(payload, sizeof(payload), "%.0f|%.1f|%d",
             pressure, tiltDeg, isMoving ? 1 : 0);

    pTxCharacteristic->setValue((uint8_t*)payload, strlen(payload));
    pTxCharacteristic->notify();

    Serial.printf("→ %s  (Clients: %d)\n", payload, pServer->getConnectedCount());
  }

  delay(80); 
}