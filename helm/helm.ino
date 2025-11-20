#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_Sensor.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// --- Pengaturan Pin ---
#define FSR_PIN 0
#define SDA_PIN 8
#define SCL_PIN 9

// --- Pengaturan ESP-NOW ---
// Ganti dengan alamat MAC ESP2 (dapatkan dari Serial Monitor ESP2)
uint8_t broadcastAddress[] = {0x78, 0x21, 0x84, 0xDB, 0x90, 0x34}; // UPDATE THIS!

// --- Pengaturan BLE ---
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;

// --- Struktur Data Komunikasi untuk ESP-NOW ---
typedef struct struct_message {
    float pressure;
    float tilt;
    bool is_moving;
} struct_message;

struct_message sensorReadings;
esp_now_peer_info_t peerInfo;

// --- Objek & Variabel Sensor ---
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
float x_calib = 0, y_calib = 0, z_calib = 0;
float lastAccelMagnitude = 0;
const float MOTION_THRESHOLD = 4.0;
const int filterWindow = 5;
int adcValues[filterWindow];
int adcIndex = 0;
#define R_FIXED 10000.0
#define MIN_RFSR 100.0
#define PI 3.14159265358979323846

// --- Fungsi Baca Tekanan ---
float readPressure() {
  int adcRaw = analogRead(FSR_PIN);
  adcValues[adcIndex] = adcRaw;
  adcIndex = (adcIndex + 1) % filterWindow;
  float sum = 0;
  for (int i = 0; i < filterWindow; i++) { sum += adcValues[i]; }
  int adcValue = sum / filterWindow;
  if (adcValue < 10) { return 0.0; }
  float rFSR = R_FIXED * (4095.0 / adcValue - 1.0);
  if (rFSR < MIN_RFSR) rFSR = MIN_RFSR;
  const float KALIBRASI_KONSTANTA = 5440000009.0; // SESUAIKAN DENGAN KALIBRASI ANDA
  float pressurePa = KALIBRASI_KONSTANTA / rFSR;
  if (pressurePa > 39370.0) pressurePa = pressurePa;
  return pressurePa;
}

// --- Callback saat data ESP-NOW terkirim ---
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.print("Status Pengiriman ESP-NOW: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Sukses" : "Gagal");
}

// --- Callback untuk koneksi BLE ---
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    Serial.println("BLE Client Terhubung");
  }
  void onDisconnect(BLEServer* pServer) {
    Serial.println("BLE Client Terputus, Restart Advertising");
    BLEDevice::startAdvertising();
  }
};

void setup() {
  Serial.begin(115200);
  
  // Inisialisasi Sensor
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!accel.begin()) { 
    Serial.println("ADXL345 error. Periksa kabel."); 
    while (1); 
  }
  accel.setRange(ADXL345_RANGE_16_G);
  delay(1000);
  sensors_event_t event;
  accel.getEvent(&event);
  x_calib = event.acceleration.x;
  y_calib = event.acceleration.y;
  z_calib = event.acceleration.z;
  lastAccelMagnitude = sqrt(pow(x_calib, 2) + pow(y_calib, 2) + pow(z_calib, 2));

  // Inisialisasi BLE
  BLEDevice::init("ESP1_Helm");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService* pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCharacteristic->addDescriptor(new BLE2902());
  pService->start();
  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06); // Fungsi yang membantu koneksi iPhone
  BLEDevice::startAdvertising();
  Serial.println("BLE Server Aktif, Menunggu Koneksi...");

  // Inisialisasi ESP-NOW
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) { 
    Serial.println("Error initializing ESP-NOW"); 
    return; 
  }
  
  esp_now_register_send_cb(OnDataSent);
  
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;  
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) { 
    Serial.println("Gagal pairing dengan ESP2"); 
    return; 
  }

  Serial.println("ESP1 HELM - PENGIRIM ESP-NOW & BLE AKTIF");
}

void loop() {
  // 1. Baca semua data sensor
  sensors_event_t event;
  accel.getEvent(&event);
  float pressure = readPressure();
  
  // Hitung dot product dan magnitude
  float dot_product = event.acceleration.x * x_calib + event.acceleration.y * y_calib + event.acceleration.z * z_calib;
  float magnitude_calib = sqrt(pow(x_calib, 2) + pow(y_calib, 2) + pow(z_calib, 2));
  float magnitude_current = sqrt(pow(event.acceleration.x, 2) + pow(event.acceleration.y, 2) + pow(event.acceleration.z, 2));
  
  // Hindari pembagian dengan nol
  float tilt_input = (magnitude_calib > 0 && magnitude_current > 0) ? 
                     dot_product / (magnitude_calib * magnitude_current) : 0.0;
  
  // Gunakan constrain untuk membatasi nilai antara -1.0 dan 1.0
  tilt_input = constrain(tilt_input, -1.0, 1.0);
  float tilt = acos(tilt_input) * 180.0 / PI;
  
  bool isMoving = (abs(magnitude_current - lastAccelMagnitude) > MOTION_THRESHOLD);
  lastAccelMagnitude = magnitude_current;

  // 2. Masukkan data ke dalam struct untuk ESP-NOW
  sensorReadings.pressure = pressure;
  sensorReadings.tilt = tilt;
  sensorReadings.is_moving = isMoving;
  
  // 3. Kirim data ke ESP2 via ESP-NOW
  esp_err_t result = esp_now_send(broadcastAddress, (uint8_t *) &sensorReadings, sizeof(sensorReadings));
  
  Serial.printf("Mengirim ke ESP2: P=%.0f, T=%.1f, M=%d -> ", pressure, tilt, isMoving);
  Serial.println(result == ESP_OK ? "OK" : "Gagal");

  // 4. Kirim data ke aplikasi Flutter via BLE
  if (pCharacteristic != nullptr) {
    String data = String(pressure, 0) + "|" + String(tilt, 1) + "|" + String(isMoving ? "1" : "0");
    pCharacteristic->setValue(data.c_str());
    pCharacteristic->notify();
    Serial.println("Mengirim ke Flutter App via BLE: " + data);
  }

  delay(500);
}