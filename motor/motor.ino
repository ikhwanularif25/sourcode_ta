#include <esp_now.h>
#include <WiFi.h>
#include <algorithm>

// --- Pengaturan Pin ---
const int RELAY_PIN = 26;
const int BUZZER_PIN = 25;

// --- Struktur Data Komunikasi ---
typedef struct struct_message {
    float pressure;
    float tilt;
    bool is_moving;
} struct_message;

struct_message incomingReadings;

// --- Variabel Status ---
bool isHelmetMoving = false;
unsigned long lastPacketReceivedTime = 0;

// ======================================================================
// --- IMPLEMENTASI FUZZY LOGIC DALAM C++ ---
// ======================================================================
double triangular(double v, double a, double b, double c) { return std::max(0.0, std::min((v - a) / (b - a), (c - v) / (c - b))); }
double trapezoidLow(double v, double a, double b) { return std::max(0.0, std::min(1.0, (b - v) / (b - a))); }
double trapezoidHigh(double v, double a, double b) { return std::max(0.0, std::min(1.0, (v - a) / (b - a))); }
int getHelmetStatus(float pressure, float tilt) {
    double pRendah=trapezoidLow(pressure,0,500), pSedang=triangular(pressure,400,750,1100), pTinggi=trapezoidHigh(pressure,1000,1200);
    double tDatar=trapezoidLow(tilt,0,20), tMiring=triangular(tilt,10,25,35), tSangatMiring=trapezoidHigh(tilt,30,90);
    double r1=std::min(pRendah,tDatar), r2=std::min(pRendah,tMiring), r3=std::min(pRendah,tSangatMiring), r4=std::min(pSedang,tDatar), r5=std::min(pSedang,tMiring), r6=std::min(pSedang,tSangatMiring), r7=std::min(pTinggi,tDatar), r8=std::min(pTinggi,tMiring), r9=std::min(pTinggi,tSangatMiring);
    double yTidakTerpasang = std::max({r1, r2, r3, r6, r9}), yLonggar = std::max(r4, r5), yTerpasang = std::max(r7, r8);
    if (yTerpasang > yLonggar && yTerpasang > yTidakTerpasang) return 1; // Terpasang
    if (yLonggar > yTerpasang && yLonggar > yTidakTerpasang) return 2; // Longgar
    return 3; // Tidak Terpasang
}

// --- Fungsi Buzzer ---
void buzzerNotWorn() { for (int i = 0; i < 3; i++) { tone(BUZZER_PIN, 2500); delay(100); noTone(BUZZER_PIN); delay(100); } }
void buzzerLoose() { tone(BUZZER_PIN, 2000); delay(500); noTone(BUZZER_PIN); delay(500); }

// --- Callback ESP-NOW ---
void OnDataRecv(const esp_now_recv_info * info, const uint8_t *incomingData, int len) {
  memcpy(&incomingReadings, incomingData, sizeof(incomingReadings));
  lastPacketReceivedTime = millis();
  isHelmetMoving = incomingReadings.is_moving;
}

void setup() {
  Serial.begin(115200);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  
  digitalWrite(RELAY_PIN, LOW); // Kondisi awal: relay mati (arus ke koil terputus)
  noTone(BUZZER_PIN);

  WiFi.mode(WIFI_STA);
  delay(100);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }
  
  esp_now_register_recv_cb(OnDataRecv);

  Serial.println("=========================================");
  Serial.println("ESP2 MOTOR - PENERIMA ESP-NOW AKTIF");
  Serial.print("### ALAMAT MAC ESP2 INI: ");
  Serial.println(WiFi.macAddress());
  Serial.println("### CATAT ALAMAT INI UNTUK KODE ESP1! ###");
  Serial.println("=========================================");
}

// ==========================================================
// --- FUNGSI ATURAN DIPERBARUI UNTUK LOGIKA NORMALLY OPEN (NO) ---
// ==========================================================
void applyRules() {
  int helmetStatus = 3;
  if (millis() - lastPacketReceivedTime > 3000) { 
    isHelmetMoving = false;
  } else {
    helmetStatus = getHelmetStatus(incomingReadings.pressure, incomingReadings.tilt);
  }

  Serial.printf("Data Diterima: P=%.0f, T=%.1f, Bergerak=%s -> Status Fuzzy=%d\n", incomingReadings.pressure, incomingReadings.tilt, isHelmetMoving ? "YA" : "TIDAK", helmetStatus);

  if (!isHelmetMoving) { // KONDISI MOTOR DIAM
    if (helmetStatus == 3) { // Tidak terpasang
      Serial.println("AKSI: Diam, Tidak Terpasang -> Buzzer ON, Relay OFF (Mesin Mati)"); 
      buzzerNotWorn(); 
      digitalWrite(RELAY_PIN, LOW); // PERUBAHAN: LOW untuk MEMATIKAN mesin
    } else if (helmetStatus == 2) { // Longgar
      Serial.println("AKSI: Diam, Longgar -> Buzzer ON, Relay ON (Mesin Nyala)"); 
      buzzerLoose(); 
      digitalWrite(RELAY_PIN, HIGH); // PERUBAHAN: HIGH untuk MENYALAKAN mesin
    } else { // Terpasang (status 1)
      Serial.println("AKSI: Diam, Terpasang -> Aman, Relay ON (Mesin Nyala)"); 
      noTone(BUZZER_PIN); 
      digitalWrite(RELAY_PIN, HIGH); // PERUBAHAN: HIGH untuk MENYALAKAN mesin
    }
  } else { // KONDISI MOTOR BERGERAK
    // PENTING: Saat bergerak, relay HARUS SELALU HIGH agar mesin tetap menyala
    digitalWrite(RELAY_PIN, HIGH); 
    
    if (helmetStatus == 3) { Serial.println("AKSI: Bergerak, Tdk Terpasang -> Buzzer ON"); buzzerNotWorn(); }
    else if (helmetStatus == 2) { Serial.println("AKSI: Bergerak, Longgar -> Buzzer ON"); buzzerLoose(); }
    else { Serial.println("AKSI: Bergerak, Terpasang -> Aman"); noTone(BUZZER_PIN); }
  }
}

void loop() {
  applyRules();
  delay(500);
}