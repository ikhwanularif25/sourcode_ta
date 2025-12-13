#define FSR_PIN 0
#define R_FIXED 10000.0   // resistor tetap kamu (10 kΩ)

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("=== KALIBRASI FSR ===");
  Serial.println("Letakkan beban di atas FSR, lalu ketik beratnya (gram) di Serial Monitor");
  Serial.println("Ketik 0 untuk selesai\n");
}

void loop() {
  if (Serial.available()) {
    float berat_gram = Serial.parseFloat();
    if (berat_gram <= 0) {
      Serial.println("Kalibrasi selesai!");
      while(1) delay(1000);
    }

    // Baca ADC 20 kali lalu rata-rata (biar stabil)
    long sum = 0;
    for(int i=0; i<20; i++) {
      sum += analogRead(FSR_PIN);
      delay(50);
    }
    int adc = sum / 20;

    if (adc < 50) {
      Serial.println("Tekanan terlalu kecil / FSR tidak tertekan!");
      return;
    }

    float voltage = adc * (3.3 / 4095.0);
    float rFSR = R_FIXED * ((3.3 / voltage) - 1.0);

    // Konversi gram → Pascal (1 gram ≈ 0.00981 N, luas FSR ≈ 1 cm² = 0.0001 m²)
    float tekanan_Pa = (berat_gram * 9.81) / 0.0001;   // ≈ berat_gram * 98100

    float KONSTANTA = tekanan_Pa * rFSR;

    Serial.printf("Berat: %.0f g → ADC: %d → Rfsr: %.0f Ω → Tekanan: %.0f Pa → KONSTANTA = %.2f\n\n",
                  berat_gram, adc, rFSR, tekanan_Pa, KONSTANTA);

    Serial.println("Letakkan beban berikutnya, lalu ketik beratnya (gram):");
  }
}