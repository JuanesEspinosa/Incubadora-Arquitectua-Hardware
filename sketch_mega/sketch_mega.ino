// ============================================================
//  Arduino Mega 2560 Pro Mini — Incubadora
//
//  Sensores:
//    DHT22 #1       → pin 5
//    DHT22 #2       → pin 7
//
//  Pantalla:
//    OLED 0.96" I2C → SDA=pin20, SCL=pin21
//    Direccion I2C: 0x3C (cambiar a 0x3D si no enciende)
//
//  Dimmer TRIAC BTA312:
//    CH1  (gate)    → pin 11
//    SYNC (ZC)      → pin 2
//
//  Ventiladores (ambos DC 12V, fuente externa):
//    Fan 1 PWM  (4 pines): señal PWM → pin 9 (Timer2 ~31kHz)
//                          +12V y GND → fuente externa
//    Fan 2 constante (3 pines): +12V y GND → fuente externa directo
//                               (no requiere pin Arduino)
//
//  Comunicacion:
//    Serial (USB microUSB) → Raspberry Pi a 115200 baud
//    Datos: "D:t1,h1,t2,h2,tp,hp" cada 2s
//           "E:corriente,potencia,estado" cada 5s
//    Comandos entrantes: "1"=bombillo ON  "0"=bombillo OFF
//                        "FAN:XX"=velocidad ventilador 0-100%
//
//  Librerias requeridas:
//    - DHT sensor library (Adafruit)
//    - Adafruit Unified Sensor
//    - Adafruit SSD1306
//    - Adafruit GFX Library
// ============================================================

#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ─── Pines ───────────────────────────────────────────────────
#define LED_PIN    13
#define DHT1_PIN   5
#define DHT2_PIN   7
#define CH1_PIN    11   // gate del TRIAC
#define SYNC_PIN   2    // zero-crossing (INT0)
#define ACS712_PIN A2   // sensor de corriente (tambien detecta estado bombillo)
#define FAN_PWM_PIN   9    // señal PWM fan 1 (Timer2, ~31kHz)
#define FAN1_TACH_PIN 3    // tacómetro fan 1 (INT1)
#define FAN2_TACH_PIN 18   // tacómetro fan 2 (INT5, era TX1)

#define DHT_TYPE   DHT22

// ─── OLED ────────────────────────────────────────────────────
#define SCREEN_W    128
#define SCREEN_H    64
#define OLED_RESET  -1
#define OLED_ADDR   0x3C

// ─── Timings ─────────────────────────────────────────────────
#define INTERVALO_MS    2000UL
#define INTERVALO_ELEC  5000UL
// 60Hz AC: cada semiciclo dura 8333 µs
// dimLevel 100 = maxima potencia (retardo minimo)
// dimLevel 0   = minima potencia (retardo maximo)
#define DELAY_MIN_US  200
#define DELAY_MAX_US  8000

// ─── ACS712 (modelo 5A, 185 mV/A) ────────────────────────────
// Cambiar ACS712_MV_PER_A: 20A→100.0  30A→66.0
#define ACS712_MV_PER_A  185.0f
#define VOLTAJE_RED      110.0f   // V nominal Colombia

// ─── Deteccion estado bombillo (ACS712) ──────────────────────
// Si el bombillo esta ON pero aparece QUEMADO, bajar CORRIENTE_UMBRAL
#define CORRIENTE_UMBRAL  0.05f   // A — ajustar segun el bombillo

DHT dht1(DHT1_PIN, DHT_TYPE);
DHT dht2(DHT2_PIN, DHT_TYPE);
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, OLED_RESET);

unsigned long ultimaLectura = 0;
unsigned long ultimaLecElec = 0;

// ─── ACS712 / LDR — estado electrico ─────────────────────────
int    acsOffset      = 512;   // calibrado en setup()
float  corrienteRMS   = 0.0f;
String estadoBombillo = "OFF";

// ─── Dimmer ──────────────────────────────────────────────────
// dimLevel volatile: se lee en zeroCrossISR y se escribe en el loop
volatile int dimLevel = 100;   // 0-100 (%), arranca en maxima potencia

// ─── Fan PWM ─────────────────────────────────────────────────
int fanSpeed = 0;   // 0-100 (%), arranca apagado

// ─── Tacómetros ──────────────────────────────────────────────
// 2 pulsos por revolución, medidos cada INTERVALO_MS (2s)
// RPM = pulsos × (60 / 2) / 2s = pulsos × 15
volatile unsigned long fan1Pulses = 0;
volatile unsigned long fan2Pulses = 0;

void fan1TachISR() { fan1Pulses++; }
void fan2TachISR() { fan2Pulses++; }

// Cruce por cero: programa Timer1 para disparar el gate tras el retardo de fase.
// De esta forma el disparo es completamente independiente del loop principal,
// evitando parpadeo cuando el loop se bloquea (DHT22, OLED, Serial).
void zeroCrossISR() {
  if (dimLevel == 0) return;

  int phaseDelay = map(dimLevel, 0, 100, DELAY_MAX_US, DELAY_MIN_US);

  TCCR1B = 0;                             // detener Timer1
  TCNT1  = 0;                             // reiniciar contador
  OCR1A  = (uint16_t)(phaseDelay * 2);   // prescaler 8 → 0.5 µs/tick
  TCCR1A = 0;                             // sin salida PWM en pines
  TCCR1B = (1 << WGM12) | (1 << CS11);  // CTC + prescaler 8
  TIMSK1 = (1 << OCIE1A);               // habilitar interrupcion comparador A
}

// Timer1 expira: ha pasado el retardo de fase → disparar gate del TRIAC
ISR(TIMER1_COMPA_vect) {
  TIMSK1 = 0;   // deshabilitar para no re-disparar
  TCCR1B = 0;   // detener Timer1
  digitalWrite(CH1_PIN, HIGH);
  delayMicroseconds(100);
  digitalWrite(CH1_PIN, LOW);
}

// ─── ACS712: calibrar offset (llamar con bombillo apagado) ───
void calibrarACS712() {
  long suma = 0;
  for (int i = 0; i < 200; i++) {
    suma += analogRead(ACS712_PIN);
    delayMicroseconds(100);
  }
  acsOffset = suma / 200;
  Serial.print("[ACS712] Offset: "); Serial.println(acsOffset);
}

// ─── ACS712: corriente RMS en 1 ciclo de 60Hz (100 muestras) ─
float medirCorrienteRMS() {
  long suma = 0;
  const int N = 100;
  for (int i = 0; i < N; i++) {
    int raw = analogRead(ACS712_PIN) - acsOffset;
    suma += (long)raw * raw;
    delayMicroseconds(167);   // 100 muestras × 167 µs ≈ 16.7 ms = 1 ciclo
  }
  float rmsADC = sqrt((float)suma / N);
  return rmsADC * (5.0f / 1024.0f) / (ACS712_MV_PER_A / 1000.0f);
}

// ─── Lectura electrica: corriente + LDR + estado bombillo ────
void leerElectrico() {
  corrienteRMS = medirCorrienteRMS();
  float potencia = corrienteRMS * VOLTAJE_RED;

  if (dimLevel == 0) {
    estadoBombillo = "OFF";
  } else if (corrienteRMS >= CORRIENTE_UMBRAL) {
    estadoBombillo = "ON";
  } else {
    estadoBombillo = "QUEMADO";
  }

  Serial.print("[ELEC] I="); Serial.print(corrienteRMS, 2); Serial.print("A");
  Serial.print("  P="); Serial.print(potencia, 1); Serial.print("W");
  Serial.print("  Estado="); Serial.println(estadoBombillo);

  char bufI[8], bufP[8];
  dtostrf(corrienteRMS, 4, 2, bufI);
  dtostrf(potencia,     5, 1, bufP);
  Serial.print("E:"); Serial.print(bufI); Serial.print(",");
  Serial.print(bufP); Serial.print(",");
  Serial.println(estadoBombillo);
}

// ─── Utilidad: float → string seguro en AVR ─────────────────
void fStr(float val, char* buf) {
  if (isnan(val)) {
    strcpy(buf, " ---");
  } else {
    dtostrf(val, 4, 1, buf);
  }
}

// ─── Animacion de inicio ─────────────────────────────────────
void animacionInicio() {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(4, 4);
  display.print("Incubadora");
  display.display();
  delay(600);

  display.setTextSize(1);
  display.setCursor(22, 50);
  display.print("Iniciando...");
  display.display();
  delay(300);

  for (int w = 0; w <= 120; w += 2) {
    display.drawRect(4, 36, 120, 8, SSD1306_WHITE);
    display.fillRect(4, 36, w, 8, SSD1306_WHITE);
    display.display();
    delay(14);
  }

  delay(200);
  display.invertDisplay(true);  delay(120);
  display.invertDisplay(false); delay(120);
  display.invertDisplay(true);  delay(80);
  display.invertDisplay(false);

  display.clearDisplay();
  display.display();
  delay(300);
}

// ─── Pantalla principal ──────────────────────────────────────
void mostrarEnPantalla(float t1, float h1, float t2, float h2,
                       float tProm, float hProm) {
  char t1s[8], h1s[8], t2s[8], h2s[8], tPs[8], hPs[8];
  fStr(t1, t1s);    fStr(h1, h1s);
  fStr(t2, t2s);    fStr(h2, h2s);
  fStr(tProm, tPs); fStr(hProm, hPs);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(22, 0);
  display.print("Incubadora");

  display.setCursor(0, 12);
  display.print("S1:");
  display.print(t1s); display.print("C ");
  display.print(h1s); display.print("%");

  display.setCursor(0, 22);
  display.print("S2:");
  display.print(t2s); display.print("C ");
  display.print(h2s); display.print("%");

  display.drawLine(0, 32, 127, 32, SSD1306_WHITE);

  display.setCursor(0, 36);
  display.print("Temp: "); display.print(tPs); display.print(" C");

  display.setCursor(0, 48);
  display.print("Hum:  "); display.print(hPs); display.print(" %");

  display.display();
}

// ─── Sensores ────────────────────────────────────────────────
void leerSensores() {
  float t1 = dht1.readTemperature();
  float h1 = dht1.readHumidity();
  float t2 = dht2.readTemperature();
  float h2 = dht2.readHumidity();

  float tSum = 0, hSum = 0;
  int   tCnt = 0, hCnt = 0;
  if (!isnan(t1)) { tSum += t1; tCnt++; }
  if (!isnan(t2)) { tSum += t2; tCnt++; }
  if (!isnan(h1)) { hSum += h1; hCnt++; }
  if (!isnan(h2)) { hSum += h2; hCnt++; }

  float tProm = (tCnt > 0) ? tSum / tCnt : NAN;
  float hProm = (hCnt > 0) ? hSum / hCnt : NAN;

  Serial.print("[S1] T="); Serial.print(t1); Serial.print("C H="); Serial.println(h1);
  Serial.print("[S2] T="); Serial.print(t2); Serial.print("C H="); Serial.println(h2);
  Serial.print("[Prom] T="); Serial.print(tProm); Serial.print("C H="); Serial.println(hProm);

  // Formato: D:t1,h1,t2,h2,tp,hp  (dtostrf: 4 chars, 1 decimal)
  char bt1[8], bh1[8], bt2[8], bh2[8], btp[8], bhp[8];
  fStr(t1, bt1); fStr(h1, bh1);
  fStr(t2, bt2); fStr(h2, bh2);
  fStr(tProm, btp); fStr(hProm, bhp);
  Serial.print("D:"); Serial.print(bt1); Serial.print(",");
  Serial.print(bh1); Serial.print(",");
  Serial.print(bt2); Serial.print(",");
  Serial.print(bh2); Serial.print(",");
  Serial.print(btp); Serial.print(",");
  Serial.println(bhp);

  // Calcular RPM de ambos tacómetros (2 pulsos/rev, ventana de 2s)
  noInterrupts();
  unsigned long p1 = fan1Pulses; fan1Pulses = 0;
  unsigned long p2 = fan2Pulses; fan2Pulses = 0;
  interrupts();

  int rpm1 = p1 * 15;
  int rpm2 = p2 * 15;

  Serial.print("[FAN] RPM1="); Serial.print(rpm1);
  Serial.print("  RPM2="); Serial.println(rpm2);
  Serial.print("F:"); Serial.print(rpm1); Serial.print(","); Serial.println(rpm2);

  mostrarEnPantalla(t1, h1, t2, h2, tProm, hProm);
}

// ─── Setup / Loop ────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(CH1_PIN, OUTPUT);
  digitalWrite(CH1_PIN, LOW);
  pinMode(SYNC_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SYNC_PIN), zeroCrossISR, RISING);

  // Fan PWM: Timer2 prescaler 1 → ~31kHz (compatible con fans 4-pin 25kHz)
  TCCR2B = (TCCR2B & B11111000) | B00000001;
  pinMode(FAN_PWM_PIN, OUTPUT);
  analogWrite(FAN_PWM_PIN, 0);

  // Tacómetros: pull-up interno, disparar en FALLING (pulso open-collector)
  pinMode(FAN1_TACH_PIN, INPUT_PULLUP);
  pinMode(FAN2_TACH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FAN1_TACH_PIN), fan1TachISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(FAN2_TACH_PIN), fan2TachISR, FALLING);

  dht1.begin();
  dht2.begin();

  calibrarACS712();

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[MEGA] ERROR: OLED no encontrado.");
    while (true);
  }

  animacionInicio();
  Serial.println("[MEGA] Listo. Bombillo al 100%, Fan apagado");
}

void loop() {
  // ── Comandos desde Raspberry Pi via USB ──
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) {
      Serial.print("[MEGA] Cmd: "); Serial.println(cmd);
      if (cmd == "1") {
        dimLevel = 100;
        digitalWrite(LED_PIN, HIGH);
      } else if (cmd == "0") {
        dimLevel = 0;
        digitalWrite(LED_PIN, LOW);
      } else if (cmd.startsWith("DIM:")) {
        int pct = cmd.substring(4).toInt();
        pct = constrain(pct, 0, 100);
        dimLevel = pct;
        digitalWrite(LED_PIN, pct > 0 ? HIGH : LOW);
        Serial.print("[DIM] Nivel: "); Serial.print(pct); Serial.println("%");
      } else if (cmd.startsWith("FAN:")) {
        int pct = cmd.substring(4).toInt();
        pct = constrain(pct, 0, 100);
        fanSpeed = pct;
        analogWrite(FAN_PWM_PIN, map(pct, 0, 100, 0, 255));
        Serial.print("[FAN] Velocidad: "); Serial.print(pct); Serial.println("%");
      }
    }
  }

  // ── Lectura de sensores cada 2 segundos ──
  if (millis() - ultimaLectura >= INTERVALO_MS) {
    ultimaLectura = millis();
    leerSensores();
  }

  // ── Lectura electrica (ACS712 + LDR) cada 5 segundos ──
  if (millis() - ultimaLecElec >= INTERVALO_ELEC) {
    ultimaLecElec = millis();
    leerElectrico();
  }
}
