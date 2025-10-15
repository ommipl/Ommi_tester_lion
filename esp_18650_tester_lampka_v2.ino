/* 18650 Tester (Rw freeze + mAh + Cutoff) – v2.1 – ESP32-C3 + OLED (I2C 0x3C)
 * Baza: Ommi v2.0 (layout + splash), dodane: cutoff 3.00 V (konfigurowalne).
 *
 * OLED layout: V(0,0) | A(0,16) | mAh(0,32) | Rw(0,48) ; małe V0 (84,0)
 * Start: MOSFET OFF → pomiar V0 (~500 ms) → MOSFET ON → po 3 s jednorazowy Rw (uśredniony) → mAh integracja
 * Cutoff: gdy Vbat ≤ V_CUTOFF przez CUTOFF_HOLD_MS → MOSFET OFF (ESP+OLED zostają)
 *
 * Piny (ESP32-C3):
 *  OLED: SDA=GPIO8, SCL=GPIO9
 *  ADC_VBAT=GPIO0 (dzielnik 150k/100k + 100nF..1uF do GND + ~100Ω szereg)
 *  ADC_ISHUNT=GPIO1 (Vshunt: 100..330Ω szereg + 1..2.2uF do GND przy pinie)
 *  MOSFET (IRLZ44M, low-side): GATE=GPIO10 przez 100Ω, pulldown ≥10k do GND; HIGH=ON
 *
 * HW tipy: linie Kelvin ze shuntu do ADC, RC przy pinach ADC.
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ===== PINY =====
#define PIN_ADC_VBAT    0
#define PIN_ADC_ISHUNT  1
#define PIN_SDA         8
#define PIN_SCL         9
#define PIN_MOSFET     10   // HIGH=ON, LOW=OFF

// ===== OLED =====
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ===== PARAMETRY USERA =====
const double V_CUTOFF         = 3.00;   // <-- PRÓG ODCIĘCIA (V). Zmieniasz tutaj.
const uint32_t CUTOFF_HOLD_MS = 1500;   // ile ms poniżej progu, by odciąć (anty-szum)

// ===== STAŁE POMIAROWE =====
const double R1 = 150000.0;                 // dzielnik: B+ -> R1 -> (ADC) -> R2 -> B−
const double R2 = 100000.0;
const double DIV_SCALE = (R1 + R2) / R2;    // 2.5

// Shunt użytkownika:
const double RSHUNT = 0.515;                // Ω (≥1 W)

// ADC – ESP32-C3
const adc_attenuation_t ATTEN_VBAT  = ADC_11db; // ~0..3.2V
const adc_attenuation_t ATTEN_ISHNT = ADC_6db;  // ~0..2.2V

// Próbkowanie/UI
const int      AVG_N            = 8;      // próbki na pojedynczy pomiar VI
const uint16_t UI_REFRESH_MS    = 200;    // odświeżanie ekranu

// Rw (jednorazowy, po 3 s, z uśrednieniem wielu szybkich pomiarów)
const uint32_t RW_DELAY_MS      = 3000;   // moment zatrzaśnięcia Rw po ON
const int      RW_AVG_SAMPLES   = 12;     // ile próbek uśredniamy do jednego wyniku
const uint16_t RW_SAMPLE_GAP_MS = 20;     // odstęp między próbkami uśredniania
const double   I_MIN_VALID      = 0.010;  // A – unikaj dzielenia przez (prawie) zero
const double   RW_MAX_OHM       = 0.90;   // limit bezpieczeństwa (900 mΩ)

// ===== ZMIENNE =====
double V0_ref       = NAN;    // V bez obciążenia (średnia ~500 ms)
double V_live       = NAN;    // V pod obciążeniem (bieżące)
double I_live       = NAN;    // A pod obciążeniem (bieżące)
double Rw_frozen_m  = NAN;    // mΩ – jednorazowo obliczone i zamrożone
bool   lampOn       = false;
uint32_t lampOn_t0  = 0;

// mAh integracja
double mAh         = 0.0;
uint32_t lastIntMs = 0;

// UI timer
uint32_t lastUiMs  = 0;

// Cutoff
bool cutoffDone    = false;
uint32_t belowT0   = 0;

// ===== POMOCNICZE =====
static inline void lamp_set(bool on){
  lampOn = on;
  digitalWrite(PIN_MOSFET, on ? HIGH : LOW);
}

static void readVI_once(double &Vbat, double &I){
  analogSetPinAttenuation(PIN_ADC_VBAT,  ATTEN_VBAT);
  analogSetPinAttenuation(PIN_ADC_ISHUNT, ATTEN_ISHNT);

  uint32_t sumVmv = 0, sumImv = 0;
  for(int i=0;i<AVG_N;i++){
    sumVmv += analogReadMilliVolts(PIN_ADC_VBAT);
    sumImv += analogReadMilliVolts(PIN_ADC_ISHUNT);
    delayMicroseconds(300);
  }
  const double Vadc = (sumVmv / (double)AVG_N) / 1000.0; // V na pinie
  const double Vsh  = (sumImv / (double)AVG_N) / 1000.0; // V na shuncie

  Vbat = Vadc * DIV_SCALE;  // V ogniwa
  I    = Vsh / RSHUNT;      // A
}

static void integrate_mAh(double I){
  uint32_t now = millis();
  if(lastIntMs == 0){ lastIntMs = now; return; }
  double dt_h = (now - lastIntMs) / 3600000.0; // ms -> h
  lastIntMs = now;
  if(lampOn && !cutoffDone){
    mAh += (I * 1000.0) * dt_h; // A -> mA*h
  }
}

static void checkCutoff(double Vbat){
  if(cutoffDone) return;
  uint32_t now = millis();
  if(Vbat <= V_CUTOFF){
    if(belowT0 == 0) belowT0 = now;
    if(now - belowT0 >= CUTOFF_HOLD_MS){
      cutoffDone = true;
      lamp_set(false); // odetnij lampkę; ESP+OLED zostają
    }
  } else {
    belowT0 = 0;
  }
}

// Jednorazowe wyznaczenie Rw po 3 s – uśrednianie RW_AVG_SAMPLES pomiarów
static void freeze_Rw_once(){
  if(!isnan(Rw_frozen_m)) return;                    // już policzone
  if(!lampOn || millis() - lampOn_t0 < RW_DELAY_MS) return;
  if(isnan(V0_ref)) return;

  double acc = 0.0;
  int good = 0;

  for(int k=0; k<RW_AVG_SAMPLES; ++k){
    double V,I;
    readVI_once(V, I);
    if(I > I_MIN_VALID){
      double rw = (V0_ref - V) / I;                 // Ω
      if(rw >= 0.0 && rw <= RW_MAX_OHM){
        acc += rw;
        good++;
      }
    }
    delay(RW_SAMPLE_GAP_MS);
  }

  if(good > 0){
    double rw_avg = acc / (double)good;             // Ω
    Rw_frozen_m = rw_avg * 1000.0;                  // mΩ
  } else {
    Rw_frozen_m = NAN;                              // brak sensownych próbek
  }
}

// ===== UI =====
static void drawScreen(){
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);

  // Linia 1: V @ (0,0)
  display.setCursor(0,0);
  display.print("V ");
  if(isnan(V_live)) display.print("--.--");
  else display.print(String((float)V_live, 2));

  // Linia 2: A @ (0,16)
  display.setCursor(0,16);
  display.print("A ");
  if(isnan(I_live)) display.print("-.---");
  else display.print(String((float)I_live, 3));

  // Linia 3: mAh @ (0,32)
  display.setCursor(0,32);
  display.print("mAh ");
  display.print((long)lround(mAh));

  // Linia 4: Rw (mΩ) @ (0,48) – ZAMROŻONE
  display.setCursor(0,48);
  display.print("Rw ");
  if(isnan(Rw_frozen_m)) display.print("--");
  else {
    int rw_int_m = (int)lround(Rw_frozen_m);
    if (rw_int_m > (int)lround(RW_MAX_OHM * 1000.0)) rw_int_m = (int)lround(RW_MAX_OHM * 1000.0);
    display.print(rw_int_m);
    display.print("m"); // mΩ
  }

  // Małe V0 @ (84,0)
  display.setTextSize(1);
  display.setCursor(84, 0);
  display.print("V0 ");
  if(isnan(V0_ref)) display.print("--");
  else display.print(String((float)V0_ref, 2));

  display.display();
}

// ===== SETUP =====
void setup(){
  pinMode(PIN_MOSFET, OUTPUT);
  lamp_set(false); // OFF zanim ruszy I2C/OLED

  Wire.begin(PIN_SDA, PIN_SCL);

  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);
  display.println("18650 Test");
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(40,30);
  display.println("Ommi");
  display.setTextSize(1);
  display.setCursor(36,54);
  display.println("Ommi v2.0");
  display.display();
  delay(1000);

  // --- Pomiar V0 bez obciążenia (uśrednianie ~500 ms) ---
  {
    const uint32_t window_ms = 500;
    uint32_t t0 = millis();
    double acc = 0.0; int n=0;
    while(millis() - t0 < window_ms){
      double Vtmp, Itmp;
      readVI_once(Vtmp, Itmp); // Itmp nieważny (ESP poza shuntem)
      acc += Vtmp; n++;
    }
    V0_ref = (n>0) ? (acc / (double)n) : NAN;
  }

  // --- Start obciążenia i start integracji mAh ---
  lamp_set(true);
  lampOn_t0 = millis();
  lastIntMs = millis();

  // pierwszy odczyt pod obciążeniem (dla UI startowego)
  readVI_once(V_live, I_live);
  drawScreen();
}

// ===== LOOP =====
void loop(){
  // bieżący pomiar V/I
  double V, I;
  readVI_once(V, I);
  V_live = V;
  I_live = I;

  // integracja mAh (tylko gdy ON i bez cutoff)
  integrate_mAh(I);

  // cutoff (odcięcie lampki przy niskim napięciu)
  checkCutoff(V_live);

  // jednorazowe zamrożenie Rw po 3 s (z uśrednieniem wielu próbek)
  freeze_Rw_once();

  // UI co ~200 ms
  static uint32_t lastUi = 0;
  if(millis() - lastUi >= UI_REFRESH_MS){
    lastUi = millis();
    drawScreen();
  }
}
