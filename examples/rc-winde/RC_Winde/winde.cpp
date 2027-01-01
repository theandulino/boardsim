/*
  RC-Winden-Steuerung 2S-4S  -  Firmware 1.0
  Platine: RC-Winde Rev 1.0 (ESP32-C3-WROOM-02, 2x IFX007T, RX470-4 433,92 MHz)

  Arduino IDE: Boardpaket "esp32" 3.x, Board "ESP32C3 Dev Module",
               "USB CDC On Boot" = Enabled. Keine Zusatzbibliothek noetig.

  Fernbedienung anlernen:
    LERN 2 s halten -> LED blinkt schnell -> Taste A druecken (Seil EIN)
    -> LED blinkt langsam -> Taste B druecken (Seil AUS) -> LED leuchtet 2 s
  LERN 8 s halten: angelernte Tasten loeschen.

  Serielle Konsole (115200): "hilfe" eingeben.
*/
#include <Arduino.h>
#include <Preferences.h>

// ---------- Pins (wie im Schaltplan) ----------
const int P_IA = 0, P_IB = 1, P_SW_OUT = 2, P_VBAT = 3, P_LIMIT = 4;
const int P_PWMA = 5, P_PWMB = 6, P_EN = 7, P_SW_IN = 8, P_LEARN = 9;
const int P_RF = 10, P_RC = 20, P_LED = 21;

// ---------- Einstellungen (per Konsole aenderbar, werden gespeichert) ----------
struct Cfg {
  float vMax = 11.1;     // maximale mittlere Motorspannung [V]
  float iMax = 5.0;      // Abschaltstrom [A]  -> an die eigene Winde anpassen!
  uint16_t tStall = 400; // so lange darf iMax ueberschritten sein [ms]
  uint16_t tMax = 60;    // maximale Laufzeit am Stueck [s]
  float cellMin = 3.3;   // Unterspannung je Zelle [V]
  bool limit = false;    // Endschalter benutzen (Kontakt schliesst = Haken eingezogen)
  bool invert = false;   // Drehrichtung tauschen
  bool rc = false;       // RC-Empfaenger-Eingang J5 benutzen
  uint32_t codeIn = 0, codeOut = 0;
} cfg;
Preferences prefs;

const uint32_t RF_TIMEOUT = 250;   // ms ohne gueltiges Telegramm -> Stopp
const int PWM_HZ = 18000, PWM_BITS = 10, PWM_FULL = 1023;
const float K_ILIS = 19500.0, R_IS = 1000.0;   // Strommessung IFX007T (+/- ca. 25 %)
const float DIV = (100.0 + 15.0) / 15.0;

enum Dir { STOP = 0, IN = 1, OUT = 2 };
enum Fault { F_NONE, F_STALL, F_LOWBAT, F_TIME, F_OVERVOLT };
const char *faultTxt[] = {"ok", "Ueberstrom/blockiert", "Akku leer", "Zeitlimit", "Spannung zu hoch"};

Dir running = STOP;
Fault fault = F_NONE;
float duty = 0, vbat = 0, amps = 0, offA = 0, offB = 0;
int cells = 0;
bool waitRelease = true;    // nach Start/Fehler muss erst alles losgelassen werden
uint32_t tStart = 0, tOver = 0, tLow = 0;

// ---------- 433-MHz-Dekoder (EV1527 / PT2262, 24 Bit) ----------
volatile uint32_t rfCode = 0, rfCount = 0;
void IRAM_ATTR rfIsr() {
  static uint32_t last = 0, hi = 0, code = 0, prev = 0, prevT = 0;
  static uint8_t bits = 0;
  static bool sync = false;
  uint32_t now = micros(), d = now - last;
  last = now;
  if (digitalRead(P_RF)) {           // steigende Flanke: d = Low-Zeit
    uint32_t lo = d;
    if (hi >= 80 && hi <= 900 && lo > hi * 20 && lo < hi * 45) {   // Sync 1:31
      if (sync && bits == 24) {
        if (code == prev && code && now - prevT < 200000) { rfCode = code; rfCount = rfCount + 1; }
        prev = code; prevT = now;    // erst das zweite gleiche Telegramm zaehlt
      }
      sync = true; bits = 0; code = 0;
    } else if (sync) {
      uint32_t sum = hi + lo;
      if (sum < 400 || sum > 4000 || bits >= 24) { sync = false; }
      else if (hi * 2 < lo) { code <<= 1; bits++; }
      else if (lo * 2 < hi) { code = (code << 1) | 1; bits++; }
      else sync = false;
    }
  } else hi = d;                     // fallende Flanke: d = High-Zeit
}
bool rfGet(uint32_t &c) {
  static uint32_t seen = 0;
  noInterrupts(); uint32_t n = rfCount; c = rfCode; interrupts();
  if (n == seen) return false;
  seen = n; return true;
}

// ---------- RC-Empfaenger (Servo-Impuls, durch Q2 invertiert) ----------
volatile uint32_t rcUs = 0, rcAt = 0;
void IRAM_ATTR rcIsr() {
  static uint32_t t0 = 0;
  uint32_t now = micros();
  if (!digitalRead(P_RC)) t0 = now;
  else { uint32_t w = now - t0; if (w > 800 && w < 2200) { rcUs = w; rcAt = millis(); } }
}

// ---------- Motor ----------
void pwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(P_PWMA, PWM_HZ, PWM_BITS); ledcAttach(P_PWMB, PWM_HZ, PWM_BITS);
#else
  ledcSetup(0, PWM_HZ, PWM_BITS); ledcSetup(1, PWM_HZ, PWM_BITS);
  ledcAttachPin(P_PWMA, 0); ledcAttachPin(P_PWMB, 1);
#endif
}
void pwmOut(uint32_t a, uint32_t b) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(P_PWMA, a); ledcWrite(P_PWMB, b);
#else
  ledcWrite(0, a); ledcWrite(1, b);
#endif
}
void motorStop() {              // beide Seiten auf Masse = Bremse
  pwmOut(0, 0); duty = 0; running = STOP; amps = 0; tOver = 0;
}
void motorApply() {
  uint32_t d = duty * PWM_FULL;
  bool a = (running == IN) != cfg.invert;
  pwmOut(a ? d : 0, a ? 0 : d);
}
float readIs(int pin) { return analogReadMilliVolts(pin) / 1000.0 / R_IS; }   // Ampere am IS-Pin

void calibrate() {              // Nullpunkt: beide Seiten an Plus -> kein Motorstrom
  pwmOut(PWM_FULL + 1, PWM_FULL + 1); delay(30);
  float a = 0, b = 0;
  for (int i = 0; i < 64; i++) { a += readIs(P_IA); b += readIs(P_IB); }
  offA = a / 64; offB = b / 64;
  pwmOut(0, 0); delay(5);
}

// ---------- Messen ----------
float readVbat() {
  uint32_t s = 0; for (int i = 0; i < 8; i++) s += analogReadMilliVolts(P_VBAT);
  return s / 8000.0 * DIV;
}
void detectCells() {
  vbat = readVbat();
  if (vbat < 5.5) cells = 0;            // nur USB oder Akku tiefentladen
  else if (vbat <= 8.6) cells = 2;
  else if (vbat <= 12.8) cells = 3;
  else if (vbat <= 17.2) cells = 4;
  else { cells = 0; fault = F_OVERVOLT; }
}

// ---------- Einstellungen ----------
void load() {
  prefs.begin("winde");
  cfg.vMax = prefs.getFloat("vmax", cfg.vMax); cfg.iMax = prefs.getFloat("imax", cfg.iMax);
  cfg.tStall = prefs.getUShort("tstall", cfg.tStall); cfg.tMax = prefs.getUShort("tmax", cfg.tMax);
  cfg.cellMin = prefs.getFloat("cell", cfg.cellMin);
  cfg.limit = prefs.getBool("limit", cfg.limit); cfg.invert = prefs.getBool("inv", cfg.invert);
  cfg.rc = prefs.getBool("rc", cfg.rc);
  cfg.codeIn = prefs.getUInt("cin", 0); cfg.codeOut = prefs.getUInt("cout", 0);
}
void save() {
  prefs.putFloat("vmax", cfg.vMax); prefs.putFloat("imax", cfg.iMax);
  prefs.putUShort("tstall", cfg.tStall); prefs.putUShort("tmax", cfg.tMax);
  prefs.putFloat("cell", cfg.cellMin); prefs.putBool("limit", cfg.limit);
  prefs.putBool("inv", cfg.invert); prefs.putBool("rc", cfg.rc);
  prefs.putUInt("cin", cfg.codeIn); prefs.putUInt("cout", cfg.codeOut);
}

// ---------- Anlernen ----------
uint32_t waitCode(uint32_t not_, int blinkMs) {
  uint32_t t = millis(), c; rfGet(c);
  while (millis() - t < 15000) {
    digitalWrite(P_LED, (millis() / blinkMs) & 1);
    if (rfGet(c) && c != not_) return c;
    delay(2);
  }
  return 0;
}
void learn() {
  motorStop();
  Serial.println("Anlernen: Taste fuer EIN druecken ...");
  uint32_t a = waitCode(0, 80);
  uint32_t b = 0;
  if (a) { Serial.printf("  EIN = %06X, jetzt Taste fuer AUS ...\n", (unsigned)a); b = waitCode(a, 350); }
  if (a && b) {
    cfg.codeIn = a; cfg.codeOut = b; save();
    Serial.printf("  AUS = %06X, gespeichert.\n", (unsigned)b);
    digitalWrite(P_LED, 1); delay(2000);
  } else Serial.println("  Abgebrochen, alte Tasten bleiben.");
  waitRelease = true;
}

// ---------- Konsole ----------
void status() {
  Serial.printf("Akku %.2f V (%dS)  Strom %.1f A  Funk EIN=%06X AUS=%06X  Status: %s\n", vbat, cells, amps,
                (unsigned)cfg.codeIn, (unsigned)cfg.codeOut, faultTxt[fault]);
  Serial.printf("vmax=%.1f imax=%.1f tstall=%u tmax=%u zelle=%.2f endschalter=%d invert=%d rc=%d\n", cfg.vMax,
                cfg.iMax, cfg.tStall, cfg.tMax, cfg.cellMin, cfg.limit, cfg.invert, cfg.rc);
}
void console() {
  static String l;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (l.length() < 40) l += c; continue; }
    if (!l.length()) continue;
    motorStop(); waitRelease = true;
    int p = l.indexOf('='); String k = p < 0 ? l : l.substring(0, p);
    float v = p < 0 ? 0 : l.substring(p + 1).toFloat(); l = "";
    if (p < 0) {
      if (k == "lernen") learn();
      else if (k == "status") status();
      else Serial.println("Befehle: status, lernen, vmax=3..16.8, imax=1..10, tstall=100..3000 (ms),\n"
                          "tmax=5..300 (s), zelle=3.0..3.8, endschalter=0/1, invert=0/1, rc=0/1");
      continue;
    }
    bool ok = true;
    if (k == "vmax" && v >= 3 && v <= 16.8) cfg.vMax = v;
    else if (k == "imax" && v >= 1 && v <= 10) cfg.iMax = v;
    else if (k == "tstall" && v >= 100 && v <= 3000) cfg.tStall = v;
    else if (k == "tmax" && v >= 5 && v <= 300) cfg.tMax = v;
    else if (k == "zelle" && v >= 3.0 && v <= 3.8) cfg.cellMin = v;
    else if (k == "endschalter") cfg.limit = v != 0;
    else if (k == "invert") cfg.invert = v != 0;
    else if (k == "rc") cfg.rc = v != 0;
    else ok = false;
    if (ok) { save(); status(); } else Serial.println("Unbekannt oder ausserhalb des Bereichs.");
  }
}

// ---------- Wunschrichtung aus Funk, Tastern und RC ----------
Dir wanted() {
  static Dir rf = STOP; static uint32_t rfAt = 0;
  uint32_t c;
  if (rfGet(c)) {
    if (c == cfg.codeIn && c) { rf = IN; rfAt = millis(); }
    else if (c == cfg.codeOut && c) { rf = OUT; rfAt = millis(); }
  }
  if (millis() - rfAt > RF_TIMEOUT) rf = STOP;
  bool i = !digitalRead(P_SW_IN), o = !digitalRead(P_SW_OUT);
  if (i && o) return STOP;
  if (i) return IN;
  if (o) return OUT;
  if (rf != STOP) return rf;
  if (cfg.rc && rcAt && millis() - rcAt < 100) {
    if (rcUs > 1700) return IN;
    if (rcUs < 1300) return OUT;
  }
  return STOP;
}

void setFault(Fault f) {
  motorStop(); fault = f; waitRelease = true;
  Serial.printf("Gestoppt: %s (%.2f V)\n", faultTxt[f], vbat);
}

void setup() {
  pinMode(P_EN, OUTPUT); digitalWrite(P_EN, LOW);
  pinMode(P_LED, OUTPUT);
  pinMode(P_SW_IN, INPUT_PULLUP); pinMode(P_SW_OUT, INPUT_PULLUP); pinMode(P_LEARN, INPUT_PULLUP);
  pinMode(P_LIMIT, INPUT); pinMode(P_RF, INPUT); pinMode(P_RC, INPUT);
  Serial.begin(115200);
  load(); pwmInit(); pwmOut(0, 0);
  analogSetPinAttenuation(P_IA, ADC_11db); analogSetPinAttenuation(P_IB, ADC_11db);
  analogSetPinAttenuation(P_VBAT, ADC_11db);
  delay(300);
  detectCells();
  if (cells) { digitalWrite(P_EN, HIGH); delay(5); calibrate(); }
  attachInterrupt(digitalPinToInterrupt(P_RF), rfIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(P_RC), rcIsr, CHANGE);
}

void loop() {
  static uint32_t tick = 0, tLearn = 0;
  console();
  if (millis() == tick) return;          // ab hier genau einmal pro Millisekunde
  tick = millis();

  vbat += (analogReadMilliVolts(P_VBAT) / 1000.0 * DIV - vbat) * 0.05;
  if (!cells && vbat > 5.9 && fault != F_OVERVOLT) {   // Akku nach USB angesteckt
    delay(300); detectCells();
    if (cells) { digitalWrite(P_EN, HIGH); delay(5); calibrate(); }
  } else if (cells && vbat < 5.0) { motorStop(); digitalWrite(P_EN, LOW); cells = 0; waitRelease = true; }

  // Lerntaste
  if (!digitalRead(P_LEARN)) {
    if (!tLearn) tLearn = millis();
    motorStop(); waitRelease = true;
    uint32_t held = millis() - tLearn;
    digitalWrite(P_LED, held > 8000 ? (millis() / 50) & 1 : held > 2000);
    return;
  }
  if (tLearn) {
    uint32_t held = millis() - tLearn; tLearn = 0;
    if (held > 8000) { cfg.codeIn = cfg.codeOut = 0; save(); Serial.println("Tasten geloescht."); }
    else if (held > 2000) learn();
    return;
  }

  Dir w = wanted();
  bool leer = fault == F_LOWBAT && vbat < cells * (cfg.cellMin + 0.2);   // erst nach Akkuwechsel weiter
  if (waitRelease && w == STOP) { waitRelease = false; if (fault != F_OVERVOLT && !leer) fault = F_NONE; }
  if (fault != F_NONE && !waitRelease) waitRelease = true;
  if (waitRelease || !cells) w = STOP;
  if (cfg.limit && w == IN && !digitalRead(P_LIMIT)) w = STOP;     // Haken ganz eingezogen

  if (w != running) {
    bool wasRunning = running != STOP;
    motorStop();
    if (w != STOP) {
      if (wasRunning) delay(150);        // Pause vor Richtungswechsel
      running = w; tStart = millis();
    }
  }
  if (running != STOP) {
    float dMax = min(1.0f, cfg.vMax / max(vbat, 5.0f));
    duty = min(dMax, duty + dMax / 300.0f);                        // Sanftanlauf 0,3 s
    motorApply();
    bool a = (running == IN) != cfg.invert;
    float is = readIs(a ? P_IA : P_IB) / max(duty, 0.05f) - (a ? offA : offB);
    amps += (max(0.0f, is * K_ILIS) - amps) * 0.05;
    if (amps > cfg.iMax) { if (!tOver) tOver = millis(); } else tOver = 0;
    if (amps > cfg.iMax * 2 && duty > 0.2) setFault(F_STALL);      // harter Kurzschluss/Block
    else if (tOver && millis() - tOver > cfg.tStall) setFault(F_STALL);
    else if (millis() - tStart > cfg.tMax * 1000UL) setFault(F_TIME);
  }
  if (cells && vbat < cells * cfg.cellMin) {
    if (!tLow) tLow = millis();
    if (millis() - tLow > 1000 && fault != F_LOWBAT && running != STOP) setFault(F_LOWBAT);
  } else tLow = 0;

  // LED: dauerhaft = laeuft, kurz blitzen = bereit, schnell = Fehler, langsam = nichts angelernt
  uint32_t m = millis();
  digitalWrite(P_LED, running != STOP ? 1 : fault ? (m / 120) & 1 : !cfg.codeIn ? (m / 600) & 1 : m % 2000 < 40);
}
