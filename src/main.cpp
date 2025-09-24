/* =======================================================================
   GameBoy / Outil diag – Base
   - Détecte la carte d'extension au démarrage (ADC GPIO34)
   - Sélectionne le programme A..I selon plages définies
   - Affiche en header (commun) : hh:mm (gauche) | P# (centre) | % batterie (droite)
   - Appelle ensuite ProgX_loop() à chaque tour (les ProgX_* sont vides ici)
   Matériel (voir config.h pour détails)
   ======================================================================= */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <RTClib.h>
#include "config.h"
#include "NvsManager.h"
#include <time.h> 

extern RTC_DS3231 rtc;   // déjà défini dans Main.ino
extern bool rtc_ok;

// ===== Boutons globaux + bips =====
static Btn g_btnUp{ PIN_BTN_HAUT, true, false, false, false, 0 };
static Btn g_btnDown{ PIN_BTN_BAS, true, false, false, false, 0 };
static Btn g_btnOk{ PIN_BTN_OK, true, false, false, false, 0 };

static bool g_edgeUp = false, g_edgeDown = false, g_edgeOk = false;

static inline bool _btnReadRaw(const Btn& b) {
  int v = digitalRead(b.pin);
  return b.activeLow ? (v == LOW) : (v == HIGH);
}
static inline bool _btnUpdate(Btn& b, uint16_t debounceMs = 25) {
  bool raw = _btnReadRaw(b);
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.tDeb = millis();
  }
  if ((millis() - b.tDeb) > debounceMs && b.lastStable != raw) {
    b.lastStable = raw;
    b.state = raw;
    return true;
  }
  return false;
}

// API
void Buttons_Begin() {
  pinMode(PIN_BTN_HAUT, INPUT);
  pinMode(PIN_BTN_BAS, INPUT);
  pinMode(PIN_BTN_OK, INPUT);
  uint32_t now = millis();
  for (Btn* b : std::initializer_list<Btn*>{ &g_btnUp, &g_btnDown, &g_btnOk }) {
    bool r = _btnReadRaw(*b);
    b->state = b->lastStable = b->lastRaw = r;
    b->tDeb = now;
  }
}
void Buttons_PollAndBeep() {
  // 1) Snapshot des états stables AVANT la MAJ
  bool prevUp = g_btnUp.state;
  bool prevDown = g_btnDown.state;
  bool prevOk = g_btnOk.state;

  // 2) Debounce / MAJ
  bool chUp = _btnUpdate(g_btnUp);
  bool chDown = _btnUpdate(g_btnDown);
  bool chOk = _btnUpdate(g_btnOk);

  // 3) Front montant: false -> true
  if (chUp && !prevUp && g_btnUp.state) {
    g_edgeUp = true;
    tone(PIN_BUZZER, 1500, 30);
  }
  if (chDown && !prevDown && g_btnDown.state) {
    g_edgeDown = true;
    tone(PIN_BUZZER, 1200, 30);
  }
  if (chOk && !prevOk && g_btnOk.state) {
    g_edgeOk = true;
    tone(PIN_BUZZER, 2000, 50);
  }
}


bool BtnUpEdge() {
  bool e = g_edgeUp;
  g_edgeUp = false;
  return e;
}
bool BtnDownEdge() {
  bool e = g_edgeDown;
  g_edgeDown = false;
  return e;
}
bool BtnOkEdge() {
  bool e = g_edgeOk;
  g_edgeOk = false;
  return e;
}


// --------- OLED / RTC instances ----------
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
RTC_DS3231 rtc;
bool rtc_ok = false;

// --------- Sélection programme ----------
uint8_t g_progNum = 1;  // 1..9 -> A..I
char g_progChar = 'A';  // 'A'..'I'

// --------- Prototypes des programmes (définis dans ProgA..I.ino) ----------
void ProgA_setup();
void ProgA_loop();
void ProgB_setup();
void ProgB_loop();
void ProgC_setup();
void ProgC_loop();
void ProgD_setup();
void ProgD_loop();
void ProgE_setup();
void ProgE_loop();
void ProgF_setup();
void ProgF_loop();
void ProgG_setup();
void ProgG_loop();
void ProgH_setup();
void ProgH_loop();
void ProgI_setup();
void ProgI_loop();

// --------- Utilitaires ----------
static inline void beep(uint16_t f = 1800, uint16_t ms = 60) {
  tone(PIN_BUZZER, f, ms);
  delay(ms + 2);
  noTone(PIN_BUZZER);
}

float g_cell_v_per_cnt = 1.0f;

// Mesure tension cellule (active le 2N7002 brièvement)
float readCellVoltageQuick() {
  digitalWrite(PIN_CELL_EN, HIGH);
  delay(5);
  int raw = analogRead(PIN_CELL_ADC);
  digitalWrite(PIN_CELL_EN, LOW);
  // V = raw * coeff / 750.0f  (coeff ≈ 1)
  return (raw * g_cell_v_per_cnt) / 750.0f;
}

// Convertit V -> % (plage 3.10 .. 4.10 V)
#define SMOOTHING_ALPHA 0.1f

uint8_t voltageToPercent(float v) {
  static float smoothed_soc = -1.0f;
  float raw_soc = (v - SOC_VMIN) * (100.0f / (SOC_VMAX - SOC_VMIN));
  if (raw_soc < 0.0f) raw_soc = 0.0f;
  if (raw_soc > 100.0f) raw_soc = 100.0f;
  // Si c'est le 1er appel (smoothed_soc < 0), on initialise. Sinon, on applique le filtre.
  smoothed_soc = (smoothed_soc < 0.0f) ? raw_soc : (SMOOTHING_ALPHA * raw_soc) + ((1.0f - SMOOTHING_ALPHA) * smoothed_soc);
  return (uint8_t)lroundf(smoothed_soc);
}

// Détermine le numéro de programme selon les seuils (voir config.h)
uint8_t detectProgramFromRaw(int raw) {
  if (raw <= THR_A_MAX) return 1;       // A
  else if (raw <= THR_B_MAX) return 2;  // B
  else if (raw <= THR_C_MAX) return 3;  // C
  else if (raw <= THR_D_MAX) return 4;  // D
  else if (raw <= THR_E_MAX) return 5;  // E
  else if (raw <= THR_F_MAX) return 6;  // F
  else if (raw <= THR_G_MAX) return 7;  // G
  else if (raw <= THR_H_MAX) return 8;  // H
  else return 9;                        // I (>= THR_I_MIN)
}

char progNumToChar(uint8_t n) {
  return (n >= 1 && n <= 9) ? char('A' + (n - 1)) : '?';
}

// Header commun : "hh:mm" à gauche, "P#" centré, "% batt" à droite + ligne
void drawCommonHeader() {
  // Efface l’écran
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // Texte gauche : heure
  char leftStr[8] = "--:--";
  if (rtc_ok) {
    DateTime now = rtc.now();
    snprintf(leftStr, sizeof(leftStr), "%02u:%02u", now.hour(), now.minute());
  }

  // Texte centre : P#
  char midStr[6];
  snprintf(midStr, sizeof(midStr), "P%u", g_progNum);

  // Texte droite : % batt
  float v = readCellVoltageQuick();
  uint8_t soc = voltageToPercent(v);
  char rightStr[8];
  snprintf(rightStr, sizeof(rightStr), "%3u%%", soc);

  // Mesures pour centrage / alignements
  int16_t x1, y1;
  uint16_t wL, hL, wM, hM, wR, hR;
  display.getTextBounds(leftStr, 0, 0, &x1, &y1, &wL, &hL);
  display.getTextBounds(midStr, 0, 0, &x1, &y1, &wM, &hM);
  display.getTextBounds(rightStr, 0, 0, &x1, &y1, &wR, &hR);

  // Positions
  int xLeft = 0;
  int xRight = SCREEN_WIDTH - wR;
  int xMid = (SCREEN_WIDTH - wM) / 2;

  // Dessine la ligne
  display.drawLine(0, 10, SCREEN_WIDTH - 1, 10, SSD1306_WHITE);

  // Écritures
  display.setCursor(xLeft, 0);
  display.print(leftStr);
  display.setCursor(xMid, 0);
  display.print(midStr);
  display.setCursor(xRight, 0);
  display.print(rightStr);

  // (Ne pas display.display() ici : on laisse le programme remplir sous la ligne, puis flush en fin de loop)
}

// --- Sélection et appel programme ---
void callProgSetup(uint8_t n) {
  switch (n) {
    case 1: ProgA_setup(); break;
    case 2: ProgB_setup(); break;
    case 3: ProgC_setup(); break;
    case 4: ProgD_setup(); break;
    case 5: ProgE_setup(); break;
    case 6: ProgF_setup(); break;
    case 7: ProgG_setup(); break;
    case 8: ProgH_setup(); break;
    case 9: ProgI_setup(); break;
    default: break;
  }
}
void callProgLoop(uint8_t n) {
  switch (n) {
    case 1: ProgA_loop(); break;
    case 2: ProgB_loop(); break;
    case 3: ProgC_loop(); break;
    case 4: ProgD_loop(); break;
    case 5: ProgE_loop(); break;
    case 6: ProgF_loop(); break;
    case 7: ProgG_loop(); break;
    case 8: ProgH_loop(); break;
    case 9: ProgI_loop(); break;
    default: break;
  }
}

bool RTC_now(struct tm* out) {        // <-- implémentation "forte"
  if (!out || !rtc_ok) return false;
  DateTime n = rtc.now();
  // Remplir struct tm (année = année depuis 1900)
  out->tm_year = n.year() - 1900;     // 2025 -> 125
  out->tm_mon  = n.month() - 1;       // 1..12 -> 0..11
  out->tm_mday = n.day();
  out->tm_hour = n.hour();
  out->tm_min  = n.minute();
  out->tm_sec  = n.second();
  // (tm_wday, tm_yday, tm_isdst non nécessaires ici)
  return true;
}

// ===================== Setup / Loop =====================
void setup() {

  // Charger le coefficient d'étalonnage depuis NVS
  g_cell_v_per_cnt = NVS::loadBatteryCoeff(1.0f);

  // Démarrage des boutons
  Buttons_Begin();  // <— démarrer la gestion globale des boutons

  // I2C + OLED
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  display.clearDisplay();
  display.display();

  // GPIOs
  pinMode(PIN_LED_VERTE, OUTPUT);
  digitalWrite(PIN_LED_VERTE, LOW);
  pinMode(PIN_LED_ROUGE, OUTPUT);
  digitalWrite(PIN_LED_ROUGE, LOW);
  pinMode(PIN_CELL_EN, OUTPUT);
  digitalWrite(PIN_CELL_EN, LOW);
  pinMode(PIN_SD_CD, INPUT_PULLUP);

  // SD
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);

  // ADC (linéarité améliorée)
  analogSetPinAttenuation(PIN_CELL_ADC, ADC_11db);
  analogSetPinAttenuation(PIN_EXT_ADC, ADC_11db);

  // RTC
  rtc_ok = rtc.begin();
  if (rtc_ok && rtc.lostPower()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));

  // Petit jingle
  beep(1500, 50);
  delay(40);
  beep(2000, 50);
  delay(40);
  beep(2500, 50);

  // Détection carte : moyenne de quelques échantillons pour fiabilité
  uint32_t acc = 0;
  for (int i = 0; i < 8; i++) {
    acc += analogRead(PIN_EXT_ADC);
    delay(3);
  }
  int raw = acc / 8;
  g_progNum = detectProgramFromRaw(raw);
  g_progChar = progNumToChar(g_progNum);



  // Appel setup du programme choisi
  callProgSetup(g_progNum);
}

void loop() {
  // 0) bips et mémorisation des fronts montants
  Buttons_PollAndBeep();

  // 1) Header commun
  drawCommonHeader();

  // 2) La zone sous la ligne commence à y=12.. (ne pas effacer l'écran ici)
  //    Appel du programme actif (qui dessine son contenu "sous" la ligne)
  callProgLoop(g_progNum);

  // 3) Affichage
  display.display();

  delay(20);  // rythme0
}
