// ===================== ProgD.ino =====================
#include <Arduino.h>
#include "config.h"
#include <Adafruit_SSD1306.h>

// On utilise l’OLED global instancié dans main.ino
extern Adafruit_SSD1306 display;

// ------------------ Paramétrage câblage ------------------
// Sorties à exciter une par une :
static const int OUT_PINS[5] = { 17, 4, 2, 15, 12 };
// Entrées attendues (mapping 1:1 avec OUT_PINS) :
static const int IN_PINS [5] = {  14, 13,16, 3, 1 }; // 1, 3,16, 13, 14

static constexpr uint8_t N = 5;
static constexpr uint32_t TEST_PERIOD_MS = 200;

// Résultats mémorisés (réévalués toutes les 200 ms)
static uint8_t  g_obsMask[N];      // pour chaque OUT i, bitmask des IN montés à 1
static char     g_lineText[N][26]; // "Fil X: <état court>"
static bool     g_allOk = false;
static uint32_t g_tLast = 0;

// --- Petits utilitaires ---
static inline uint8_t popcount8(uint8_t x) {
  x = (x & 0x55) + ((x >> 1) & 0x55);
  x = (x & 0x33) + ((x >> 2) & 0x33);
  return (x & 0x0F) + ((x >> 4) & 0x0F);
}

static void setAllOutputsLow() {
  for (uint8_t k = 0; k < N; ++k) digitalWrite(OUT_PINS[k], LOW);
}

static void measureOnce() {
  // Mesure : pour chaque fil i, on met OUT_i = HIGH et on lit toutes les IN
  for (uint8_t i = 0; i < N; ++i) {
    setAllOutputsLow();
    digitalWrite(OUT_PINS[i], HIGH);
    delayMicroseconds(80); // petit temps de stabilisation

    uint8_t m = 0;
    for (uint8_t j = 0; j < N; ++j) {
      int v = digitalRead(IN_PINS[j]);
      if (v == HIGH) m |= (1u << j);
    }
    g_obsMask[i] = m;
  }
  setAllOutputsLow();
}

static void classifyAndFormat() {
  // Analyse des masques observés et format des lignes
  g_allOk = true;

  for (uint8_t i = 0; i < N; ++i) {
    const uint8_t m = g_obsMask[i];
    const uint8_t expect = (1u << i);

    if (m == expect) {
      snprintf(g_lineText[i], sizeof(g_lineText[i]), "Fil %u: OK", i + 1);
      continue;
    }

    // Pas de signal = coupé
    if (m == 0) {
      snprintf(g_lineText[i], sizeof(g_lineText[i]), "Fil %u: Coupe", i + 1);
      g_allOk = false;
      continue;
    }

    // Un seul bit mais pas le bon -> inversé avec X
    if (popcount8(m) == 1 && m != expect) {
      uint8_t j = 0;
      while (((m >> j) & 1u) == 0) ++j; // index de l'unique IN active
      snprintf(g_lineText[i], sizeof(g_lineText[i]), "Fil %u: Inverse->%u", i + 1, j + 1);
      g_allOk = false;
      continue;
    }

    // Plusieurs entrées montent -> court-circuit(s)
    // On liste (hors i) pour rester lisible
    char buf[26];
    int len = snprintf(buf, sizeof(buf), "Fil %u: CC ", i + 1);
    bool first = true;
    for (uint8_t j = 0; j < N; ++j) {
      if ((m >> j) & 1u) {
        if (!first) len += snprintf(buf + len, sizeof(buf) - len, ",");
        len += snprintf(buf + len, sizeof(buf) - len, "%u", j + 1);
        first = false;
      }
    }
    strncpy(g_lineText[i], buf, sizeof(g_lineText[i]));
    g_lineText[i][sizeof(g_lineText[i]) - 1] = '\0';
    g_allOk = false;
  }

  // LEDs
  digitalWrite(PIN_LED_VERTE, g_allOk ? HIGH : LOW);
  digitalWrite(PIN_LED_ROUGE, g_allOk ? LOW  : HIGH);
}

// ------------------ API du programme D ------------------
void ProgD_setup() {
  // Sorties
  for (uint8_t i = 0; i < N; ++i) {
    pinMode(OUT_PINS[i], OUTPUT);
    digitalWrite(OUT_PINS[i], LOW);
  }
  // Entrées (pull-down pour éviter le flottement quand le fil est coupé)
  for (uint8_t i = 0; i < N; ++i) {
    pinMode(IN_PINS[i], INPUT_PULLDOWN);
  }

  // Init LED état
  pinMode(PIN_LED_VERTE, OUTPUT);
  pinMode(PIN_LED_ROUGE, OUTPUT);
  digitalWrite(PIN_LED_VERTE, LOW);
  digitalWrite(PIN_LED_ROUGE, HIGH);

  // Premier passage
  measureOnce();
  classifyAndFormat();
  g_tLast = millis();
}

void ProgD_loop() {
  // Rafraîchit la mesure toutes les 200 ms
  uint32_t now = millis();
  if ((uint32_t)(now - g_tLast) >= TEST_PERIOD_MS) {
    g_tLast = now;
    measureOnce();
    classifyAndFormat();
  }

  // Affichage sous l’en-tête commun (ligne tracée à y=10)
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // 5 lignes : Fil 1..5
  for (uint8_t i = 0; i < N; ++i) {
    int y = 14 + i * 10; // espacement confortable
    display.setCursor(0, y);
    display.print(g_lineText[i]); // ex: "Fil 1: OK" / "Fil 2: Coupe" / "Fil 3: Inverse->4" / "Fil 4: CC 2,5"
  }
}
