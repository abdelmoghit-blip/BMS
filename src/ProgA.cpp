// étalonnage gameboy
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <Update.h>
#include <math.h>
#include "config.h"
#include <Adafruit_SSD1306.h>

// On réutilise l'instance display de la base :
extern Adafruit_SSD1306 display;

// ===================== État ProgA =====================
enum AState : uint8_t {
  A_MENU = 0,
  A_TEST_GB,
  A_TEST_GB_MESSAGE,
  A_SD_INFO,
  A_OTA
};
static AState aState = A_MENU;

// ------- Menu principal -------
static const char* A_MENU_ITEMS[3] = {
  "Test GameBoy",
  "Test microSD",
  "Mise a jour OTA SD"
};
static uint8_t aMenuIndex = 0;

static void A_drawMenu() {
  int16_t y = 14; // sous la ligne du header commun
  for (uint8_t i = 0; i < 3; i++) {
    if (i == aMenuIndex) {
      display.fillRect(0, y - 1, SCREEN_WIDTH, 10, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.setCursor(4, y);
      display.print(A_MENU_ITEMS[i]);
      display.setTextColor(SSD1306_WHITE);
    } else {
      display.setCursor(4, y);
      display.print(A_MENU_ITEMS[i]);
    }
    y += 10;
  }
}

static void A_handleMenu() {
  if (BtnUpEdge())   { if (aMenuIndex > 0) aMenuIndex--; }
  if (BtnDownEdge()) { if (aMenuIndex < 2) aMenuIndex++; }
  if (BtnOkEdge()) {
    switch (aMenuIndex) {
      case 0: aState = A_TEST_GB; break;
      case 1: aState = A_SD_INFO; break;
      case 2: aState = A_OTA;     break;
    }
  }
  A_drawMenu();
}

// ===================== Test GameBoy (5 s) =====================
static unsigned long gbStart = 0;
static unsigned long gbNextBlink = 0;
static bool gbLedPhase = false;

static unsigned long gbNextNoteAt = 0;
static size_t gbNoteIdx = 0;
static const uint16_t gbMelody[] = { 523, 659, 784, 988, 880, 784, 659, 523 };
static const uint16_t gbNoteDur  = 160;
static const uint16_t gbNoteGap  = 25;

static uint8_t gbMotifStep = 0;
static unsigned long gbNextMotifAt = 0;

static void A_startGB() {
  gbStart = millis();
  gbNextBlink = gbStart;
  gbNextNoteAt = gbStart;
  gbNextMotifAt = gbStart;
  gbNoteIdx = 0;
  gbLedPhase = false;
  gbMotifStep = 0;

  digitalWrite(PIN_LED_VERTE, LOW);
  digitalWrite(PIN_LED_ROUGE, LOW);
}

static void A_drawGBMotifs() {
  const int Y0 = 12;
  switch (gbMotifStep % 4) {
    case 0:
      display.fillRect(0, Y0, SCREEN_WIDTH, SCREEN_HEIGHT - Y0, SSD1306_BLACK);
      display.drawRect(8, Y0 + 6, SCREEN_WIDTH - 16, SCREEN_HEIGHT - Y0 - 12, SSD1306_WHITE);
      break;
    case 1:
      display.fillRect(0, Y0, SCREEN_WIDTH, SCREEN_HEIGHT - Y0, SSD1306_BLACK);
      for (int x = 0; x < SCREEN_WIDTH; x += 8) {
        display.drawLine(x, Y0, SCREEN_WIDTH - 1 - x, SCREEN_HEIGHT - 1, SSD1306_WHITE);
      }
      break;
    case 2:
      display.fillRect(0, Y0, SCREEN_WIDTH, SCREEN_HEIGHT - Y0, SSD1306_WHITE);
      display.fillRect(10, Y0 + 8, SCREEN_WIDTH - 20, SCREEN_HEIGHT - Y0 - 16, SSD1306_BLACK);
      break;
    case 3:
      display.fillRect(0, Y0, SCREEN_WIDTH, SCREEN_HEIGHT - Y0, SSD1306_BLACK);
      display.drawCircle(SCREEN_WIDTH / 2, (Y0 + SCREEN_HEIGHT) / 2, 18, SSD1306_WHITE);
      display.drawCircle(SCREEN_WIDTH / 2, (Y0 + SCREEN_HEIGHT) / 2, 26, SSD1306_WHITE);
      break;
  }
}

static void A_runGB() {
  const unsigned long now = millis();

  // LEDs alternées
  if (now >= gbNextBlink) {
    gbLedPhase = !gbLedPhase;
    digitalWrite(PIN_LED_VERTE, gbLedPhase ? HIGH : LOW);
    digitalWrite(PIN_LED_ROUGE, gbLedPhase ? LOW  : HIGH);
    gbNextBlink = now + 120;
  }

  // Mélodie non bloquante
  if (now >= gbNextNoteAt) {
    tone(PIN_BUZZER, gbMelody[gbNoteIdx], gbNoteDur);
    gbNoteIdx = (gbNoteIdx + 1) % (sizeof(gbMelody) / sizeof(gbMelody[0]));
    gbNextNoteAt = now + gbNoteDur + gbNoteGap;
  }

  // Motifs
  if (now >= gbNextMotifAt) {
    gbMotifStep++;
    gbNextMotifAt = now + 200;
  }
  A_drawGBMotifs();

  // Fin après 5 s → message
  if (now - gbStart >= 5000UL) {
    noTone(PIN_BUZZER);
    digitalWrite(PIN_LED_VERTE, LOW);
    digitalWrite(PIN_LED_ROUGE, LOW);
    aState = A_TEST_GB_MESSAGE;
  }
}

static void A_drawGBMessage() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 16);
  display.println(F("Vous avez du voir :"));
  display.setCursor(4, 26);
  display.println(F("- LED verte et rouge"));
  display.setCursor(4, 36);
  display.println(F("- Entendre le buzzer"));
  display.setCursor(4, 46);
  display.println(F("- Verifier les pixels"));
  display.setCursor(4, 56);
  display.println(F("de l'ecran."));
}

// ===================== microSD info =====================
static bool a_sd_mounted = false;

static bool A_isSDPresent() {
  pinMode(PIN_SD_CD, INPUT_PULLUP);
  return (digitalRead(PIN_SD_CD) == LOW); // actif bas
}
static bool A_ensureSDMounted() {
  if (a_sd_mounted) return true;
  if (!A_isSDPresent()) return false;
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  a_sd_mounted = SD.begin(PIN_SD_CS);
  return a_sd_mounted;
}

static void A_drawSDInfo() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 16);

  if (!A_isSDPresent()) {
    display.println(F("Carte SD non inseree"));
    return;
  }
  if (!A_ensureSDMounted()) {
    display.println(F("Carte SD non lisible,"));
    display.setCursor(4, 26);
    display.println(F("merci de reformater en FAT"));
    display.setCursor(4, 36);
    display.println(F("dans un ordinateur."));
    return;
  }

  uint64_t total = 0, used = 0, libre = 0;
  #if defined(ESP32)
    total = SD.totalBytes();
    used  = SD.usedBytes();
    if (total == 0) total = SD.cardSize();
    if (total > 0 && used <= total) libre = total - used;
  #endif

  auto toMB = [](uint64_t b) { return (unsigned long)(b / (1024ULL * 1024ULL)); };

  display.println(F("Carte SD detectee"));
  display.setCursor(4, 30);
  if (total > 0) {
    display.print(F("Total : ")); display.print(toMB(total)); display.println(F(" Mo"));
    display.setCursor(4, 40);
    if (used > 0 && used <= total) {
      display.print(F("Utilise: ")); display.print(toMB(used));  display.println(F(" Mo"));
      display.setCursor(4, 50);
      display.print(F("Libre : "));  display.print(toMB(libre)); display.println(F(" Mo"));
    } else {
      display.println(F("Utilise: N/A"));
    }
  } else {
    display.println(F("Taille non disponible."));
  }
}

// ===================== OTA via SD =====================
static void A_drawOTAIntro(bool &hasFile) {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(0, 14);
  display.print(F("Soft actuelle: "));
  display.println(FW_VERSION);

  if (A_ensureSDMounted()) {
    hasFile = SD.exists("/firmware.bin");
    display.setCursor(0, 26);
    display.println(hasFile ? F("firmware.bin PRESENT") : F("firmware.bin ABSENT"));
    display.setCursor(0, 38);
    display.println(hasFile ? F("OK: lancer la mise a jour")
                            : F("Copiez firmware.bin a la racine"));
  } else {
    display.setCursor(4, 30);
    if (!A_isSDPresent()) display.println(F("Carte SD non inseree"));
    else                  display.println(F("Carte SD non lisible (FAT)"));
  }
}

static bool A_performOTAFromSD(const char* path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return false;

  size_t fsize = f.size();
  if (fsize < 64*1024 || fsize > 16*1024*1024) { f.close(); return false; }

  if (!Update.begin(fsize)) { f.close(); return false; }

  static uint8_t buf[4096];
  size_t written = 0;
  unsigned long lastDraw = 0;

  while (f.available()) {
    size_t n = f.read(buf, sizeof(buf));
    if (n == 0) break;
    if (Update.write(buf, n) != n) { Update.abort(); f.close(); return false; }
    written += n;

    unsigned long now = millis();
    if (now - lastDraw > 120) {
      display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
      display.setCursor(4, 16);
      display.println(F("Mise a jour en cours..."));
      display.setCursor(4, 32);
      int pct = (int)((written * 100) / fsize);
      display.print(F("Progression: ")); display.print(pct); display.println(F(" %"));

      int barW = (int)((SCREEN_WIDTH - 10) * (float)pct / 100.0f);
      display.drawRect(4, 46, SCREEN_WIDTH - 8, 10, SSD1306_WHITE);
      display.fillRect(5, 47, barW, 8, SSD1306_WHITE);

      lastDraw = now;
    }
    delay(1);
  }
  f.close();

  if (!Update.end(true)) { Update.abort(); return false; }

  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 16);
  display.println(F("Mise a jour reussie."));
  display.setCursor(4, 28);
  display.println(F("Redemarrage..."));
  delay(500);
  ESP.restart();
  return true;
}

// ===================== Hooks requis par la base =====================
void ProgA_setup() {
  pinMode(PIN_LED_VERTE, OUTPUT); digitalWrite(PIN_LED_VERTE, LOW);
  pinMode(PIN_LED_ROUGE, OUTPUT); digitalWrite(PIN_LED_ROUGE, LOW);
  pinMode(PIN_SD_CD, INPUT_PULLUP);
}

void ProgA_loop() {

  switch (aState) {
    case A_MENU:
      A_drawMenu();
      A_handleMenu();
      break;

    case A_TEST_GB:
      if (gbStart == 0) A_startGB();
      A_runGB();
      break;

    case A_TEST_GB_MESSAGE:
      A_drawGBMessage();
      // Optionnel : revenir au menu sur OK
      if (BtnOkEdge()) { aState = A_MENU; gbStart = 0; }
      break;

    case A_SD_INFO:
      A_drawSDInfo();
      // OK pour rafraichir si tu veux
      // if (BtnOkEdge()) { /* rien, juste refresh au prochain tour */ }
      break;

    case A_OTA: {
      bool has = false;
      A_drawOTAIntro(has);
      if (has && BtnOkEdge()) {
        A_performOTAFromSD("/firmware.bin");
        // si échec, on reste dans A_OTA (écran réaffiché)
      }
    } break;
  }
}
