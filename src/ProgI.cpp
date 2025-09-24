#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include "config.h"
#include "NvsManager.h"
#include <Adafruit_SSD1306.h>
#include <RTClib.h>
// Externs fournis par la base
extern Adafruit_SSD1306 display;
extern RTC_DS3231 rtc;
extern bool rtc_ok;
extern float g_cell_v_per_cnt;  // coeff V/count courant (chargé depuis NVS)

static int readExtAdcRaw() {
  return analogRead(PIN_EXT_ADC);
}

static int readCellRawOnce() {
  digitalWrite(PIN_CELL_EN, HIGH);
  delay(5);
  int raw = analogRead(PIN_CELL_ADC);
  digitalWrite(PIN_CELL_EN, LOW);
  return raw;
}
static float rawToVolt(int raw, float coeff) {
  return raw * coeff;
}

// ===================== État global Prog I =====================
enum IState : uint8_t {
  I_MENU = 0,
  I_SET_TIME,
  I_SET_TIME_CONFIRM,
  I_SET_BATT,
  I_SET_BATT_SAVED,
  I_EXT_ADC,
  I_I2C_SCAN,
  I_SYSINFO
};
static IState istate = I_MENU;
static uint8_t ed_sel = 0;  // 0=JJ,1=MM,2=AAAA,3=HH,4=MM,5=SS
// ===================== MENU PRINCIPAL =====================
static const char* I_MENU_ITEMS[] = {
  "Reglage heure",
  "Reglage batterie",
  "Adc carte extension",
  "Scan I2C",
  "Info Systeme"
};
static const uint8_t I_MENU_COUNT = sizeof(I_MENU_ITEMS) / sizeof(I_MENU_ITEMS[0]);
static uint8_t iMenuIndex = 0;


static void I_drawMenu() {
  int16_t y = 14;
  for (uint8_t i = 0; i < I_MENU_COUNT; i++) {
    if (i == iMenuIndex) {
      display.fillRect(0, y - 1, SCREEN_WIDTH, 10, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.setCursor(4, y);
      display.print(I_MENU_ITEMS[i]);
      display.setTextColor(SSD1306_WHITE);
    } else {
      display.setCursor(4, y);
      display.print(I_MENU_ITEMS[i]);
    }
    y += 10;
  }
}

// ===================== REGLAGE HEURE =====================
static int ed_day = 1, ed_mon = 1, ed_year = 2025, ed_h = 0, ed_m = 0, ed_s = 0;
static unsigned long timeMsgStart = 0;

static void I_timeEnter() {
  if (rtc_ok) {
    DateTime now = rtc.now();
    ed_day = now.day();
    ed_mon = now.month();
    ed_year = now.year();
    ed_h = now.hour();
    ed_m = now.minute();
    ed_s = now.second();
  } else {
    ed_day = 1;
    ed_mon = 1;
    ed_year = 2025;
    ed_h = 0;
    ed_m = 0;
    ed_s = 0;
  }
  ed_sel = 0;
}
static void I_incField(int dir) {
  switch (ed_sel) {
    case 0:
      ed_day += dir;
      if (ed_day < 1) ed_day = 31;
      if (ed_day > 31) ed_day = 1;
      break;
    case 1:
      ed_mon += dir;
      if (ed_mon < 1) ed_mon = 12;
      if (ed_mon > 12) ed_mon = 1;
      break;
    case 2:
      ed_year += dir;
      if (ed_year < 2000) ed_year = 2099;
      if (ed_year > 2099) ed_year = 2000;
      break;
    case 3:
      ed_h += dir;
      if (ed_h < 0) ed_h = 23;
      if (ed_h > 23) ed_h = 0;
      break;
    case 4:
      ed_m += dir;
      if (ed_m < 0) ed_m = 59;
      if (ed_m > 59) ed_m = 0;
      break;
    case 5:
      ed_s += dir;
      if (ed_s < 0) ed_s = 59;
      if (ed_s > 59) ed_s = 0;
      break;
  }
}
static void I_drawTimeEditor() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);

  display.setCursor(4, 16);
  char buf[32];
  snprintf(buf, sizeof(buf), "%02d/%02d/%04d %02d:%02d/%02d",
           ed_day, ed_mon, ed_year, ed_h, ed_m, ed_s);
  display.print(buf);

  // souligner le champ courant
  const uint8_t starts[6] = { 0, 3, 6, 11, 14, 17 };
  const uint8_t lens[6] = { 2, 2, 4, 2, 2, 2 };

  char tmp[32];
  uint8_t st = starts[ed_sel], ln = lens[ed_sel];
  strncpy(tmp, buf, st);
  tmp[st] = '\0';
  int16_t x1, y1;
  uint16_t wpre, hpre;
  display.getTextBounds(tmp, 4, 16, &x1, &y1, &wpre, &hpre);

  strncpy(tmp, buf + st, ln);
  tmp[ln] = '\0';
  uint16_t wseg, hseg;
  int16_t x2, y2;
  display.getTextBounds(tmp, 4 + wpre, 16, &x2, &y2, &wseg, &hseg);

  int ux = 4 + wpre;
  int uy = 26;
  display.drawLine(ux, uy, ux + wseg - 1, uy, SSD1306_WHITE);

  display.setCursor(4, 38);
  display.println(F("Haut/Bas: modifier"));
  display.setCursor(4, 48);
  display.println(F("OK: valeur suivante / valider"));
}
static void I_handleTime() {
  if (BtnUpEdge()) I_incField(+1);
  if (BtnDownEdge()) I_incField(-1);
  if (BtnOkEdge()) {
    if (ed_sel < 5) {
      ed_sel++;
    } else {
      if (rtc_ok) rtc.adjust(DateTime(ed_year, ed_mon, ed_day, ed_h, ed_m, ed_s));
      istate = I_SET_TIME_CONFIRM;
      timeMsgStart = millis();
    }
  }
  I_drawTimeEditor();
}
static void I_drawTimeConfirm() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 24);
  display.println(F("RTC mise a jour"));
}
static void I_handleTimeConfirm() {
  I_drawTimeConfirm();
  if (millis() - timeMsgStart >= 1000) istate = I_MENU;
}

static void I_handleMenu() {
  if (BtnUpEdge()) {
    if (iMenuIndex > 0) iMenuIndex--;
  }
  if (BtnDownEdge()) {
    if (iMenuIndex + 1 < I_MENU_COUNT) iMenuIndex++;
  }
  if (BtnOkEdge()) {
    switch (iMenuIndex) {
      case 0:           // Reglage heure
        ed_sel = 0;     // repartir du 1er champ
        I_timeEnter();  // recharger les valeurs RTC
        istate = I_SET_TIME;
        break;
      case 1: istate = I_SET_BATT; break;
      case 2: istate = I_EXT_ADC; break;
      case 3: istate = I_I2C_SCAN; break;
      case 4: istate = I_SYSINFO; break;
    }
  }
  I_drawMenu();
}

// ===================== REGLAGE BATTERIE =====================
static float battCoefEdit = 0.0f;  // coefficient en édition
static const float COEF_MIN = 0.80f;
static const float COEF_MAX = 1.20f;
static const float COEF_STEP = 0.005f;

static void I_battEnter() {
  // init depuis le global (NVS déjà chargé en base). Fallback: 4.0/3000.0
  battCoefEdit = (g_cell_v_per_cnt > 0.0f) ? g_cell_v_per_cnt : (1.0f);
}
static void I_drawBatt() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 16);
  int raw = readCellRawOnce();
  float v = (raw * battCoefEdit) / 750.0f;
  display.print(F("ADC: "));
  display.println(raw);
  display.setCursor(4, 26);
  display.print(F("Vbat: "));
  display.print(v, 3);
  display.println(F(" V"));
  display.setCursor(4, 36);
  display.print(F("Coeff: "));
  display.println(battCoefEdit, 6);
  display.setCursor(4, 52);
  display.println(F("Haut/Bas: coef  | OK: Save"));
}
static void I_handleBatt() {
  if (BtnUpEdge()) {
    battCoefEdit += COEF_STEP;
    if (battCoefEdit > COEF_MAX) battCoefEdit = COEF_MAX;
  }
  if (BtnDownEdge()) {
    battCoefEdit -= COEF_STEP;
    if (battCoefEdit < COEF_MIN) battCoefEdit = COEF_MIN;
  }
  if (BtnOkEdge()) {
    float toSave = battCoefEdit;
    (void)NVS::saveBatteryCoeff(toSave);
    g_cell_v_per_cnt = toSave;  // rendre effectif immédiatement
    istate = I_SET_BATT_SAVED;
  }
  I_drawBatt();
}
static unsigned long battSavedAt = 0;
static void I_drawBattSaved() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 26);
  display.println(F("Coefficient enregistre"));
  display.setCursor(4, 38);
  display.println(F("Retour au menu..."));
}
static void I_handleBattSaved() {
  if (battSavedAt == 0) battSavedAt = millis();
  I_drawBattSaved();
  if (millis() - battSavedAt > 1000) {
    battSavedAt = 0;
    istate = I_MENU;
  }
}

// ===================== ADC CARTE EXTENSION =====================
static void I_drawExtAdc() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 16);
  int raw = readExtAdcRaw();
  display.print(F("ADC EXT: "));
  display.println(raw);
  display.setCursor(4, 30);
  display.println(F("OK: retour accueil"));
}
static void I_handleExtAdc() {
  if (BtnOkEdge()) {
    istate = I_MENU;
    return;
  }
  I_drawExtAdc();
}

// ===================== SCAN I2C =====================
static uint8_t foundAddrs[32];
static uint8_t foundCount = 0;

static void I_rescanI2C() {
  foundCount = 0;
  for (uint8_t addr = 1; addr < 127 && foundCount < 32; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      foundAddrs[foundCount++] = addr;
    }
  }
}
static void I_drawI2C() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 16);
  display.println(F("Scan I2C:"));

  int16_t y = 26;
  if (foundCount == 0) {
    display.setCursor(4, y);
    display.println(F("Aucun peripherique"));
    y += 10;
  } else {
    uint8_t perLine = 8;
    for (uint8_t i = 0; i < foundCount; i++) {
      char b[8];
      snprintf(b, sizeof(b), "0x%02X ", foundAddrs[i]);
      display.print(b);
      if ((i % perLine) == (perLine - 1)) {
        y += 10;
        display.setCursor(4, y);
      }
    }
    y += 10;
  }
  display.setCursor(4, 56);
  display.print(F("Haut/Bas: rescanner | OK: accueil"));
}
static void I_handleI2C() {
  if (BtnUpEdge() || BtnDownEdge()) { I_rescanI2C(); }
  if (BtnOkEdge()) {
    istate = I_MENU;
    return;
  }
  I_drawI2C();
}

// ===================== INFO SYSTEME =====================
static void I_drawSys() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(4, 14);
  display.print(F("CPU MHz: "));
  display.println(ESP.getCpuFreqMHz());
  display.setCursor(4, 24);
  display.print(F("Heap: "));
  display.println(ESP.getFreeHeap());
  display.setCursor(4, 34);
  display.print(F("SDK: "));
  display.println(ESP.getSdkVersion());
  display.setCursor(4, 44);
  display.print(F("Flash: "));
  display.println(ESP.getFlashChipSize());
  display.setCursor(4, 56);
  display.println(F("OK: retour accueil"));
}
static void I_handleSys() {
  if (BtnOkEdge()) {
    istate = I_MENU;
    return;
  }
  I_drawSys();
}

// ===================== Hooks base =====================
void ProgI_setup() {
  analogSetPinAttenuation(PIN_CELL_ADC, ADC_11db);
  analogSetPinAttenuation(PIN_EXT_ADC, ADC_11db);
  Wire.setClock(400000);
  istate = I_MENU;
}

void ProgI_loop() {
  switch (istate) {
    case I_MENU: I_handleMenu(); break;
    case I_SET_TIME:
      I_handleTime();
      break;
    case I_SET_TIME_CONFIRM: I_handleTimeConfirm(); break;
    case I_SET_BATT:
      if (battCoefEdit == 0.0f) I_battEnter();
      I_handleBatt();
      break;
    case I_SET_BATT_SAVED: I_handleBattSaved(); break;
    case I_EXT_ADC: I_handleExtAdc(); break;
    case I_I2C_SCAN:
      if (foundCount == 0) I_rescanI2C();
      I_handleI2C();
      break;
    case I_SYSINFO: I_handleSys(); break;
  }
}
