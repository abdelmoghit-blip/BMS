#include <Arduino.h>
#include <SPI.h>
#include "config.h"
#include "DalyBMSModbus.h"
#include <ESP32-TWAI-CAN.hpp>
#include <driver/twai.h>  // type twai_message_t
#include <ctype.h>        // isprint, etc. pour filtrer l’ASCII
#include <FS.h>
#include <SD.h>
#include <time.h>  // struct tm
#include <Adafruit_SSD1306.h>
static const char* modeLabel(uint8_t m);

// ==== Externs de la base ====
extern Adafruit_SSD1306 display;
extern bool BtnUpEdge();
extern bool BtnDownEdge();
extern bool BtnOkEdge();

// ==== Broches locales RS485 / CAN ====
static constexpr int RS485_DE_RE = 13;
static constexpr int RS485_TX = 17;  // DI
static constexpr int RS485_RX = 16;  // RO

// Tu as retiré les logs USB -> OK d'utiliser 1/3 pour le CAN
static constexpr int CAN_TX_PIN = 1;
static constexpr int CAN_RX_PIN = 3;

// --- CAN watchdog / recovery ---
static bool g_canRecovering = false;
static uint32_t g_canRecovT0 = 0;
static uint32_t g_canLastRxMs = 0;  // maj dans pollCAN()

// ==== RS485 / Modbus (BMS) ====
// id dynamique (détecté via scan)
HardwareSerial& RS = Serial2;
static uint8_t g_bmsId = 1;

static const uint16_t MB_TIMEOUTMS = 300;
static constexpr uint16_t MB_SCAN_TIMEOUT_MS = 200;             // scan super rapide
static constexpr uint16_t MB_INTERVAL_MS = MB_TIMEOUTMS + 100;  // pour un tour complet (V, I, SOC, Delta, Version, Mode). doit etre plus grand que MB_TIMEOUTMS
static const uint16_t ALARM_INTERVAL_MS = 350;                  // rythme lecture alarmes

static DalyBMSModbus bms(RS, 1 /*start*/, RS485_DE_RE, MB_TIMEOUTMS);

// ==== Etat Modbus ====
struct MbState {
  bool valid = false;
  float vPack = NAN;
  float iPack = NAN;
  float soc = NAN;
  float delta_mV = NAN;
  uint16_t cycles = 0;
} gMb;

static uint16_t g_alarmRegs[9] = { 0 };
static bool g_alarmValid = false;
static uint32_t g_lastAlarmReqMs = 0;
static uint32_t g_lastMbReqMs = 0;    // intervalleur des requêtes
static uint8_t g_mbPhase = 0;         // 0=V, 1=I, 2=SOC, 3=Delta
static uint32_t g_mbLastOkMs = 0;     // timestamp dernière réponse OK
static bool g_mbComDisabled = false;  // true => stop requêtes jusqu'à OK

// --- ASCII version BMS (0x01AB, 24 regs = 48 chars) ---
static char g_bmsSoftVer[49] = { 0 };  // null-terminated
static bool g_softVerValid = false;

// --- ASCII mode afficheur (0x01F1, 4 regs = 8 chars) ---
static char g_dispModeAscii[9] = { 0 };  // null-terminated
static bool g_dispProgCapable = true;    // false => non programmable (lu nul)
static int g_dispModeVal = -1;           // 0..7 si parsé, sinon -1

// --- Edition du mode afficheur ---
static int g_dispEditVal = 0;  // valeur candidate 0..7


// ==== Etat CAN (profil Solis) ====
static const bool CURRENT_NEGATIVE_WHEN_CHARGING = true;
static inline uint16_t u16le(const uint8_t* d, uint8_t i) {
  return (uint16_t)(d[i] | (d[i + 1] << 8));
}
struct SolisState {
  float vChargeMax_V = NAN, iChargeMax_A = NAN, iDischMax_A = NAN;
  uint16_t soc_pct = 0, soh_pct = 0;
  float vPack_V = NAN, iPack_A = NAN, tAvg_C = NAN;
  uint8_t protections = 0, alarms = 0, nModules = 0;
  bool chargeEnable = false, dischargeEnable = false;
  char manufacturer[9] = { 0 };
} gSolis;

// Dernière trame CAN vue (si tu veux plus tard une page debug)
static twai_message_t g_lastCanFrame = {};

// ==== UI ====
enum ViewPage : uint8_t {
  VIEW_CAN = 0,
  VIEW_MODBUS = 1,
  VIEW_SOC_HOME = 2,
  VIEW_ALARMS = 3,
  VIEW_DISPLAY = 4
};
enum UiMode : uint8_t {
  MODE_VIEW = 0,
  MODE_EDIT_SOC = 1,
  MODE_EDIT_DISPLAY = 2
};
static ViewPage g_view = VIEW_CAN;
static UiMode g_mode = MODE_VIEW;
static uint8_t g_editSocPct = 8;  // départ 8%
static char g_lastSendMsg[28] = { 0 };
static uint32_t g_sendMsgUntilMs = 0;

// ====== CAN decode — pas de twai_message_t en signature auto-proto ======
static void decodeSolisCan_fields(uint32_t identifier, const uint8_t* d, uint8_t dlc) {
  (void)dlc;
  switch (identifier) {
    case 0x351:
      gSolis.vChargeMax_V = u16le(d, 0) / 10.0f;
      gSolis.iChargeMax_A = (int16_t)u16le(d, 2) / 10.0f;
      gSolis.iDischMax_A = (int16_t)u16le(d, 4) / 10.0f;
      break;
    case 0x355:
      gSolis.soc_pct = u16le(d, 0);
      gSolis.soh_pct = u16le(d, 2);
      break;
    case 0x356:
      {
        float v = u16le(d, 0) / 100.0f;
        float i = ((int16_t)u16le(d, 2)) / 10.0f;
        float t = u16le(d, 4) / 10.0f;
        if (!CURRENT_NEGATIVE_WHEN_CHARGING) i = -i;
        gSolis.vPack_V = v;
        gSolis.iPack_A = i;
        gSolis.tAvg_C = t;
      }
      break;
    case 0x359:
      gSolis.protections = d[0];
      gSolis.alarms = d[2];
      gSolis.nModules = d[4];
      break;
    case 0x35C:
      {
        uint8_t flags = d[0];
        gSolis.chargeEnable = (flags & 0x80);
        gSolis.dischargeEnable = (flags & 0x40);
      }
      break;
    case 0x35E:
      memcpy(gSolis.manufacturer, d, 8);
      gSolis.manufacturer[8] = '\0';
      break;
  }
}

// Convertit N registres 16-bit en ASCII (reg: big-endian -> 2 chars)
static void regsToAscii(const uint16_t* regs, uint8_t nRegs, char* out, size_t outlen) {
  size_t k = 0;
  for (uint8_t i = 0; i < nRegs && (k + 1) < outlen; ++i) {
    char c1 = (char)((regs[i] >> 8) & 0xFF);
    char c2 = (char)(regs[i] & 0xFF);
    if (k < outlen - 1 && isprint((unsigned char)c1) && c1 != '\0') out[k++] = c1;
    if (k < outlen - 1 && isprint((unsigned char)c2) && c2 != '\0') out[k++] = c2;
  }
  out[k] = '\0';
}

// Détecte si la chaîne ASCII lue est "nulle" (tout zéro/invalide)
static bool asciiIsNull(const char* s) {
  if (!s || !*s) return true;
  for (const char* p = s; *p; ++p) {
    if (isprint((unsigned char)*p) && *p != ' ' && *p != '\0') return false;
  }
  return true;
}

// Essaie de parser 0..7 dans la chaîne (premier chiffre)
static int parseModeDigit(const char* s) {
  if (!s) return -1;
  for (const char* p = s; *p; ++p) {
    if (*p >= '0' && *p <= '7') return *p - '0';
  }
  return -1;
}

// ====== Helpers overlay / messages ======
static void showMsg(const char* msg, uint16_t ms = 1200) {
  snprintf(g_lastSendMsg, sizeof(g_lastSendMsg), "%s", msg);
  g_sendMsgUntilMs = millis() + ms;
}
static void drawOverlayMsg() {
  if (millis() >= g_sendMsgUntilMs) return;
  display.fillRect(0, 12, SCREEN_WIDTH, 10, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setCursor(2, 13);
  display.print(g_lastSendMsg);
  display.setTextColor(SSD1306_WHITE);
}

static void addLine(char lines[][22], uint8_t& n, const char* label) {
  if (n >= 5) return;
  strncpy(lines[n], label, 21);
  lines[n][21] = '\0';
  n++;
}
static void addLineLvl(char lines[][22], uint8_t& n, const char* label, uint8_t lvl) {
  if (lvl == 0 || n >= 5) return;
  char b[22];
  snprintf(b, sizeof(b), "%s L%u", label, (unsigned)lvl);
  addLine(lines, n, b);
}

// --- SD / logging ---
static bool g_sdOK = false;

// --- LEDs & buzzer (pins dans config.h) ---
static inline void LEDv(bool on) {
  digitalWrite(PIN_LED_VERTE, on ? HIGH : LOW);
}
static inline void LEDr(bool on) {
  digitalWrite(PIN_LED_ROUGE, on ? HIGH : LOW);
}
static void ledsUpdate();  // proto plus bas

// --- Petits jingles ---
static void beepOK();
static void beepERR();

// --- Version soft ASCII: helpers ---
static bool writeSoftVersionAscii(const char* ascii);  // écrit 48 chars sur 0x01AB (24 regs)
static bool needsVersionNormalization(const char* s);
static void normalizeVersion(char* s);  // remplace le 2e '.' par '-'

// ✅ Déclaration (utilise l'implémentation fournie dans Main.ino)
extern bool RTC_now(struct tm* out);

// --- Logging ---
static void makeLogPath(char* out, size_t outlen);
static void logWriteParam(const char* action, bool success);

static void ledsUpdate() {
  // CAN: vert si on reçoit au moins 1 trame / 1.5s quand on est sur la page CAN
  if (g_view == VIEW_CAN) {
    bool ok = (millis() - g_canLastRxMs) < 1500;
    LEDv(ok);
    LEDr(!ok);
    return;
  }

  // MODBUS: vert si une réponse OK a eu lieu récemment & com non désactivée
  // Fenêtre: ~ 2 x intervalle de poll
  if (!g_mbComDisabled && (millis() - g_mbLastOkMs) < (MB_INTERVAL_MS * 2 + 200)) {
    LEDv(true);
    LEDr(false);
  } else {
    LEDv(false);
    LEDr(true);
  }
}

static void beepOK() {
  tone(PIN_BUZZER, 880, 60);
  delay(70);
  tone(PIN_BUZZER, 1320, 80);
  delay(90);
  noTone(PIN_BUZZER);
}

static void beepERR() {
  tone(PIN_BUZZER, 330, 90);
  delay(100);
  tone(PIN_BUZZER, 220, 120);
  delay(130);
  noTone(PIN_BUZZER);
}

// Un fichier par jour : /LOG/jj-mm-aa.txt
static void makeLogPath(char* out, size_t outlen) {
  struct tm t {};
  RTC_now(&t);  // ta version "forte" définie dans Main.ino

  // jj-mm-aa (aa = année sur 2 digits, cohérent avec le reste de ton code)
  snprintf(out, outlen, "/LOG/%02d-%02d-%02d.txt",
           t.tm_mday, t.tm_mon + 1,
           (t.tm_year >= 100 ? t.tm_year - 100 : t.tm_year));
}

static void logWriteParam(const char* action, bool success) {
  if (!g_sdOK) return;
  char path[64];
  makeLogPath(path, sizeof(path));

  File f = SD.open(path, FILE_APPEND);
  if (!f) return;

  // Horodatage (si RTC dispo)
  char when[32];
  struct tm t {};
  RTC_now(&t);
  snprintf(when, sizeof(when), "%02d/%02d/%02d %02d:%02d:%02d",
           t.tm_mday, t.tm_mon + 1,
           (t.tm_year >= 100 ? t.tm_year - 100 : t.tm_year),
           t.tm_hour, t.tm_min, t.tm_sec);

  f.printf("---- %s ----\n", when);
  f.printf("ACTION: %s [%s]  BMS_ID=%u\n", action, success ? "OK" : "ERR", g_bmsId);

  // Etat CAN
  f.printf("CAN  : V=%.2fV I=%.1fA SOC=%u%%  C=%.1fA D=%.1fA  Prot=%u Alr=%u\n",
           isnan(gSolis.vPack_V) ? 0.0f : gSolis.vPack_V,
           isnan(gSolis.iPack_A) ? 0.0f : gSolis.iPack_A,
           (unsigned)gSolis.soc_pct,
           isnan(gSolis.iChargeMax_A) ? 0.0f : gSolis.iChargeMax_A,
           isnan(gSolis.iDischMax_A) ? 0.0f : gSolis.iDischMax_A,
           (unsigned)gSolis.protections, (unsigned)gSolis.alarms);

  // Etat Modbus
  f.printf("MBUS : V=%.2fV I=%.1fA SOC=%.1f%% dV=%.0fmV  Ver=\"%s\"  Disp=\"%s\"\n\n",
           isnan(gMb.vPack) ? 0.0f : gMb.vPack,
           isnan(gMb.iPack) ? 0.0f : gMb.iPack,
           isnan(gMb.soc) ? 0.0f : gMb.soc,
           isnan(gMb.delta_mV) ? 0.0f : gMb.delta_mV,
           (g_bmsSoftVer[0] ? g_bmsSoftVer : "-"),
           (g_dispModeVal >= 0 ? modeLabel((uint8_t)g_dispModeVal) : "-"));
  f.close();
}

/*
static bool writeSoftVersionAscii(const char* ascii) {
  uint16_t regs[24];
  size_t L = strlen(ascii), k = 0;
  for (int i = 0; i < 24; ++i) {
    uint8_t c1 = (k < L) ? (uint8_t)ascii[k++] : 0;
    uint8_t c2 = (k < L) ? (uint8_t)ascii[k++] : 0;
    regs[i] = (uint16_t(c1) << 8) | uint16_t(c2);
  }
  return (bms.writeRegistersNoCount(DalyBMSModbus::REG_SOFT_VER_ASCII, regs, 24)
          == DalyBMSModbus::OK);  // envoi 0x10 SANS byte-count, echo 8 octets, CRC Low-High
}

static bool needsVersionNormalization(const char* s) {
  if (!s || !*s) return false;
  int dots = 0;
  for (const char* p = s; *p; ++p)
    if (*p == '.') ++dots;
  return (dots == 3);
}

static void normalizeVersion(char* s) {
  // remplace le 2e '.' par '-'
  int dots = 0;
  for (char* p = s; *p; ++p) {
    if (*p == '.') {
      ++dots;
      if (dots == 2) {
        *p = '-';
        return;
      }
    }
  }
}
*/

// ====== CAN : poll uniquement si vue CAN ======
static void pollCAN() {
  twai_message_t f;
  while (ESP32Can.readFrame(f, 0)) {
    g_lastCanFrame = f;
    decodeSolisCan_fields(f.identifier, f.data, f.data_length_code);
    g_canLastRxMs = millis();  // <-- ajoute ça
  }
}

static void CAN_recoveryTick() {
  uint32_t alerts = 0;
  (void)twai_read_alerts(&alerts, 0);  // non-bloquant

  // Entrée en recovery sur BUS_OFF
  if (alerts & TWAI_ALERT_BUS_OFF) {
    twai_initiate_recovery();
    g_canRecovering = true;
    g_canRecovT0 = millis();
  }

  // Pendant la recovery…
  if (g_canRecovering) {
    if (alerts & TWAI_ALERT_BUS_RECOVERED) {
      twai_start();
      g_canRecovering = false;
      g_canLastRxMs = millis();
    } else if (millis() - g_canRecovT0 > 1000) {
      // relance recovery si ça traine
      twai_initiate_recovery();
      g_canRecovT0 = millis();
    }
  }

  // Soft reset si plus de RX depuis 2s (bus “mort”) -> seulement si on lit le CAN
  if (!g_canRecovering && g_view == VIEW_CAN && (millis() - g_canLastRxMs > 2000)) {
    twai_stop();
    delay(5);
    twai_start();
    g_canLastRxMs = millis();
  }
}



// ====== Modbus : poll uniquement si vue Modbus / Soc ======
static void pollModbus() {
  if (g_mbComDisabled) return;  // désactivé jusqu'à OK
  const uint32_t now = millis();
  if (now - g_lastMbReqMs < MB_INTERVAL_MS) return;
  g_lastMbReqMs = now;

  bool ok = false;
  switch (g_mbPhase) {
    case 0:
      {  // V
        float v = 0;
        if (bms.readPackVoltage(v)) {
          gMb.vPack = v;
          ok = true;
        }
      }
      break;
    case 1:
      {  // I
        float i = 0;
        if (bms.readPackCurrent(i)) {
          gMb.iPack = i;
          ok = true;
        }
      }
      break;
    case 2:
      {  // SOC
        float s = 0;
        if (bms.readSocPercent(s)) {
          gMb.soc = s;
          ok = true;
        }
      }
      break;
    case 3:
      {  // Delta min/max
        float vMin, vMax;
        uint8_t iMin, iMax;
        if (bms.readCellMinMax(vMin, iMin, vMax, iMax)) {
          gMb.delta_mV = (vMax - vMin) * 1000.0f;
          ok = true;
        }
      }
      break;
    case 4:
      {  // Version soft (0x01AB, 24 regs) -- LECTURE SEULE
        uint16_t regs[24];
        if (bms.readRegisters(DalyBMSModbus::REG_SOFT_VER_ASCII, 24, regs) == DalyBMSModbus::OK) {
          regsToAscii(regs, 24, g_bmsSoftVer, sizeof(g_bmsSoftVer));
          g_softVerValid = !asciiIsNull(g_bmsSoftVer);
          // aucune tentative d'écriture/normalisation
          ok = true;
        }
      }
      break;
    case 5:
      {  // Mode afficheur (0x01F1, 4 regs)
        uint16_t regs[4];
        if (bms.readRegisters(DalyBMSModbus::REG_DISP_MODE_ASCII, 4, regs) == DalyBMSModbus::OK) {
          regsToAscii(regs, 4, g_dispModeAscii, sizeof(g_dispModeAscii));
          g_dispProgCapable = !asciiIsNull(g_dispModeAscii);  // si nul -> non programmable
          g_dispModeVal = g_dispProgCapable ? parseModeDigit(g_dispModeAscii) : -1;
          ok = true;  // on considère OK même si non programmable (on a une info)
        }
      }
      break;
  }
  if (ok) {
    gMb.valid = true;
    g_mbLastOkMs = now;
  }
  g_mbPhase = (g_mbPhase + 1) % 6;
}

static void pollModbusAlarms() {
  if (g_mbComDisabled) return;
  const uint32_t now = millis();
  if (now - g_lastAlarmReqMs < ALARM_INTERVAL_MS) return;
  g_lastAlarmReqMs = now;

  if (bms.readAlarmRegs(g_alarmRegs)) {  // lit 0x6D..0x73
    g_alarmValid = true;
    g_mbLastOkMs = now;
  }
}

// ====== Ecriture SOC (Modbus) ======
// (Assure-toi d'avoir REG_SOC_SET=0x0116 dans DalyBMSModbus.h)
static bool writeSocPercent(uint8_t pct) {
  pct = constrain(pct, 0, 100);
  const uint16_t raw = (uint16_t)pct * 10;  // 20% -> 0x00C8
  return (bms.writeRegister(DalyBMSModbus::REG_SOC_SET, raw) == DalyBMSModbus::OK);
}

// ====== Scan ID Modbus (1..9) ======
static bool scanModbusIdBlocking() {
  showMsg("Scan ID...");
  display.display();  // affiche tout de suite le bandeau

  uint8_t found = 0;
  bool ok = bms.autoDetect(found);  // essaie ID 1..9
  if (ok) {
    g_bmsId = found;
    bms.setID(found);
    gMb.valid = false;        // force refresh
    g_mbComDisabled = false;  // réactive
    g_mbLastOkMs = millis();  // reset watchdog
    char tmp[16];
    snprintf(tmp, sizeof(tmp), "ID=%u", g_bmsId);
    showMsg(tmp, 1200);
    logWriteParam("Début de communication", true);
    return true;
  } else {
    showMsg("Pas de com Modbus", 1500);
    g_mbComDisabled = true;  // stop requêtes jusqu'à un OK manuel
    return false;
  }
}

// Probe rapide d'un ID (sans perturber l'ID courant si échec)
static bool probeId(uint8_t id) {
  uint8_t old = g_bmsId;
  bms.setID(id);
  bool ok = bms.ping();  // ping = lit Vpack rapidement
  if (!ok) bms.setID(old);
  return ok;
}

static bool scanAnyModbusIdBlocking() {
  showMsg("Scan ID...");
  // display.display(); // affiche tout de suite le bandeau

  uint8_t found = 0;
  // -- timeout court UNIQUEMENT pour le scan --
  bms.setTimeout(MB_SCAN_TIMEOUT_MS);
  bool ok = bms.autoDetect(found);
  bms.setTimeout(MB_TIMEOUTMS);

  if (ok) {
    g_bmsId = found;
    bms.setID(found);
    gMb.valid = false;
    g_mbComDisabled = false;
    g_mbLastOkMs = millis();
    char tmp[16];
    snprintf(tmp, sizeof(tmp), "ID=%u", g_bmsId);
    showMsg(tmp, 1200);
    logWriteParam("Début de communication", true);
    return true;
  } else {
    showMsg("Pas de com Modbus", 1200);
    g_mbComDisabled = true;
    return false;
  }
}

static bool scanNextModbusIdBlocking() {
  if (g_bmsId < 1 || g_bmsId > 9) return scanAnyModbusIdBlocking();
  showMsg("Scan prochain ID...");
  // display.display();  // affiche tout de suite le bandeau

  const uint8_t start = g_bmsId;
  bms.setTimeout(MB_SCAN_TIMEOUT_MS);  // timeout court pendant la prospection
  for (uint8_t step = 1; step <= 9; ++step) {
    uint8_t cand = ((start - 1 + step) % 9) + 1;
    if (probeId(cand)) {
      g_bmsId = cand;
      bms.setID(cand);
      gMb.valid = false;
      g_mbComDisabled = false;
      g_mbLastOkMs = millis();
      char tmp[16];
      snprintf(tmp, sizeof(tmp), "ID=%u", g_bmsId);
      showMsg(tmp, 1200);
      logWriteParam("Début de communication", true);
      bms.setTimeout(MB_TIMEOUTMS);  // RESTAURE
      return true;
    }
  }
  bms.setTimeout(MB_TIMEOUTMS);  // RESTAURE
  showMsg("Aucun autre ID", 1200);
  return false;
}

// Libellés courts des modes (ligne UI)
static const char* modeLabel(uint8_t m) {
  static const char* L[] = {
    "Blanc 20%",
    "Blanc 40%",
    "Blanc 70%",
    "Blanc 100%",
    "Rouges seules",
    "SOC 40% constant",
    "Test 10B+5R 100%",
    "Afficher ID batterie"
  };
  return (m <= 7) ? L[m] : "-";
}

// Ecriture du mode afficheur : 0x01F1..0x01F4 en 0x10 (4 regs) SANS byte count
static bool writeDisplayMode(uint8_t val) {
  val = constrain(val, 0u, 7u);
  uint16_t regs[4] = {
    uint16_t(uint16_t('0' + val) << 8),  // ex: mode=2 -> 0x3200 => "32 00"
    0x0000, 0x0000, 0x0000
  };
  return (bms.writeRegistersNoCount(0x01F1, regs, 4) == DalyBMSModbus::OK);
}


// ====== Rendu (SSD1306) : tout sous la ligne (y >= 12) ======
static void drawFooterView() {
  display.setCursor(0, 56);
  if (g_view == VIEW_MODBUS || g_view == VIEW_ALARMS) {
    if (g_mbComDisabled) display.print(F("OK: Rechercher ID"));
    else display.print(F("OK: Prochain ID"));
  } else if (g_view == VIEW_SOC_HOME) {
    if (g_mbComDisabled) display.print(F("OK: Rechercher ID"));
    else display.print(F("OK: Editer"));
  } else if (g_view == VIEW_DISPLAY) {
    if (g_mbComDisabled) display.print(F("OK: Rechercher ID"));
    else if (!g_dispProgCapable) display.print(F("Non programmable"));
    else display.print(F("OK: Editer"));
  }
}

// --- Page CAN au format demandé ---
static void drawCanPage() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);

  // Ligne 1
  display.setCursor(0, 16);
  display.print(F("Infos CAN Bus"));

  // Ligne 2 : "--.--V --.-A  --%"
  display.setCursor(0, 26);
  if (isnan(gSolis.vPack_V)) {
    display.print(F("--.--V "));
  } else {
    display.print(gSolis.vPack_V, 2);
    display.print(F("V "));
  }

  if (isnan(gSolis.iPack_A)) {
    display.print(F("--.-A  "));
  } else {
    display.print(gSolis.iPack_A, 1);
    display.print(F("A  "));
  }

  display.print((unsigned)gSolis.soc_pct);
  display.print(F("%"));

  // Ligne 3 : "C: iChargeMax_A  D: iDischMax_A"
  display.setCursor(0, 36);
  display.print(F("C: "));
  if (isnan(gSolis.iChargeMax_A)) display.print(F("--.-"));
  else display.print(gSolis.iChargeMax_A, 1);
  display.print(F("  D: "));
  if (isnan(gSolis.iDischMax_A)) display.print(F("--.-"));
  else display.print(gSolis.iDischMax_A, 1);

  // Ligne 4 : "P : protections A: alarms"
  display.setCursor(0, 46);
  display.print(F("Protection: "));
  display.print(gSolis.protections);
  display.setCursor(0, 56);
  display.print(F("Alarm: "));
  display.print(gSolis.alarms);

  drawFooterView();
  drawOverlayMsg();
}

static void drawMbPage() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);

  // Titre
  display.setCursor(0, 16);
  display.print(F("Infos MODBUS ID="));
  display.print(g_bmsId);

  // Ligne 2 : "--.--V --.-A --.-%"
  display.setCursor(0, 26);
  if (!isnan(gMb.vPack)) {
    display.print(gMb.vPack, 2);
    display.print(F("V "));
  } else {
    display.print(F("--.--V "));
  }

  if (!isnan(gMb.iPack)) {
    display.print(gMb.iPack, 1);
    display.print(F("A "));
  } else {
    display.print(F("--.-A "));
  }

  if (!isnan(gMb.soc)) {
    display.print(gMb.soc, 1);
    display.print(F("%"));
  } else {
    display.print(F("--.-%"));
  }

  // Ligne 3 : "V: (version actuel soft du bms)"
  display.setCursor(0, 36);
  display.print(F("V Hard-soft: "));
  if (g_softVerValid && g_bmsSoftVer[0]) {
    display.print(g_bmsSoftVer);
  } else {
    display.print('-');
  }

  // Ligne 4 : "Mode afficheur: -"
  display.setCursor(0, 46);
  display.print(F("Aff: "));
  if (g_mbComDisabled) {
    display.print('-');
  } else if (!g_dispProgCapable) {
    display.print(F("Non programmable"));
  } else if (g_dispModeVal >= 0) {
    display.print(modeLabel((uint8_t)g_dispModeVal));
  } else {
    display.print('-');
  }

  drawFooterView();
  drawOverlayMsg();
}

static void drawDisplayPage() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);

  display.setCursor(0, 16);
  display.print(F("Afficheur batterie"));

  display.setCursor(0, 26);
  display.print(F("Mode actuel : "));
  if (g_dispModeVal >= 0) {
    display.print(g_dispModeVal);
  } else {
    display.print('-');
  }

  display.setCursor(0, 36);
  if (!g_dispProgCapable) {
    display.print(F("Non programmable"));
  } else if (g_dispModeVal >= 0) {
    display.print(modeLabel((uint8_t)g_dispModeVal));
  }

  drawFooterView();
  drawOverlayMsg();
}

static void drawEditDisplay() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);

  display.setCursor(0, 16);
  display.print(F("Choix mode afficheur"));

  display.setCursor(0, 26);
  display.print(F("Mode: "));
  display.print(g_dispEditVal);

  display.setCursor(0, 36);
  display.print(modeLabel((uint8_t)g_dispEditVal));

  display.setCursor(0, 56);
  display.print(F("Haut/Bas: +/-   OK: Envoyer"));
}

static void drawSocHomePage() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(0, 16);
  display.print(F("Editer le % batterie"));

  display.setCursor(0, 36);
  display.print(F("% Actuel: "));
  if (!isnan(gMb.soc)) {
    display.print(gMb.soc, 1);
    display.print(F(" %"));
  } else {
    display.print(F("--.- %"));
  }

  drawFooterView();
  drawOverlayMsg();
}

static void drawEditSoc() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(0, 16);
  display.print(F("EDIT SOC"));
  display.setCursor(40, 36);
  display.print((unsigned)g_editSocPct);
  display.print(F(" %"));
  display.setCursor(0, 56);
  display.print(F("Haut/Bas: +/-2%   OK: Envoyer"));
}

static void drawAlarmsPage() {
  display.fillRect(0, 12, SCREEN_WIDTH, SCREEN_HEIGHT - 12, SSD1306_BLACK);
  display.setCursor(0, 16);
  display.print(F("MODBUS Alarme ID="));
  display.print(g_bmsId);

  char lines[5][22];
  uint8_t n = 0;

  if (!g_alarmValid) {
    addLine(lines, n, "Lecture en cours...");
  } else {
    // Récup octets
    uint8_t a6dL = g_alarmRegs[0] & 0xFF, a6dH = g_alarmRegs[0] >> 8;
    uint8_t a6eL = g_alarmRegs[1] & 0xFF, a6eH = g_alarmRegs[1] >> 8;
    uint8_t a6fL = g_alarmRegs[2] & 0xFF, a6fH = g_alarmRegs[2] >> 8;
    uint8_t a70L = g_alarmRegs[3] & 0xFF, a70H = g_alarmRegs[3] >> 8;
    // g_alarmRegs[4] = 0x71 (reservé)
    uint8_t a72L = g_alarmRegs[5] & 0xFF, a72H = g_alarmRegs[5] >> 8;
    uint8_t a73L = g_alarmRegs[6] & 0xFF, a73H = g_alarmRegs[6] >> 8;
    // (g_alarmRegs[7], g_alarmRegs[8] si présents selon variantes, on ignore)

    // 0x6D low
    addLineLvl(lines, n, "Cell OV", (a6dL)&0x07);
    addLineLvl(lines, n, "Cell UV", (a6dL >> 3) & 0x07);
    if (a6dL & 0x40) addLine(lines, n, "Chargeur intell. OK");
    if (a6dL & 0x80) addLine(lines, n, "Chargeur intell. ERR");

    // 0x6D high
    addLineLvl(lines, n, "DeltaV cell", (a6dH)&0x07);
    addLineLvl(lines, n, "T chg haute", (a6dH >> 3) & 0x07);
    if (a6dH & 0x40) addLine(lines, n, "Dechargeur intell. OK");
    if (a6dH & 0x80) addLine(lines, n, "Dechargeur intell. ERR");

    // 0x6E low
    addLineLvl(lines, n, "T chg basse", (a6eL)&0x07);
    addLineLvl(lines, n, "T dch haute", (a6eL >> 3) & 0x07);
    if (a6eL & 0x40) addLine(lines, n, "MOS chg T haute");
    if (a6eL & 0x80) addLine(lines, n, "MOS chg capteur");

    // 0x6E high
    addLineLvl(lines, n, "T dch basse", (a6eH)&0x07);
    addLineLvl(lines, n, "DeltaT eleve", (a6eH >> 3) & 0x07);
    if (a6eH & 0x40) addLine(lines, n, "MOS dch T haute");
    if (a6eH & 0x80) addLine(lines, n, "MOS dch capteur");

    // 0x6F low
    addLineLvl(lines, n, "Pack surtension", (a6fL)&0x07);
    addLineLvl(lines, n, "Pack sous-tens.", (a6fL >> 3) & 0x07);
    if (a6fL & 0x40) addLine(lines, n, "Court-circuit");

    // 0x6F high
    addLineLvl(lines, n, "OC charge", (a6fH)&0x07);
    addLineLvl(lines, n, "OC decharge", (a6fH >> 3) & 0x07);
    if (a6fH & 0x40) addLine(lines, n, "Chg interdite (Vbasse)");
    if (a6fH & 0x80) addLine(lines, n, "Dch interdite (Vhaute)");

    // 0x70 low
    addLineLvl(lines, n, "SOC bas", (a70L)&0x07);
    addLineLvl(lines, n, "SOH bas", (a70L >> 3) & 0x07);
    if (a70L & 0x80) addLine(lines, n, "Parallele echec");

    // 0x70 high
    addLineLvl(lines, n, "MOS T haute", (a70H)&0x07);
    addLineLvl(lines, n, "Emballement T", (a70H >> 3) & 0x07);

    // 0x72 high (flags)
    if (a72H & 0x01) addLine(lines, n, "AFE puce defaut");
    if (a72H & 0x02) addLine(lines, n, "AFE comm defaut");
    if (a72H & 0x04) addLine(lines, n, "AFE echant defaut");
    if (a72H & 0x08) addLine(lines, n, "Detect V defaut");
    if (a72H & 0x10) addLine(lines, n, "Ligne V ouverte");
    if (a72H & 0x20) addLine(lines, n, "Detect Vtotal defaut");
    if (a72H & 0x40) addLine(lines, n, "Detect courant defaut");
    if (a72H & 0x80) addLine(lines, n, "Detect T defaut");

    // 0x73 low (flags)
    if (a73L & 0x01) addLine(lines, n, "Ligne T ouverte");
    if (a73L & 0x02) addLine(lines, n, "EEPROM defaut");
    if (a73L & 0x04) addLine(lines, n, "FLASH defaut");
    if (a73L & 0x08) addLine(lines, n, "RTC defaut");
    if (a73L & 0x10) addLine(lines, n, "MOS charge defaut");
    if (a73L & 0x20) addLine(lines, n, "MOS decharge defaut");
    if (a73L & 0x40) addLine(lines, n, "MOS precharge def.");
    if (a73L & 0x80) addLine(lines, n, "Precharge echec");

    // 0x73 high (statuts / commandes)
    if (a73H & 0x01) addLine(lines, n, "Cmd off CHG");
    if (a73H & 0x02) addLine(lines, n, "Cmd off DCH");
    if (a73H & 0x04) addLine(lines, n, "Inter off CHG");
    if (a73H & 0x08) addLine(lines, n, "Inter off DCH");
    if (a73H & 0x10) addLine(lines, n, "Ventil en marche");
    if (a73H & 0x20) addLine(lines, n, "Chauffage en marche");
    if (a73H & 0x40) addLine(lines, n, "Limiteur courant");
    // (bit7 non spécifié)
  }

  if (n == 0) addLine(lines, n, "Aucune alarme");

  // affichage des lignes (max 5)
  int16_t y = 28;
  for (uint8_t i = 0; i < n; ++i, y += 10) {
    display.setCursor(0, y);
    display.print(lines[i]);
  }

  drawFooterView();
  drawOverlayMsg();
}

// ====== Hooks base ======
void ProgB_setup() {
  // RS485
  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);  // RX par defaut
  RS.begin(9600, SERIAL_8N1, RS485_RX, RS485_TX);
  bms.setScanInterframeMs(8);    // 5..10 ms ; 8 ms marche très bien
  bms.setTimeout(MB_TIMEOUTMS);  // 300 ms pour l’exploitation normale

  // LEDs / buzzer
  pinMode(PIN_LED_VERTE, OUTPUT);
  pinMode(PIN_LED_ROUGE, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  LEDv(false);
  LEDr(false);

  // SD
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
#ifdef PIN_SD_CD
  pinMode(PIN_SD_CD, INPUT_PULLUP);
  if (digitalRead(PIN_SD_CD) == LOW) {  // carte insérée ?
    g_sdOK = SD.begin(PIN_SD_CS);
  } else {
    g_sdOK = SD.begin(PIN_SD_CS);  // tente quand même
  }
#else
  g_sdOK = SD.begin(PIN_SD_CS);
#endif
  if (g_sdOK) SD.mkdir("/LOG");

  // CAN
  ESP32Can.setPins(CAN_TX_PIN, CAN_RX_PIN);
  ESP32Can.setSpeed(ESP32Can.convertSpeed(500));  // 500 kbit/s
  ESP32Can.begin();
  g_canLastRxMs = millis();

  // Activer les alerts utiles : bus off, recovery, erreurs, etc.
  twai_reconfigure_alerts(
    TWAI_ALERT_BUS_OFF | TWAI_ALERT_RECOVERY_IN_PROGRESS | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_ABOVE_ERR_WARN | TWAI_ALERT_ERR_PASS | TWAI_ALERT_TX_FAILED,
    /*store_flags*/ nullptr);


  // UI
  g_view = VIEW_CAN;
  g_mode = MODE_VIEW;
  g_editSocPct = 8;
  g_lastSendMsg[0] = '\0';
  g_sendMsgUntilMs = 0;

  // Modbus scheduler
  g_mbPhase = 0;
  g_lastMbReqMs = 0;
  g_mbLastOkMs = millis();
  g_mbComDisabled = false;
}

void ProgB_loop() {

  // ====== POLLS selon la page ======
  if (g_mode == MODE_VIEW && g_view == VIEW_CAN) {
    // CAN seul
    pollCAN();
  } else {
    // Sur pages Modbus (MODBUS / SOC / ALARMS / DISPLAY), on interroge Modbus
    if (g_view == VIEW_ALARMS) {
      pollModbusAlarms();
    } else {
      pollModbus();  // inclut V/I/SOC/Delta + Version + Mode
    }

    // Watchdog Modbus : si aucune réponse valide > 1000ms, tentative de scan
    if (!g_mbComDisabled) {
      uint32_t now = millis();
      if (now - g_mbLastOkMs > 1000) {
        (void)scanAnyModbusIdBlocking();  // réactive si trouvé, sinon désactive
      }
    }
  }



  // ====== UI ======
  if (g_mode == MODE_VIEW) {
    if (BtnUpEdge()) g_view = (g_view == VIEW_CAN) ? VIEW_DISPLAY : (ViewPage)(g_view - 1);
    if (BtnDownEdge()) g_view = (ViewPage)((g_view + 1) % 5);  // 5 pages

    if (BtnOkEdge()) {
      if (g_view == VIEW_MODBUS) {
        if (!g_mbComDisabled) (void)scanNextModbusIdBlocking();
        else {
          if (scanAnyModbusIdBlocking()) g_mbLastOkMs = millis();
        }
      } else if (g_view == VIEW_ALARMS) {
        if (!g_mbComDisabled) (void)scanNextModbusIdBlocking();
        else {
          if (scanAnyModbusIdBlocking()) g_mbLastOkMs = millis();
        }
      } else if (g_view == VIEW_SOC_HOME) {
        if (!g_mbComDisabled) g_mode = MODE_EDIT_SOC;
        else {
          if (scanAnyModbusIdBlocking()) g_mbLastOkMs = millis();
        }
      } else if (g_view == VIEW_DISPLAY) {
        if (g_mbComDisabled) {
          if (scanAnyModbusIdBlocking()) g_mbLastOkMs = millis();
        } else if (!g_dispProgCapable) {
          showMsg("Non programmable", 1200);
        } else {
          g_dispEditVal = (g_dispModeVal >= 0) ? g_dispModeVal : 0;
          g_mode = MODE_EDIT_DISPLAY;
        }
      }
    }

  } else if (g_mode == MODE_EDIT_DISPLAY) {
    if (BtnUpEdge() && g_dispEditVal < 7) ++g_dispEditVal;
    if (BtnDownEdge() && g_dispEditVal > 0) --g_dispEditVal;
    if (BtnOkEdge()) {
      bool ok = writeDisplayMode((uint8_t)g_dispEditVal);
      if (ok) beepOK();
      else beepERR();

      snprintf(g_lastSendMsg, sizeof(g_lastSendMsg), ok ? "Mode OK" : "Mode ERR");
      g_sendMsgUntilMs = millis() + 1500;
      g_mode = MODE_VIEW;
      g_view = VIEW_DISPLAY;
      logWriteParam("Ecriture Afficheur", ok);
      g_mbPhase = 5;      // prochaine requête = lire mode
      g_lastMbReqMs = 0;  // poll immédiat
    }

  } else {  // MODE_EDIT_SOC
    if (BtnUpEdge() && g_editSocPct <= 98) g_editSocPct += 2;
    if (BtnDownEdge() && g_editSocPct >= 2) g_editSocPct -= 2;
    if (BtnOkEdge()) {
      bool ok = writeSocPercent(g_editSocPct);
      if (ok) beepOK();
      else beepERR();
      logWriteParam("Edition SOC", ok);
      snprintf(g_lastSendMsg, sizeof(g_lastSendMsg), ok ? "SOC OK" : "SOC ERR");
      g_sendMsgUntilMs = millis() + 1500;
      g_mode = MODE_VIEW;
      g_view = VIEW_SOC_HOME;
    }
  }

  // ====== RENDU sous la ligne ======
  if (g_mode == MODE_EDIT_SOC) drawEditSoc();
  else if (g_mode == MODE_EDIT_DISPLAY) drawEditDisplay();
  else if (g_view == VIEW_CAN) drawCanPage();
  else if (g_view == VIEW_MODBUS) drawMbPage();
  else if (g_view == VIEW_SOC_HOME) drawSocHomePage();
  else if (g_view == VIEW_ALARMS) drawAlarmsPage();
  else drawDisplayPage();  // VIEW_DISPLAY

  ledsUpdate();
  CAN_recoveryTick();
}
