#ifndef REVAW_GAMEBOY_CONFIG_H
#define REVAW_GAMEBOY_CONFIG_H

// =================== Écran ===================
#define OLED_ADDR 0x3C
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

// =================== Brochage ===================
constexpr int PIN_BUZZER = 25;  // AO3400A -> buzzer passif (tone)
constexpr int PIN_LED_VERTE = 27;
constexpr int PIN_LED_ROUGE = 26;

constexpr int PIN_SD_CS = 5;
constexpr int PIN_SD_MOSI = 23;
constexpr int PIN_SD_MISO = 19;
constexpr int PIN_SD_SCK = 18;
constexpr int PIN_SD_CD = 33;  // si utilisé: actif bas, INPUT_PULLUP

constexpr int PIN_BTN_HAUT = 36;  // (pull-up externes sur la carte)
constexpr int PIN_BTN_BAS = 39;
constexpr int PIN_BTN_OK = 0;

constexpr int PIN_I2C_SDA = 21;
constexpr int PIN_I2C_SCL = 22;

constexpr int PIN_CELL_EN = 32;   // Gate 2N7002
constexpr int PIN_CELL_ADC = 35;  // ADC cellule
constexpr int PIN_EXT_ADC = 34;   // ADC détection carte

// =================== Calibrations ===================
// Coeff batterie (V/count) – variable runtime chargée depuis NVS
extern float g_cell_v_per_cnt;

// Plage SOC
constexpr float SOC_VMIN = 3.10f;
constexpr float SOC_VMAX = 4.15f;

// Version (utilisée par ProgA OTA)
#define FW_VERSION "v0.7"

// =================== Seuils programmes (ADC34 raw) ===================
// 0 .. 100     -> Prog A
// 100 .. 500   -> Prog B
// 500 .. 1000  -> Prog C
//  -> Prog D
//  -> Prog E
//  -> Prog F
//  -> Prog G
//  -> Prog H
// 4000 .. +inf -> Prog I
constexpr int THR_A_MAX = 100;
constexpr int THR_B_MAX = 500;
constexpr int THR_C_MAX = 1000;
constexpr int THR_D_MAX = 1500;
constexpr int THR_E_MAX = 2000;
constexpr int THR_F_MAX = 2500;
constexpr int THR_G_MAX = 3000;
constexpr int THR_H_MAX = 3500;
constexpr int THR_I_MIN = 4000;

// ========= Gestion des boutons (type commun) =========
struct Btn {
  int pin;
  bool activeLow;
  bool state;  // stable
  bool lastStable;
  bool lastRaw;
  uint32_t tDeb;
};

// ===== Boutons: API globale (bips auto dans la base) =====
void Buttons_Begin();
void Buttons_PollAndBeep();       // à appeler à chaque loop dans la base

// Edge getters (clear-on-read) utilisables dans tous les Prog*.ino :
bool BtnUpEdge();
bool BtnDownEdge();
bool BtnOkEdge();


#endif  // REVAW_GAMEBOY_CONFIG_H
