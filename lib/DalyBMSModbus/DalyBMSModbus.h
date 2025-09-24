#pragma once
#include <Arduino.h>

/**
 * DalyBMSModbus - Driver "Modbus-like" sur UART pour BMS Daly/HKMS (et assimilés).
 *
 * Protocole (résumé) :
 *   - Requête:  ADDR_TX = 0x80 + ID   (ID ∈ [1..9])
 *   - Réponse:  ADDR_RX = 0x50 + ID
 *   - Fonctions supportées: 0x03 (Read Holding), 0x06 (Write Single), 0x10 (Write Multiple)
 *   - CRC16 Modbus (poly 0xA001), ordre Low-High en fin de trame
 *   - Données 16 bits big-endian
 *
 * Câblage typique RS-485 : un transceiver (SN65HVD, MAX3485...), DE/RE piloté par un GPIO.
 * Vitesse standard: 9600 8N1 (adapte si besoin).
 */

// Active les logs de debug sur Serial (mettre à 1 pour déboguer)
#ifndef DALY_BMS_DEBUG
#define DALY_BMS_DEBUG 0
#endif

// Nombre max de cellules gérées par la lib (taille des buffers haut-niveau)
#ifndef DALY_BMS_MAX_CELLS
#define DALY_BMS_MAX_CELLS 48
#endif

class DalyBMSModbus {
public:
  // Codes de résultat
  enum Result : uint8_t {
    OK = 0,
    TIMEOUT,
    BAD_CRC,
    BAD_ADDR,
    BAD_CMD,
    SHORT_FRAME,
    PARAM_ERR
  };

  // Registres usuels (adapter si ta table diffère)
  enum Reg : uint16_t {
    REG_CELL0 = 0x0000,  // tensions cellule 0..N (mV -> *0.001V)
    // ... jusqu'à REG_CELL0 + 0x2F (48 cellules max)
    REG_T_BATT0 = 0x0030,      // températures (offset +40°C)
    REG_V_PACK = 0x0038,       // 0.1 V
    REG_I_PACK = 0x0039,       // 0.1 A, offset 30000, charge négative
    REG_SOC = 0x003A,          // "raw/10" -> %
    REG_CELL_MAX_mV = 0x003E,  // mV
    REG_CELL_MAX_IDX = 0x003F,
    REG_CELL_MIN_mV = 0x0040,
    REG_CELL_MIN_IDX = 0x0041,
    REG_MOS_TEMP = 0x005A,      // offset +40°C
    REG_AMBIENT_TEMP = 0x005B,  // offset +40°C
    REG_HEATING_TEMP = 0x005C,  // offset +40°C
    

    // Bloc alarmes / statuts
    REG_ALARM0 = 0x006D,  // 0x6D..0x73 (9 registres)

    // edition soc
    REG_SOC_SET = 0x0116,  // écrire %*10 (ex: 20% -> 200 -> 0x00C8)

    // ---- Infos ASCII (version / afficheur) ----
    REG_SOFT_VER_ASCII = 0x01AB,   // 24 registres (48 octets)
    REG_DISP_MODE_ASCII = 0x01F1,  // 4 registres (8 octets ASCII)


    // Commandes MOS (R/W 0/1)
    REG_CHG_MOS_CTRL = 0x0121,
    REG_DSG_MOS_CTRL = 0x0122
  };

  // --- Construction & configuration ---
  // port : HardwareSerial / Stream valide (Serial, Serial1, etc.)
  // id   : 1..9
  // deRePin : broche qui pilote DE/RE (HIGH=TX, LOW=RX). Mettre -1 si non utilisé (TTL direct).
  // timeoutMs : délai de lecture (ms)
  DalyBMSModbus(Stream& port, uint8_t id = 1, int8_t deRePin = -1, uint16_t timeoutMs = 200);

  void setID(uint8_t id);
  uint8_t id() const {
    return _id;
  }
  void setTimeout(uint16_t ms) {
    _timeout = ms;
  }
  void setDeRePin(int8_t pin);

  // Détection de l'ID (essaie 1..9 sur un registre neutre)
  // Retourne true si trouvé, remplit foundId et fixe l'ID interne.
  //bool autoDetect(uint8_t& foundId);

  // --- Couche "raw" Modbus-like ---
  Result readRegisters(uint16_t start, uint16_t count, uint16_t* out /*count*/);
  Result writeRegister(uint16_t reg, uint16_t value);
  Result writeRegisters(uint16_t start, const uint16_t* data, uint16_t count);
  Result writeRegistersNoCount(uint16_t startAddr, const uint16_t* regs, uint16_t nRegs);


  // --- Accès haut-niveau (renvoient true si OK) ---
  bool readPackVoltage(float& volts);                                // Vpack = reg * 0.1 V
  bool readPackCurrent(float& amps);                                 // Ipack = (raw-30000) * 0.1 A (charge négative)
  bool readSocPercent(float& soc_percent);                           // % = raw / 10
  bool readTemps(float& t_mos, float& t_ambient, float& t_heating);  // °C = raw - 40
  bool readCellVoltage(uint8_t cellIndex, float& volts);
  bool readCells(uint8_t startIndex, uint8_t count, float* voltsOut /*count*/);
  bool readCellMinMax(float& vMin, uint8_t& idxMin, float& vMax, uint8_t& idxMax);

  bool readAlarmRegs(uint16_t out[9]);

  bool controlChargeMos(bool on);     // write 0/1
  bool controlDischargeMos(bool on);  // write 0/1

  // Ping simple (lit Vpack)
  bool ping();

  // Erreur précédente
  Result lastError() const {
    return _lastErr;
  }
  const char* lastErrorString() const;

private:
  Stream& _s;
  uint8_t _id;
  uint8_t _txAddr;  // 0x80 + ID
  uint8_t _rxAddr;  // 0x50 + ID
  int8_t _deRePin;
  uint16_t _timeout;
  Result _lastErr;
  uint16_t _scanInterGapMs = 5;  // par défaut 5ms

  // --- Outils internes ---
  static uint16_t crc16_modbus(const uint8_t* data, size_t len);  // CRC Low-High
  void driverTx(bool on);
  void flushInput();
  bool readExact(uint8_t* buf, size_t n, uint16_t timeout);
  bool readReplyHeader(uint8_t& addr, uint8_t& cmd, uint8_t& len);
  bool readAndCheckCRC(uint8_t* buf, size_t totalLen);

  static inline uint16_t be16(const uint8_t* p) {
    return (uint16_t(p[0]) << 8) | p[1];
  }
  static inline float temp_from_raw(uint16_t raw) {
    return float(int32_t(raw) - 40);
  }

public:
  bool autoDetect(uint8_t& found);
  void setScanInterframeMs(uint16_t ms) {
    _scanInterGapMs = ms;
  }
};
