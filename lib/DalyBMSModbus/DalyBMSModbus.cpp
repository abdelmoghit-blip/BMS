#include "DalyBMSModbus.h"

#if DALY_BMS_DEBUG
#define DBG(...) \
  do { Serial.printf(__VA_ARGS__); } while (0)
#else
#define DBG(...) \
  do { \
  } while (0)
#endif

DalyBMSModbus::DalyBMSModbus(Stream& port, uint8_t id, int8_t deRePin, uint16_t timeoutMs)
  : _s(port), _id(1), _txAddr(0x81), _rxAddr(0x51), _deRePin(-1), _timeout(timeoutMs), _lastErr(OK) {
  setID(id);
  setDeRePin(deRePin);
}

void DalyBMSModbus::setID(uint8_t id) {
  if (id < 1) id = 1;
  if (id > 9) id = 9;
  _id = id;
  _txAddr = 0x80 + id;  // 0x81..0x89
  _rxAddr = 0x50 + id;  // 0x51..0x59
}

void DalyBMSModbus::setDeRePin(int8_t pin) {
  _deRePin = pin;
  if (pin >= 0) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);  // RX par défaut
  }
}

void DalyBMSModbus::driverTx(bool on) {
  if (_deRePin >= 0) digitalWrite(_deRePin, on ? HIGH : LOW);
}

void DalyBMSModbus::flushInput() {
  // Vide tout ce qui traîne côté RX
  uint32_t t0 = millis();
  while (_s.available() && (millis() - t0) < 5) {
    _s.read();
  }
}

uint16_t DalyBMSModbus::crc16_modbus(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc = crc >> 1;
    }
  }
  return crc;  // à transmettre Low, High
}

bool DalyBMSModbus::autoDetect(uint8_t &found) {
  uint8_t saved = _id;
  for (uint8_t id = 1; id <= 9; ++id) {
    setID(id);
    flushInput();                 // vider toute réponse parasite
    delay(_scanInterGapMs);       // >>> inter-frame idle

    if (ping()) {                 // ex: lit 0x0038
      found = id;
      return true;
    }

    // garde un gap avant l’essai suivant
    delay(_scanInterGapMs);
  }
  setID(saved);
  return false;
}

bool DalyBMSModbus::readExact(uint8_t* buf, size_t n, uint16_t timeout) {
  size_t got = 0;
  uint32_t t0 = millis();
  while (got < n) {
    if (_s.available()) {
      buf[got++] = (uint8_t)_s.read();
    } else if ((uint16_t)(millis() - t0) > timeout) {
      return false;
    }
    delayMicroseconds(40);
  }
  return true;
}

bool DalyBMSModbus::readReplyHeader(uint8_t& addr, uint8_t& cmd, uint8_t& len) {
  if (!readExact(&addr, 1, _timeout)) return false;
  if (!readExact(&cmd, 1, _timeout)) return false;
  if (cmd == 0x03) {
    if (!readExact(&len, 1, _timeout)) return false;
  } else {
    len = 0;
  }
  return true;
}

bool DalyBMSModbus::readAndCheckCRC(uint8_t* buf, size_t totalLen) {
  if (totalLen < 2) return false;
  uint16_t crcCalc = crc16_modbus(buf, totalLen - 2);
  uint16_t crcGot = (uint16_t)buf[totalLen - 2] | ((uint16_t)buf[totalLen - 1] << 8);  // Low-High
  return (crcCalc == crcGot);
}

// ----------- RAW 0x03 -----------
DalyBMSModbus::Result DalyBMSModbus::readRegisters(uint16_t start, uint16_t count, uint16_t* out) {
  if (!out || count == 0 || count > 127) {
    _lastErr = PARAM_ERR;
    return _lastErr;
  }

  uint8_t req[8];
  req[0] = _txAddr;
  req[1] = 0x03;
  req[2] = (uint8_t)(start >> 8);
  req[3] = (uint8_t)(start & 0xFF);
  req[4] = (uint8_t)(count >> 8);
  req[5] = (uint8_t)(count & 0xFF);
  uint16_t crc = crc16_modbus(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);         // Low
  req[7] = (uint8_t)((crc >> 8) & 0xFF);  // High

  flushInput();
  driverTx(true);
  _s.write(req, sizeof(req));
  _s.flush();
  delayMicroseconds(200);
  driverTx(false);

  uint8_t addr = 0, cmd = 0, len = 0;
  if (!readReplyHeader(addr, cmd, len)) {
    _lastErr = TIMEOUT;
    return _lastErr;
  }
  if (addr != _rxAddr) {
    _lastErr = BAD_ADDR;
    return _lastErr;
  }
  if (cmd != 0x03) {
    _lastErr = BAD_CMD;
    return _lastErr;
  }

  const size_t payloadLen = len;            // bytes
  const size_t totalTail = payloadLen + 2;  // + CRC
  static uint8_t buf[270];
  if (payloadLen > sizeof(buf) - 3) {
    _lastErr = SHORT_FRAME;
    return _lastErr;
  }

  buf[0] = addr;
  buf[1] = cmd;
  buf[2] = len;
  if (!readExact(buf + 3, totalTail, _timeout)) {
    _lastErr = TIMEOUT;
    return _lastErr;
  }
  if (!readAndCheckCRC(buf, 3 + totalTail)) {
    _lastErr = BAD_CRC;
    return _lastErr;
  }

  if (payloadLen != count * 2) {
    _lastErr = SHORT_FRAME;
    return _lastErr;
  }
  const uint8_t* p = buf + 3;
  for (uint16_t i = 0; i < count; ++i) out[i] = be16(p + 2 * i);

  _lastErr = OK;
  return _lastErr;
}

// ----------- RAW 0x06 -----------
DalyBMSModbus::Result DalyBMSModbus::writeRegister(uint16_t reg, uint16_t value) {
  uint8_t req[8];
  req[0] = _txAddr;
  req[1] = 0x06;
  req[2] = (uint8_t)(reg >> 8);
  req[3] = (uint8_t)(reg & 0xFF);
  req[4] = (uint8_t)(value >> 8);
  req[5] = (uint8_t)(value & 0xFF);
  uint16_t crc = crc16_modbus(req, 6);
  req[6] = (uint8_t)(crc & 0xFF);
  req[7] = (uint8_t)((crc >> 8) & 0xFF);

  flushInput();
  driverTx(true);
  _s.write(req, sizeof(req));
  _s.flush();
  delayMicroseconds(200);
  driverTx(false);

  uint8_t reply[8];
  if (!readExact(reply, 8, _timeout)) {
    _lastErr = TIMEOUT;
    return _lastErr;
  }
  if (reply[0] != _rxAddr) {
    _lastErr = BAD_ADDR;
    return _lastErr;
  }
  if (reply[1] != 0x06) {
    _lastErr = BAD_CMD;
    return _lastErr;
  }
  if (!readAndCheckCRC(reply, 8)) {
    _lastErr = BAD_CRC;
    return _lastErr;
  }

  _lastErr = OK;
  return _lastErr;
}

// ----------- RAW 0x10 -----------
DalyBMSModbus::Result
DalyBMSModbus::writeRegistersNoCount(uint16_t start, const uint16_t* data, uint16_t count) {
  if (!data || count == 0 || count > 127) {
    _lastErr = PARAM_ERR;
    return _lastErr;
  }

  // Trame SANS byte count :
  // [TX_ADDR][0x10][start_H][start_L][count_H][count_L] [data... big-endian] [CRC lo][CRC hi]

  
  static uint8_t req[270];
  size_t idx = 0;

  req[idx++] = _txAddr;
  req[idx++] = 0x10;
  req[idx++] = (uint8_t)(start >> 8);
  req[idx++] = (uint8_t)(start & 0xFF);
  req[idx++] = (uint8_t)(count >> 8);
  req[idx++] = (uint8_t)(count & 0xFF);

  for (uint16_t i = 0; i < count; i++) {
    req[idx++] = (uint8_t)(data[i] >> 8);  // high byte d’abord (big-endian par mot)
    req[idx++] = (uint8_t)(data[i] & 0xFF);
  }

  uint16_t crc = crc16_modbus(req, idx);
  req[idx++] = (uint8_t)(crc & 0xFF);         // CRC Low
  req[idx++] = (uint8_t)((crc >> 8) & 0xFF);  // CRC High

  flushInput();
  driverTx(true);
  _s.write(req, idx);
  _s.flush();
  delayMicroseconds(200);
  driverTx(false);

  // Réponse attendue: 8 octets (echo de l’adresse, 0x10, start, count + CRC)
  uint8_t reply[8];
  if (!readExact(reply, 8, _timeout)) {
    _lastErr = TIMEOUT;
    return _lastErr;
  }
  if (reply[0] != _rxAddr) {
    _lastErr = BAD_ADDR;
    return _lastErr;
  }
  if (reply[1] != 0x10) {
    _lastErr = BAD_CMD;
    return _lastErr;
  }
  if (!readAndCheckCRC(reply, 8)) {
    _lastErr = BAD_CRC;
    return _lastErr;
  }

  _lastErr = OK;
  return _lastErr;
}


// ----------- High-level helpers -----------

bool DalyBMSModbus::readPackVoltage(float& volts) {
  uint16_t v;
  if (readRegisters(REG_V_PACK, 1, &v) != OK) return false;
  volts = (float)v * 0.1f;
  return true;
}

bool DalyBMSModbus::readPackCurrent(float& amps) {
  uint16_t raw;
  if (readRegisters(REG_I_PACK, 1, &raw) != OK) return false;
  int32_t signedRaw = (int32_t)raw - 30000;  // offset
  amps = (float)signedRaw * 0.1f;            // 0.1 A (charge négative)
  return true;
}

bool DalyBMSModbus::readSocPercent(float& soc_percent) {
  uint16_t raw;
  if (readRegisters(REG_SOC, 1, &raw) != OK) return false;
  soc_percent = (float)raw / 10.0f;  // % = raw/10
  return true;
}

bool DalyBMSModbus::readTemps(float& t_mos, float& t_ambient, float& t_heating) {
  uint16_t buf[3];
  if (readRegisters(REG_MOS_TEMP, 3, buf) != OK) return false;
  t_mos = temp_from_raw(buf[0]);
  t_ambient = temp_from_raw(buf[1]);
  t_heating = temp_from_raw(buf[2]);
  return true;
}

bool DalyBMSModbus::readCellVoltage(uint8_t cellIndex, float& volts) {
  if (cellIndex >= DALY_BMS_MAX_CELLS) return false;
  uint16_t mv;
  if (readRegisters(REG_CELL0 + cellIndex, 1, &mv) != OK) return false;
  volts = (float)mv * 0.001f;  // mV -> V
  return true;
}

bool DalyBMSModbus::readCells(uint8_t startIndex, uint8_t count, float* voltsOut) {
  if (!voltsOut || count == 0) return false;
  if ((uint16_t)startIndex + count > DALY_BMS_MAX_CELLS) return false;

  // Lecture groupée
  uint16_t regs[128];
  if (readRegisters(REG_CELL0 + startIndex, count, regs) != OK) return false;
  for (uint8_t i = 0; i < count; ++i) voltsOut[i] = (float)regs[i] * 0.001f;
  return true;
}

bool DalyBMSModbus::readCellMinMax(float& vMin, uint8_t& idxMin, float& vMax, uint8_t& idxMax) {
  uint16_t raw[4];
  if (readRegisters(REG_CELL_MAX_mV, 4, raw) != OK) return false;
  vMax = (float)raw[0] * 0.001f;
  idxMax = (uint8_t)raw[1];
  vMin = (float)raw[2] * 0.001f;
  idxMin = (uint8_t)raw[3];
  return true;
}

bool DalyBMSModbus::readAlarmRegs(uint16_t out[9]) {
  if (!out) {
    _lastErr = PARAM_ERR;
    return false;
  }
  return (readRegisters(REG_ALARM0, 9, out) == OK);
}

bool DalyBMSModbus::controlChargeMos(bool on) {
  return (writeRegister(REG_CHG_MOS_CTRL, on ? 1 : 0) == OK);
}

bool DalyBMSModbus::controlDischargeMos(bool on) {
  return (writeRegister(REG_DSG_MOS_CTRL, on ? 1 : 0) == OK);
}

bool DalyBMSModbus::ping() {
  float v;
  return readPackVoltage(v);
}

// ----------- Outils -----------

const char* DalyBMSModbus::lastErrorString() const {
  switch (_lastErr) {
    case OK: return "OK";
    case TIMEOUT: return "TIMEOUT";
    case BAD_CRC: return "BAD_CRC";
    case BAD_ADDR: return "BAD_ADDR";
    case BAD_CMD: return "BAD_CMD";
    case SHORT_FRAME: return "SHORT_FRAME";
    case PARAM_ERR: return "PARAM_ERR";
    default: return "UNKNOWN";
  }
}