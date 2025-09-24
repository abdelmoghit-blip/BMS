#include "NvsManager.h"
#include <Preferences.h>

namespace {
  Preferences prefs;
  bool started = false;
  const char* NS  = "gameboy";
  const char* KEY = "batt_coeff";
}

namespace NVS {

bool begin() {
  if (!started) {
    started = prefs.begin(NS, /*readOnly=*/false);
  }
  return started;
}

void end() {
  if (started) {
    prefs.end();
    started = false;
  }
}

bool saveBatteryCoeff(float coeff) {
  if (!begin()) return false;
  size_t w = prefs.putFloat(KEY, coeff); // écrit 4 octets
  end();
  return (w == sizeof(float) || w > 0);
}

float loadBatteryCoeff(float defaultCoeff) {
  if (!begin()) return defaultCoeff;
  float v = prefs.getFloat(KEY, defaultCoeff);
  end();
  return v;
}

} // namespace NVS
