#pragma once
#include <Arduino.h>

namespace NVS {
  // Ouvre l'espace NVS "gameboy" (appel interne, pas besoin d'appeler directement)
  bool begin();
  void end();

  // Sauvegarde / Chargement du coefficient batterie (V/count)
  bool  saveBatteryCoeff(float coeff);
  float loadBatteryCoeff(float defaultCoeff);
}
