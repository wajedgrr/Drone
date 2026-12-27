// Lecture du capteur de distance VL53L1X (I2C, adresse 0x29), sans bibliotheque.
// Sequence et reglages d'usine tires du pilote de STMicroelectronics
// (github.com/stm32duino/VL53L1X), sous la licence BSD suivante :
//
// COPYRIGHT(c) 2018 STMicroelectronics
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//   1. Redistributions of source code must retain the above copyright notice,
//      this list of conditions and the following disclaimer.
//   2. Redistributions in binary form must reproduce the above copyright notice,
//      this list of conditions and the following disclaimer in the documentation
//      and/or other materials provided with the distribution.
//   3. Neither the name of STMicroelectronics nor the names of its contributors
//      may be used to endorse or promote products derived from this software
//      without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>

const uint8_t TOF = 0x29;
const uint16_t TOF_PERIODE_MS = 55;  // une mesure dure 50 ms
const int TOF_ERREURS_MAX = 10;      // erreurs I2C de suite avant abandon

// Registres 0x2D a 0x87.
const uint8_t TOF_REGLAGES[] = {
  0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01,
  0x00, 0x00, 0x00, 0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20,
  0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00,
  0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00, 0x00, 0x01, 0xcc, 0x0f,
  0x01, 0xf1, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00, 0x00, 0x00,
  0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e,
  0x0e, 0x00, 0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,
};

bool tofPresent = false;
int tofErreurs = 0;

bool tofEcrire(uint16_t reg, const uint8_t *v, size_t n) {
  Wire.beginTransmission(TOF);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  for (size_t i = 0; i < n; i++) Wire.write(v[i]);
  return Wire.endTransmission() == 0;
}

bool tofEcrire8(uint16_t reg, uint8_t v) { return tofEcrire(reg, &v, 1); }

bool tofEcrire16(uint16_t reg, uint16_t v) {
  uint8_t o[2] = {(uint8_t)(v >> 8), (uint8_t)(v & 0xFF)};
  return tofEcrire(reg, o, 2);
}

bool tofLire(uint16_t reg, uint8_t *dest, size_t n) {
  Wire.beginTransmission(TOF);
  Wire.write((uint8_t)(reg >> 8));
  Wire.write((uint8_t)(reg & 0xFF));
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(TOF, n) != n) return false;
  for (size_t i = 0; i < n; i++) dest[i] = Wire.read();
  return true;
}

// Attend qu'un bit passe a 1, sans bloquer plus de "delai" ms.
bool tofAttendre(uint16_t reg, uint32_t delai) {
  uint32_t debut = millis();
  uint8_t v = 0;
  while (millis() - debut < delai) {
    if (tofLire(reg, &v, 1) && (v & 1)) return true;
    esp_task_wdt_reset();
    delay(5);
  }
  return false;
}

// Moteurs coupes : peut durer jusqu'a 1 s. Renvoie false si le capteur est absent.
bool initialiserTof() {
  tofPresent = false;
  tofErreurs = 0;
  uint8_t id[2] = {0, 0};
  if (!tofLire(0x010F, id, 2) || id[0] != 0xEA || id[1] != 0xCC) return false;
  if (!tofAttendre(0x00E5, 100)) return false;

  bool ok = tofEcrire8(0x0087, 0x00)  // arret, utile si seul l'ESP32 a redemarre
            && tofEcrire(0x002D, TOF_REGLAGES, sizeof(TOF_REGLAGES))
            && tofEcrire8(0x0087, 0x40)        // premiere mesure
            && tofAttendre(0x0031, 900)        // resultat pret
            && tofEcrire8(0x0086, 0x01) && tofEcrire8(0x0087, 0x00)
            && tofEcrire8(0x0008, 0x09) && tofEcrire8(0x000B, 0x00)
            && tofEcrire16(0x005E, 0x00AD) && tofEcrire16(0x0061, 0x00C6);  // longue portee, 50 ms
  uint8_t o[2];
  if (!ok || !tofLire(0x00DE, o, 2)) return false;
  uint32_t periode = (uint32_t)((((o[0] << 8) | o[1]) & 0x3FF) * TOF_PERIODE_MS * 1.075f);
  ok = tofEcrire16(0x006C, periode >> 16) && tofEcrire16(0x006E, periode & 0xFFFF) && tofEcrire8(0x0087, 0x40);
  tofPresent = ok;
  return ok;
}

// Renvoie 1 si une distance valide (m) vient d'arriver, -1 si la mesure est mauvaise, 0 s'il n'y a rien.
int lireTof(float *distance) {
  if (!tofPresent) return 0;
  uint8_t pret = 0, r[15];
  bool ok = tofLire(0x0031, &pret, 1);
  if (ok && !(pret & 1)) {
    tofErreurs = 0;
    return 0;
  }
  ok = ok && tofLire(0x0089, r, sizeof(r)) && tofEcrire8(0x0086, 0x01);
  if (!ok) {
    if (++tofErreurs >= TOF_ERREURS_MAX) tofPresent = false;  // ne pas ralentir le bus pour rien
    return -1;
  }
  tofErreurs = 0;
  *distance = ((r[13] << 8) | r[14]) / 1000.0f;
  return (r[0] & 0x1F) == 9 ? 1 : -1;  // 9 = mesure correcte
}
