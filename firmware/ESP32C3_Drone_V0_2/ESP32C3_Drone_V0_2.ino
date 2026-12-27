// ESP32-C3 MINI DRONE - Firmware V0.2
// Banc d'essai SANS HELICES : MPU6050, calibration, angles, armement, arret d'urgence.
// Il n'y a PAS de stabilisation : ce firmware ne peut pas faire voler le drone.
//
// Arduino IDE : carte "ESP32C3 Dev Module", option "USB CDC On Boot" = Enabled.
// Moniteur serie : 115200 bauds, fin de ligne "Nouvelle ligne". Tapez "aide".
//
// Orientation du MPU6050 : X vers l'avant, Y vers la gauche, Z vers le haut
// (meme repere que la simulation).

#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>

// ---------------------------------------------------------------- Brochage
const int PIN_MOTEUR[4] = {1, 3, 4, 7};  // avant G, avant D, arriere D, arriere G
const int PIN_SDA = 5;
const int PIN_SCL = 6;
const int PIN_BATTERIE = 0;  // pont diviseur 100k / 100k
const int PIN_LED = 8;       // active a l'etat bas sur la plupart des cartes

// ---------------------------------------------------------------- Reglages
const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 10;
const int PUISSANCE_MAX = 20;                   // % maximum en essai moteur
const uint32_t PERIODE_US = 4000;               // boucle a 250 Hz
const uint32_t DELAI_MOTEUR_MS = 2000;          // un essai moteur dure 2 s au plus
const uint32_t DELAI_DESARMEMENT_MS = 10000;    // desarmement sans commande
const uint32_t CHIEN_DE_GARDE_MS = 1000;
const float TAU_FILTRE = 0.33f;                 // s, equivalent au alpha de la simulation
const float ANGLE_MAX_ARMEMENT = 10.0f;         // deg
const float ANGLE_COUPURE = 45.0f;              // deg
const int ERREURS_IMU_MAX = 5;                  // lectures ratees de suite (20 ms)
const int LECTURES_FIGEES_MAX = 25;             // lectures identiques de suite (100 ms)
const int CALIB_MESURES = 500;                  // 2 s
const float CALIB_ECART_MAX = 3.0f;             // deg/s, max - min autorise
const float CALIB_BIAIS_MAX = 25.0f;            // deg/s

// ---------------------------------------------------------------- MPU6050
const uint8_t MPU = 0x68;
const float GYRO_LSB = 65.5f;     // +-500 deg/s
const float ACCEL_LSB = 4096.0f;  // +-8 g

enum Etat { DESARME, ARME, URGENCE };

Etat etat = DESARME;
bool pwmOk = false;
bool imuOk = false;
bool calibre = false;
bool fluxActif = false;

int puissance[4] = {0, 0, 0, 0};
float biais[3] = {0, 0, 0};
float gyro[3];   // deg/s, biais retire
float accel[3];  // g
float roulis = 0, tangage = 0, lacet = 0;

uint8_t brutPrecedent[14];
int erreursImu = 0;
int lecturesFigees = 0;

uint32_t dernierPasUs = 0;
uint32_t derniereCommandeMs = 0;
uint32_t dernierMoteurMs = 0;
uint32_t dernierAffichageMs = 0;

char ligne[32];
size_t longueur = 0;
bool ligneTropLongue = false;

// ---------------------------------------------------------------- Moteurs

void appliquerMoteurs() {
  for (int i = 0; i < 4; i++) {
    // Verrou final : aucune puissance hors de l'etat ARME.
    int p = (etat == ARME) ? constrain(puissance[i], 0, PUISSANCE_MAX) : 0;
    if (pwmOk) ledcWrite(PIN_MOTEUR[i], p * ((1 << PWM_BITS) - 1) / 100);
  }
}

void couperMoteurs() {
  for (int i = 0; i < 4; i++) puissance[i] = 0;
  appliquerMoteurs();
}

void desarmer(const char *raison) {
  bool etaitArme = (etat == ARME);
  if (etaitArme) etat = DESARME;
  couperMoteurs();
  if (etaitArme) Serial.printf("DESARME : %s\n", raison);
}

void arretUrgence(const char *raison) {
  bool nouveau = (etat != URGENCE);
  etat = URGENCE;
  couperMoteurs();
  if (nouveau) Serial.printf("*** ARRET D'URGENCE : %s *** (tapez reset)\n", raison);
}

// ---------------------------------------------------------------- MPU6050

bool ecrireReg(uint8_t reg, uint8_t valeur) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(valeur);
  return Wire.endTransmission() == 0;
}

bool lireRegs(uint8_t reg, uint8_t *dest, size_t n) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, n) != n) return false;
  for (size_t i = 0; i < n; i++) dest[i] = Wire.read();
  return true;
}

bool initialiserImu() {
  uint8_t id = 0;
  if (!lireRegs(0x75, &id, 1)) {
    Serial.println("IMU : aucune reponse a l'adresse 0x68. Verifiez SDA, SCL, 3V3, GND, AD0.");
    return false;
  }
  Serial.printf("IMU : identifiant 0x%02X%s\n", id,
                id == 0x68 ? " (MPU6050)" : " (pas un MPU6050 d'origine, mesures a verifier)");

  ecrireReg(0x6B, 0x80);  // reinitialisation
  delay(100);
  bool ok = ecrireReg(0x6B, 0x01)      // reveil, horloge du gyroscope
            && ecrireReg(0x1A, 0x03)   // filtre passe-bas ~42 Hz
            && ecrireReg(0x19, 0x03)   // 250 Hz
            && ecrireReg(0x1B, 0x08)   // +-500 deg/s
            && ecrireReg(0x1C, 0x10);  // +-8 g
  delay(50);

  // Relecture : une mauvaise echelle fausserait tous les angles.
  uint8_t g = 0, a = 0;
  ok = ok && lireRegs(0x1B, &g, 1) && lireRegs(0x1C, &a, 1);
  if (!ok || (g & 0x18) != 0x08 || (a & 0x18) != 0x10) {
    Serial.println("IMU : echec de la configuration.");
    return false;
  }
  erreursImu = 0;
  lecturesFigees = 0;
  return true;
}

// Lit une mesure. Le biais du gyroscope est retire.
bool lireImu() {
  uint8_t b[14];
  if (!lireRegs(0x3B, b, 14)) return false;

  // Un vrai capteur a toujours du bruit : des octets identiques = capteur bloque.
  if (memcmp(b, brutPrecedent, 14) == 0) lecturesFigees++;
  else lecturesFigees = 0;
  memcpy(brutPrecedent, b, 14);

  for (int i = 0; i < 3; i++) {
    accel[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / ACCEL_LSB;
    gyro[i] = (int16_t)((b[2 * i + 8] << 8) | b[2 * i + 9]) / GYRO_LSB - biais[i];
  }
  return true;
}

float normeAccel() {
  return sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
}

float roulisAccel() { return atan2f(accel[1], accel[2]) * RAD_TO_DEG; }

float tangageAccel() {
  return atan2f(-accel[0], sqrtf(accel[1] * accel[1] + accel[2] * accel[2])) * RAD_TO_DEG;
}

// Bloquant (2 s), moteurs coupes. Le drone doit etre immobile.
bool calibrer() {
  calibre = false;
  Serial.println("Calibration : ne touchez pas le drone...");
  float somme[3] = {0, 0, 0}, mini[3], maxi[3], sommeNorme = 0;
  for (int i = 0; i < 3; i++) biais[i] = 0;
  lecturesFigees = 0;

  for (int n = 0; n < CALIB_MESURES; n++) {
    esp_task_wdt_reset();
    if (!lireImu() || lecturesFigees >= LECTURES_FIGEES_MAX) {
      Serial.println("Calibration refusee : erreur de lecture du capteur.");
      imuOk = false;
      return false;
    }
    for (int i = 0; i < 3; i++) {
      somme[i] += gyro[i];
      mini[i] = n ? min(mini[i], gyro[i]) : gyro[i];
      maxi[i] = n ? max(maxi[i], gyro[i]) : gyro[i];
    }
    sommeNorme += normeAccel();
    delay(PERIODE_US / 1000);
  }

  float norme = sommeNorme / CALIB_MESURES;
  for (int i = 0; i < 3; i++) {
    if (maxi[i] - mini[i] > CALIB_ECART_MAX) {
      Serial.println("Calibration refusee : le drone a bouge. Tapez cal.");
      return false;
    }
    if (fabsf(somme[i] / CALIB_MESURES) > CALIB_BIAIS_MAX) {
      Serial.println("Calibration refusee : biais anormal du gyroscope.");
      return false;
    }
  }
  if (norme < 0.85f || norme > 1.15f) {
    Serial.printf("Calibration refusee : gravite mesuree %.2f g.\n", norme);
    return false;
  }

  for (int i = 0; i < 3; i++) biais[i] = somme[i] / CALIB_MESURES;
  roulis = roulisAccel();
  tangage = tangageAccel();
  lacet = 0;
  calibre = true;
  Serial.printf("Calibration OK. Biais (deg/s) : %.2f %.2f %.2f\n", biais[0], biais[1], biais[2]);
  return true;
}

void mettreAJourAngles(float dt) {
  roulis += gyro[0] * dt;
  tangage += gyro[1] * dt;
  lacet += gyro[2] * dt;  // derive lentement : pas de magnetometre
  float n = normeAccel();
  if (n > 0.85f && n < 1.15f) {
    float k = dt / (TAU_FILTRE + dt);
    roulis += k * (roulisAccel() - roulis);
    tangage += k * (tangageAccel() - tangage);
  }
}

// ---------------------------------------------------------------- Commandes

float tensionBatterie() { return analogReadMilliVolts(PIN_BATTERIE) * 2.0f / 1000.0f; }

const char *nomEtat() {
  return etat == ARME ? "ARME" : etat == URGENCE ? "URGENCE" : "DESARME";
}

void afficherEtat() {
  Serial.printf("Etat %s | IMU %s | calibration %s | roulis %.1f tangage %.1f lacet %.1f\n",
                nomEtat(), imuOk ? "OK" : "ERREUR", calibre ? "OK" : "NON", roulis, tangage, lacet);
  Serial.printf("Moteurs %d %d %d %d %% | batterie %.2f V (sans signification si non cablee)\n",
                puissance[0], puissance[1], puissance[2], puissance[3], tensionBatterie());
}

void afficherAide() {
  Serial.println("x          ARRET D'URGENCE immediat (sans Entree si le moniteur le permet)");
  Serial.println("arm        armer (drone a plat, calibre)");
  Serial.println("desarm     desarmer");
  Serial.printf("m1 10      moteur 1 a 10 %% pendant 2 s (m1 a m4, maximum %d %%)\n", PUISSANCE_MAX);
  Serial.println("cal        recalibrer (drone immobile)");
  Serial.println("flux       afficher ou masquer les angles en continu");
  Serial.println("etat       afficher l'etat");
  Serial.println("reset      quitter l'arret d'urgence");
}

void armer() {
  const char *refus = nullptr;
  if (etat == URGENCE) refus = "arret d'urgence actif, tapez reset";
  else if (etat == ARME) refus = "deja arme";
  else if (!pwmOk) refus = "erreur PWM";
  else if (!imuOk) refus = "IMU en erreur, tapez cal";
  else if (!calibre) refus = "non calibre, tapez cal";
  else if (fabsf(roulis) > ANGLE_MAX_ARMEMENT || fabsf(tangage) > ANGLE_MAX_ARMEMENT)
    refus = "drone incline, posez-le a plat";
  if (refus) {
    Serial.printf("Armement refuse : %s.\n", refus);
    return;
  }
  couperMoteurs();
  etat = ARME;
  Serial.println("ARME. HELICES RETIREES ? Tapez x pour tout couper.");
}

void executer(const char *c) {
  derniereCommandeMs = millis();
  int m, p;
  char reste;
  if (!strcmp(c, "aide")) afficherAide();
  else if (!strcmp(c, "etat")) afficherEtat();
  else if (!strcmp(c, "flux")) fluxActif = !fluxActif;
  else if (!strcmp(c, "arm")) armer();
  else if (!strcmp(c, "desarm")) desarmer("commande");
  else if (!strcmp(c, "stop")) arretUrgence("commande stop");
  else if (!strcmp(c, "reset")) {
    if (etat == URGENCE) {
      etat = DESARME;
      Serial.println("Arret d'urgence leve. Drone desarme.");
    }
  } else if (!strcmp(c, "cal")) {
    if (etat == ARME) {
      Serial.println("Desarmez d'abord.");
    } else {
      calibre = false;
      imuOk = initialiserImu();
      if (imuOk) calibrer();
      dernierPasUs = micros();
    }
  } else if (sscanf(c, "m%d %d%c", &m, &p, &reste) == 2 && m >= 1 && m <= 4) {
    if (etat != ARME) {
      Serial.println("Refuse : drone non arme.");
    } else if (p < 0 || p > PUISSANCE_MAX) {
      Serial.printf("Refuse : puissance de 0 a %d %%.\n", PUISSANCE_MAX);
    } else {
      for (int i = 0; i < 4; i++) puissance[i] = (i == m - 1) ? p : 0;  // un seul a la fois
      dernierMoteurMs = millis();
      appliquerMoteurs();
      Serial.printf("Moteur %d : %d %%\n", m, p);
    }
  } else Serial.println("Commande inconnue. Tapez aide.");
}

void lireSerie() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'x' || c == 'X') {  // traite des reception, sans attendre la fin de ligne
      arretUrgence("touche x");
      longueur = 0;
    } else if (c == '\n' || c == '\r') {
      ligne[longueur] = '\0';
      if (ligneTropLongue) Serial.println("Commande trop longue, ignoree.");
      else if (longueur > 0) executer(ligne);
      longueur = 0;
      ligneTropLongue = false;
    } else if (longueur < sizeof(ligne) - 1) {
      ligne[longueur++] = (char)tolower(c);
    } else {
      ligneTropLongue = true;
    }
  }
}

// ---------------------------------------------------------------- Securites

void surveiller() {
  if (etat != ARME) return;
  uint32_t t = millis();
  if (fabsf(roulis) > ANGLE_COUPURE || fabsf(tangage) > ANGLE_COUPURE) {
    arretUrgence("inclinaison excessive");
  } else if (t - derniereCommandeMs > DELAI_DESARMEMENT_MS) {
    desarmer("aucune commande depuis 10 s");
  } else if (t - dernierMoteurMs > DELAI_MOTEUR_MS) {
    for (int i = 0; i < 4; i++) puissance[i] = 0;
  }
}

void pasImu(float dt) {
  if (!imuOk) return;
  bool lu = lireImu();
  erreursImu = lu ? 0 : erreursImu + 1;
  if (erreursImu >= ERREURS_IMU_MAX || lecturesFigees >= LECTURES_FIGEES_MAX) {
    imuOk = false;
    calibre = false;
    if (etat == ARME) arretUrgence("IMU en panne");
    else Serial.println("IMU en panne. Tapez cal.");
    return;
  }
  if (lu && calibre) mettreAJourAngles(dt);
}

void mettreAJourLed() {
  bool allumee;
  if (etat == ARME) allumee = true;                                     // fixe : arme
  else if (etat == URGENCE || !imuOk || !calibre) allumee = (millis() / 100) % 2;  // rapide : defaut
  else allumee = (millis() / 1000) % 2;                                 // lent : pret
  digitalWrite(PIN_LED, allumee ? LOW : HIGH);
}

// ---------------------------------------------------------------- Programme

void setup() {
  // Avant tout le reste : moteurs a zero.
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_MOTEUR[i], OUTPUT);
    digitalWrite(PIN_MOTEUR[i], LOW);
  }
  pwmOk = true;
  for (int i = 0; i < 4; i++) {
    if (!ledcAttach(PIN_MOTEUR[i], PWM_FREQ, PWM_BITS)) pwmOk = false;
  }
  couperMoteurs();

  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(5);  // ne pas bloquer la boucle si l'USB est debranche
#endif
  delay(1500);
  Serial.println("\nESP32-C3 MINI DRONE - Firmware V0.2 - ESSAIS SANS HELICES");
  if (!pwmOk) Serial.println("ERREUR PWM : armement impossible.");

  // Si le programme se bloque, la carte redemarre et les moteurs s'arretent.
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = CHIEN_DE_GARDE_MS;
  wdt.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  if (esp_task_wdt_add(NULL) != ESP_OK) {
    pwmOk = false;
    Serial.println("ERREUR chien de garde : armement impossible.");
  }

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(5);
  imuOk = initialiserImu();
  if (imuOk) calibrer();

  afficherAide();
  derniereCommandeMs = millis();
  dernierPasUs = micros();
}

void loop() {
  esp_task_wdt_reset();
  lireSerie();

  uint32_t t = micros();
  if (t - dernierPasUs >= PERIODE_US) {
    float dt = min((t - dernierPasUs) * 1e-6f, 0.02f);
    dernierPasUs = t;
    pasImu(dt);
    surveiller();
    appliquerMoteurs();
    mettreAJourLed();
  }

  if (fluxActif && millis() - dernierAffichageMs >= 100) {
    dernierAffichageMs = millis();
    Serial.printf("roulis:%.1f tangage:%.1f lacet:%.1f\n", roulis, tangage, lacet);
  }
}
