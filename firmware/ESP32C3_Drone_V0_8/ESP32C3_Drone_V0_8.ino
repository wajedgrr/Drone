// ESP32-C3 MINI DRONE - Firmware V0.8
// Banc d'essai SANS HELICES : stabilisation bridee, liaison Wi-Fi avec l'application
// mobile, protection de la batterie, pilotage aux manettes (gaz brides), altitude (VL53L1X).
// La puissance est bridee : ce firmware ne peut pas faire voler le drone.
// Validez d'abord les signes des angles et l'ordre des moteurs (voir "aide").
//
// Sens de rotation attendu, vu de dessus :
//   M1 avant gauche = horaire       M2 avant droite  = antihoraire
//   M4 arriere gauche = antihoraire M3 arriere droite = horaire
//
// Arduino IDE : carte "ESP32C3 Dev Module", option "USB CDC On Boot" = Enabled.
// Moniteur serie : 115200 bauds, fin de ligne "Nouvelle ligne". Tapez "aide".
//
// Orientation du MPU6050 : X vers l'avant, Y vers la gauche, Z vers le haut
// (meme repere que la simulation).

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include <stdarg.h>
#include <esp_task_wdt.h>
#include "vl53l1x.h"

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
const int GAZ_MAX = 25;                         // % maximum de gaz en stabilisation
const float PUISSANCE_STAB_MAX = 35.0f;         // % maximum par moteur en stabilisation
const uint32_t DELAI_MOTEUR_MS = 2000;          // un essai moteur dure 2 s au plus
const uint32_t DELAI_STAB_MS = 8000;            // un essai de stabilisation dure 8 s au plus
const uint32_t DELAI_DESARMEMENT_MS = 10000;    // desarmement sans commande
const float ANGLE_PILOTE_MAX = 10.0f;           // deg, manette droite en butee
const float LACET_PILOTE_MAX = 60.0f;           // deg/s, manette gauche en butee
const float ACCEL_LACET = 120.0f;               // deg/s2, mise en rotation progressive
const float DUREE_MONTEE_GAZ = 2.0f;            // s, de 0 au maximum (la baisse est immediate)
const uint32_t DELAI_MANETTES_PLAT_MS = 250;    // manettes muettes : retour a plat
const uint32_t DELAI_MANETTES_MS = 500;         // puis desarmement
const uint32_t DELAI_LIAISON_MS = 500;          // desarmement si l'application se tait
const uint32_t PERIODE_TELEMETRIE_MS = 100;
const char *WIFI_NOM = "MiniDrone";             // mot de passe aleatoire, affiche par USB
const uint16_t PORT_UDP = 4210;
const uint32_t CHIEN_DE_GARDE_MS = 1000;
// Correction des angles par l'accelerometre. En l'air, il ne voit que la poussee, pas la gravite :
// il faut surtout croire le gyroscope, sinon le drone s'incline sans le savoir.
const float TAU_FILTRE_SOL = 0.33f;             // s, moteurs arretes
const float TAU_FILTRE_VOL = 4.0f;              // s, moteurs en marche
const float TAU_FILTRE_INCLINE = 8.0f;          // s, inclinaison demandee : l'accelerometre indiquerait "a plat"
const float ANGLE_MAX_ARMEMENT = 10.0f;         // deg
const float ANGLE_COUPURE = 45.0f;              // deg
const int ERREURS_IMU_MAX = 5;                  // lectures ratees de suite (20 ms)
const int LECTURES_FIGEES_MAX = 25;             // lectures identiques de suite (100 ms)
const int CALIB_MESURES = 500;                  // 2 s
const float CALIB_ECART_MAX = 3.0f;             // deg/s, max - min autorise
const float CALIB_BIAIS_MAX = 25.0f;            // deg/s
// Drone desarme et immobile : la derive du gyroscope est corrigee en continu.
const int DERIVE_MESURES = 250;                 // 1 s
const float DERIVE_MAX = 1.0f;                  // deg/s, au-dela c'est un mouvement
const float DERIVE_ACCEL_MAX = 0.004f;          // g, changement d'inclinaison autorise en 1 s

// ---------------------------------------------------------------- Batterie LiPo 1S
// Mettre false seulement si le pont diviseur n'est pas monte : plus aucune protection.
const bool BATTERIE_CABLEE = true;
const float RAPPORT_PONT = 2.0f;        // a ajuster avec un multimetre
const float TENSION_ABSENTE = 2.5f;     // V, en dessous : pas de batterie (USB seul)
const float TENSION_ARMEMENT = 3.6f;    // V, armement refuse en dessous
const float TENSION_FAIBLE = 3.5f;      // V, alerte
const float TENSION_VIDE = 3.2f;        // V, moteurs coupes apres DELAI_VIDE_MS
const float TENSION_RECHARGEE = 3.7f;   // V, leve l'etat "vide"
const uint32_t DELAI_VIDE_MS = 1000;    // ignore les creux dus aux moteurs
const uint32_t PERIODE_BATTERIE_MS = 50;
const float LISSAGE_BATTERIE = 0.1f;    // environ 0,5 s

// ---------------------------------------------------------------- Altitude (VL53L1X, facultatif)
const uint32_t PERIODE_TOF_MS = 10;          // interrogation ; une mesure arrive toutes les 55 ms
const float PORTEE_TOF = 3.5f;               // m
const float ECART_TOF_MAX = 0.12f;           // m, au-dela la mesure est douteuse
const int TOF_CONFIRMATIONS = 4;             // mesures douteuses mais d'accord entre elles : on les croit
const int TOF_FIGEES_MAX = 10;               // mesures identiques au millimetre pres : capteur bloque
const uint32_t DELAI_TOF_MS = 400;           // sans mesure valable : altitude perdue
const float HAUTEUR_CAPTEUR_MAX = 0.15f;     // m, entre le capteur et le sol, drone pose
const float ALTITUDE_MIN = 0.3f, ALTITUDE_MAX = 2.5f;  // m, altitudes tenues
const float MONTEE_PILOTE_MAX = 0.5f;        // m/s, manette gauche en butee

// ---------------------------------------------------------------- Atterrissage automatique
// false : au banc, SANS HELICES. Batterie vide ou liaison perdue = arret immediat des moteurs.
// true  : en vol. Les memes defauts declenchent une descente. A n'activer qu'apres les essais au banc.
const bool MODE_VOL = false;
const float DESCENTE = 0.5f;                 // m/s
const float DESCENTE_MAX = 1.0f;             // m/s, si le sol tarde
const uint32_t DELAI_DESCENTE_MS = 6000;     // ensuite, la descente accelere peu a peu
const uint32_t DELAI_INSISTER_MS = 12000;    // toujours en l'air : l'estimation est fausse, on force la descente
const uint32_t DUREE_ATTERRISSAGE_MS = 60000;  // coupure de secours
const float SEUIL_SOL = 0.20f;               // g portes par autre chose que les helices = le sol
const uint32_t DELAI_SOL_MS = 400;

// ---------------------------------------------------------------- Stabilisation
// Gains et modele de la simulation V2.17. Valeurs supposees, pas mesurees.
const float KP_ATT = 100.0f, KD_ATT = 18.0f;
const float KP_LACET = 8.0f, KD_LACET = 5.0f;
// Integrale coupee au banc : drone tenu a la main, elle s'emballerait.
// Valeurs de la simulation : 150 et 4.
const float KI_ATT = 0.0f, KI_LACET = 0.0f;
const float I_MAX_ATT = 20.0f, I_MAX_LACET = 5.0f;  // rad/s^2
const float INERTIE[3] = {0.00012f, 0.00012f, 0.00020f};  // kg.m^2
const float POUSSEE_MAX = 0.35f;                    // N par moteur a 100 %
// Poussee = (puissance / 100) ^ EXPOSANT_POUSSEE. A mesurer sur les vrais moteurs :
// 1 = proportionnelle, 2 = carre. Trop grand, il ferait croire au sol pendant la descente ;
// 1 reste sur dans les tests avec des moteurs de 0,85 a 2.
const float EXPOSANT_POUSSEE = 1.0f;
const float DEMI_ECART = 0.0389f;                   // m, bras de 55 mm / racine(2)
const float RATIO_LACET = 0.012f;                   // m, couple / poussee
const float COTE_X[4] = {1, 1, -1, -1};             // +1 = avant
const float COTE_Y[4] = {1, -1, -1, 1};             // +1 = gauche
const float SENS[4] = {1, -1, 1, -1};               // signe du couple de lacet

// ---------------------------------------------------------------- MPU6050
const uint8_t MPU = 0x68;
// Vers ou pointe la fleche X de la carte, vue de dessus, puce vers le haut :
// 0 = avant, 90 = gauche, 180 = arriere, 270 = droite.
const int ROTATION_IMU = 0;
static_assert(ROTATION_IMU == 0 || ROTATION_IMU == 90 || ROTATION_IMU == 180 || ROTATION_IMU == 270,
              "ROTATION_IMU : 0, 90, 180 ou 270");
const float GYRO_LSB = 65.5f;     // +-500 deg/s
const float ACCEL_LSB = 4096.0f;  // +-8 g

enum Etat { DESARME, ARME, URGENCE };
enum Batterie { BATT_ABSENTE, BATT_OK, BATT_FAIBLE, BATT_VIDE };

Etat etat = DESARME;
bool pwmOk = false;
bool imuOk = false;
bool calibre = false;
bool fluxActif = false;

float puissance[4] = {0, 0, 0, 0};  // %
bool modeStab = false;
float gaz = 0;           // %
float cibleRoulis = 0, cibleTangage = 0;  // deg
float lacetVoulu = 0;    // deg
float vitesseLacet = 0;  // deg/s
float accelLacet = 0;    // deg/s2

bool modePilote = false;          // stabilisation dont les cibles viennent des manettes
bool gazDebloques = false;        // il faut d'abord avoir vu les gaz a zero
float gazDemande = 0;             // %
float roulisDemande = 0, tangageDemande = 0, lacetDemande = 0;
uint32_t dernieresManettesMs = 0;
long dernierNumeroManettes = -1;
float integrale[3] = {0, 0, 0};  // rad/s^2

bool atterrissage = false;
uint32_t debutAtterrissageMs = 0;
uint32_t dernierEnAirMs = 0;
uint32_t dernierLoinMs = 0;  // dernier instant ou le capteur voyait le drone au-dessus du sol
float graviteCalib = 1.0f;  // norme mesuree a la calibration
float rapportPoussee = 0;   // g a 100 % de gaz, appris en vol
float vitesseVerticale = 0; // m/s, estimee par l'accelerometre seul
float poidsMesure = 1.0f;   // g, moyenne en vol : corrige la derive de l'accelerometre
float integraleVerticale = 0;

bool altitudeOk = false;        // le capteur donne une mesure recente et coherente
float altitude = 0;             // m, 0 = pose au sol
float hauteurCapteur = 0;       // m, lue drone pose, a l'armement
float derniereDistance = -1;    // m
int tofDouteuses = 0;
float altitudeDouteuse = 0;
int tofFigees = 0;
uint32_t dernierTofMs = 0;      // interrogation
uint32_t derniereAltitudeMs = 0;  // mesure acceptee
bool tenueAltitude = false;     // les gaz sont regles par le drone
float altitudeVoulue = 0;       // m
float monteeDemandee = 0;       // m/s
float porteeSol = 0;        // g, ecart lisse entre la mesure et la poussee attendue
float biais[3] = {0, 0, 0};
float gyro[3];   // deg/s, biais retire
float accel[3];  // g
float roulis = 0, tangage = 0, lacet = 0;

Batterie batterie = BATT_ABSENTE;
float tension = 0;               // V, lissee
uint32_t derniereMesureBattMs = 0;
uint32_t tensionCorrecteMs = 0;  // dernier instant au-dessus de TENSION_VIDE

uint8_t brutPrecedent[14];
int erreursImu = 0;
int lecturesFigees = 0;

uint32_t dernierPasUs = 0;
uint32_t derniereCommandeMs = 0;
uint32_t dernierMoteurMs = 0;
uint32_t dernierAffichageMs = 0;

WiFiUDP udp;
bool wifiOk = false;
char motDePasse[11] = "";
bool clientConnu = false;       // une application a parle au drone
IPAddress clientIp;
uint16_t clientPort = 0;
uint32_t dernierPaquetMs = 0;
uint32_t derniereTelemetrieMs = 0;
long derniereSequence = -1;
bool armeParRadio = false;      // la perte du Wi-Fi doit alors couper les moteurs

char ligne[32];
size_t longueur = 0;
bool ligneTropLongue = false;

// ---------------------------------------------------------------- Messages

void envoyerRadio(const char *texte) {
  if (!wifiOk || !clientConnu) return;
  udp.beginPacket(clientIp, clientPort);
  udp.write((const uint8_t *)texte, strlen(texte));
  udp.endPacket();
}

// Affiche un message par USB et dans l'application.
void dire(const char *format, ...) {
  char texte[162] = "L ";
  va_list args;
  va_start(args, format);
  vsnprintf(texte + 2, sizeof(texte) - 2, format, args);
  va_end(args);
  Serial.println(texte + 2);
  envoyerRadio(texte);
}

const char *nomEtat() {
  return etat == ARME ? (atterrissage ? "ATTERRIT" : "ARME") : etat == URGENCE ? "URGENCE" : "DESARME";
}

const char *nomBatterie() {
  return batterie == BATT_OK ? "OK" : batterie == BATT_FAIBLE ? "FAIBLE" : batterie == BATT_VIDE ? "VIDE" : "non mesuree";
}

void envoyerTelemetrie() {
  if (millis() - derniereTelemetrieMs < PERIODE_TELEMETRIE_MS) return;
  derniereTelemetrieMs = millis();
  char t[128];
  snprintf(t, sizeof(t), "T %s %d %d %.1f %.1f %.1f %.0f %.0f %.0f %.0f %.2f %d %d %d", nomEtat(), imuOk, calibre,
           roulis, tangage, lacet, puissance[0], puissance[1], puissance[2], puissance[3], tension, (int)batterie,
           altitudeOk ? (int)lroundf(altitude * 100) : -1, tenueAltitude);
  envoyerRadio(t);
}

// ---------------------------------------------------------------- Moteurs

void appliquerMoteurs() {
  for (int i = 0; i < 4; i++) {
    // Verrou final : aucune puissance hors de l'etat ARME.
    float limite = modeStab ? PUISSANCE_STAB_MAX : (float)PUISSANCE_MAX;
    float p = (etat == ARME) ? constrain(puissance[i], 0.0f, limite) : 0.0f;
    if (pwmOk) ledcWrite(PIN_MOTEUR[i], (uint32_t)(p * ((1 << PWM_BITS) - 1) / 100.0f));
  }
}

void couperMoteurs() {
  modeStab = modePilote = gazDebloques = atterrissage = tenueAltitude = false;
  monteeDemandee = 0;
  rapportPoussee = vitesseVerticale = porteeSol = integraleVerticale = 0;
  poidsMesure = 1.0f;
  gaz = gazDemande = 0;
  cibleRoulis = cibleTangage = vitesseLacet = accelLacet = 0;
  roulisDemande = tangageDemande = lacetDemande = 0;
  for (int i = 0; i < 4; i++) puissance[i] = 0;
  appliquerMoteurs();
}

void desarmer(const char *raison) {
  bool etaitArme = (etat == ARME);
  if (etaitArme) etat = DESARME;
  couperMoteurs();
  if (etaitArme) dire("DESARME : %s", raison);
}

void arretUrgence(const char *raison) {
  bool nouveau = (etat != URGENCE);
  etat = URGENCE;
  couperMoteurs();
  if (nouveau) dire("*** ARRET D'URGENCE : %s *** (tapez reset)", raison);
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
    dire("IMU : aucune reponse a l'adresse 0x68. Verifiez SDA, SCL, 3V3, GND, AD0.");
    return false;
  }
  dire("IMU : identifiant 0x%02X%s", id,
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
    dire("IMU : echec de la configuration.");
    return false;
  }
  erreursImu = 0;
  lecturesFigees = 0;
  return true;
}

// Passe des axes de la carte MPU6050 a ceux du drone.
void tournerImu(float v[3]) {
  const float x = v[0], y = v[1];
  if (ROTATION_IMU == 90) {
    v[0] = -y;
    v[1] = x;
  } else if (ROTATION_IMU == 180) {
    v[0] = -x;
    v[1] = -y;
  } else if (ROTATION_IMU == 270) {
    v[0] = y;
    v[1] = -x;
  }
}

// Lit une mesure, dans les axes du drone. Le biais du gyroscope est retire.
bool lireImu() {
  uint8_t b[14];
  if (!lireRegs(0x3B, b, 14)) return false;

  // Un vrai capteur a toujours du bruit : des octets identiques = capteur bloque.
  if (memcmp(b, brutPrecedent, 14) == 0) lecturesFigees++;
  else lecturesFigees = 0;
  memcpy(brutPrecedent, b, 14);

  for (int i = 0; i < 3; i++) {
    accel[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / ACCEL_LSB;
    gyro[i] = (int16_t)((b[2 * i + 8] << 8) | b[2 * i + 9]) / GYRO_LSB;
  }
  tournerImu(accel);
  tournerImu(gyro);
  for (int i = 0; i < 3; i++) gyro[i] -= biais[i];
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
  dire("Calibration : ne touchez pas le drone...");
  float somme[3] = {0, 0, 0}, mini[3], maxi[3], sommeNorme = 0;
  for (int i = 0; i < 3; i++) biais[i] = 0;
  lecturesFigees = 0;

  for (int n = 0; n < CALIB_MESURES; n++) {
    esp_task_wdt_reset();
    envoyerTelemetrie();  // l'application voit que le drone est toujours la
    if (!lireImu() || lecturesFigees >= LECTURES_FIGEES_MAX) {
      dire("Calibration refusee : erreur de lecture du capteur.");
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
      dire("Calibration refusee : le drone a bouge. Tapez cal.");
      return false;
    }
    if (fabsf(somme[i] / CALIB_MESURES) > CALIB_BIAIS_MAX) {
      dire("Calibration refusee : biais anormal du gyroscope.");
      return false;
    }
  }
  if (norme < 0.85f || norme > 1.15f) {
    dire("Calibration refusee : gravite mesuree %.2f g.", norme);
    return false;
  }

  for (int i = 0; i < 3; i++) biais[i] = somme[i] / CALIB_MESURES;
  graviteCalib = norme;
  roulis = roulisAccel();
  tangage = tangageAccel();
  lacet = 0;
  calibre = true;
  dire("Calibration OK. Biais (deg/s) : %.2f %.2f %.2f", biais[0], biais[1], biais[2]);
  return true;
}

// Au sol, moteurs arretes, un gyroscope immobile doit indiquer zero : le reste est de la derive.
// L'accelerometre verifie que le drone n'est pas incline lentement a la main.
void suivreDerive() {
  static int n = 0;
  static bool reference = false, enAttente = false;
  static float derive[3];  // mesuree pendant la seconde precedente
  static float somme[3], mini[3], maxi[3], sommeAccel[3], accelAvant[3];
  if (etat != DESARME) {
    n = 0;
    reference = enAttente = false;
    return;
  }
  for (int i = 0; i < 3; i++) {
    somme[i] = n ? somme[i] + gyro[i] : gyro[i];
    mini[i] = n ? min(mini[i], gyro[i]) : gyro[i];
    maxi[i] = n ? max(maxi[i], gyro[i]) : gyro[i];
    sommeAccel[i] = n ? sommeAccel[i] + accel[i] : accel[i];
  }
  if (++n < DERIVE_MESURES) return;
  n = 0;

  bool immobile = reference;
  for (int i = 0; i < 3; i++) {
    const float a = sommeAccel[i] / DERIVE_MESURES;
    if (fabsf(a - accelAvant[i]) > DERIVE_ACCEL_MAX) immobile = false;
    if (maxi[i] - mini[i] > CALIB_ECART_MAX || fabsf(somme[i] / DERIVE_MESURES) > DERIVE_MAX) immobile = false;
    accelAvant[i] = a;
  }
  reference = true;
  // Corrige seulement si la seconde suivante est immobile aussi : sinon c'etait un debut de mouvement.
  for (int i = 0; i < 3; i++) {
    const float correction = immobile && enAttente ? 0.8f * derive[i] : 0;
    biais[i] = constrain(biais[i] + correction, -CALIB_BIAIS_MAX, CALIB_BIAIS_MAX);
    derive[i] = somme[i] / DERIVE_MESURES - correction;
  }
  enAttente = immobile;
}

void mettreAJourAngles(float dt) {
  roulis += gyro[0] * dt;
  tangage += gyro[1] * dt;
  lacet += gyro[2] * dt;  // derive lentement : pas de magnetometre
  float n = normeAccel();
  if (n > 0.85f && n < 1.15f) {
    bool incline = fabsf(cibleRoulis) > 2.0f || fabsf(cibleTangage) > 2.0f;
    float tau = !modeStab || gaz <= 0 ? TAU_FILTRE_SOL : incline ? TAU_FILTRE_INCLINE : TAU_FILTRE_VOL;
    float k = dt / (tau + dt);
    roulis += k * (roulisAccel() - roulis);
    tangage += k * (tangageAccel() - tangage);
  }
}

// ---------------------------------------------------------------- Stabilisation

// Transforme les manettes en cibles progressives pour la stabilisation.
void suivreManettes(float dt) {
  if (etat != ARME || !modePilote) return;
  if (!atterrissage && !tenueAltitude) gaz = min(gazDemande, gaz + GAZ_MAX / DUREE_MONTEE_GAZ * dt);
  float k = dt / (0.1f + dt);
  cibleRoulis += k * (roulisDemande - cibleRoulis);
  cibleTangage += k * (tangageDemande - cibleTangage);
  accelLacet = constrain((lacetDemande - vitesseLacet) / 0.05f, -ACCEL_LACET, ACCEL_LACET);
  vitesseLacet += accelLacet * dt;
  // Le cap voulu ne s'eloigne pas du cap reel, sinon le drone tournerait d'un coup ensuite.
  lacetVoulu = gaz > 0 ? constrain(lacetVoulu + vitesseLacet * dt, lacet - 15.0f, lacet + 15.0f) : lacet;
}

// ---------------------------------------------------------------- Atterrissage

// Part de la poussee maximale (0 a 1) pour une puissance en %, et l'inverse.
float pousseeRelative(float p) {
  return powf(max(0.0f, p) / 100.0f, EXPOSANT_POUSSEE);
}

float puissancePour(float part) {
  return 100.0f * powf(max(0.0f, part), 1.0f / EXPOSANT_POUSSEE);
}

// Regle les gaz pour atteindre une vitesse verticale (m/s).
void reglerPoussee(float vitesse, float gain, float mini, float inclinaison, float dt) {
  float ecart = vitesse - vitesseVerticale;
  integraleVerticale = constrain(integraleVerticale + 0.1f * ecart * dt, -0.3f, 0.3f);
  float pousseeVoulue = poidsMesure * constrain(1.0f + gain * ecart + integraleVerticale, mini, 1.25f);  // en poids du drone
  gaz = min((float)GAZ_MAX, puissancePour(pousseeVoulue / (inclinaison * rapportPoussee)));
}

void tenirAltitude(float inclinaison, float dt) {
  // La consigne ne s'eloigne pas du drone, sinon il la rattraperait d'un coup.
  altitudeVoulue = constrain(altitudeVoulue + monteeDemandee * dt, altitude - 0.4f, altitude + 0.4f);
  altitudeVoulue = constrain(altitudeVoulue, ALTITUDE_MIN, ALTITUDE_MAX);
  bool enButee = (monteeDemandee > 0 && altitudeVoulue >= ALTITUDE_MAX) || (monteeDemandee < 0 && altitudeVoulue <= ALTITUDE_MIN);
  reglerPoussee(constrain((enButee ? 0 : monteeDemandee) + 1.2f * (altitudeVoulue - altitude), -0.6f, 0.6f), 0.25f, 0.65f, inclinaison, dt);
}

void finirVol(const char *raison);

// Lit le capteur et corrige l'altitude, la vitesse et le poids estimes.
void suivreAltitude() {
  uint32_t t = millis();
  if (t - dernierTofMs < PERIODE_TOF_MS) return;
  dernierTofMs = t;
  float d = 0;
  int lu = lireTof(&d);
  if (lu == 1) {
    tofFigees = d == derniereDistance ? tofFigees + 1 : 0;
    derniereDistance = d;
  }
  // En mouvement, deux mesures identiques au millimetre pres trahissent deja un capteur bloque.
  bool figee = tofFigees >= (fabsf(vitesseVerticale) > 0.2f ? 1 : TOF_FIGEES_MAX);
  if (lu == 1 && d < PORTEE_TOF && !figee) {
    const float RADIAN = (float)DEG_TO_RAD;
    float z = d * cosf(roulis * RADIAN) * cosf(tangage * RADIAN) - hauteurCapteur;
    bool enVol = etat == ARME && modePilote && gaz >= 10.0f;
    bool accepte = altitudeOk && fabsf(z - altitude) < ECART_TOF_MAX;
    if (accepte && enVol) {
      // Observateur : l'accelerometre predit, le capteur corrige.
      float e = z - altitude;
      altitude += 0.40f * e;
      vitesseVerticale += 1.0f * e;
      poidsMesure = constrain(poidsMesure - 0.08f * e, 0.90f, 1.10f);
    } else if (!accepte && tofFigees < 3) {
      // Objet sous le drone, ou premiere mesure : il en faut plusieurs d'accord.
      tofDouteuses = fabsf(z - altitudeDouteuse) < 0.15f ? tofDouteuses + 1 : 1;
      altitudeDouteuse = z;
      if (tofDouteuses >= TOF_CONFIRMATIONS) {
        altitudeVoulue += z - altitude;  // le sol a change de hauteur, pas le drone
        altitude = z;
        accepte = true;
      }
    } else if (accepte) {
      altitude = z;
    }
    if (accepte) {
      altitudeOk = true;
      tofDouteuses = 0;
      derniereAltitudeMs = t;
    }
  }
  if (altitudeOk && t - derniereAltitudeMs > DELAI_TOF_MS) {
    altitudeOk = false;
    dire("Altitude perdue.");
    if (tenueAltitude) finirVol("altitude perdue");
  }
}

// Sans capteur d'altitude, l'accelerometre donne deux choses utiles : la force des helices
// (donc les gaz qui compensent le poids, meme si la batterie faiblit) et la variation de vitesse.
void suivreVerticale(float dt) {
  if (etat != ARME || !modePilote || gaz < 10.0f) {
    if (!atterrissage) rapportPoussee = vitesseVerticale = 0;
    if (!atterrissage) poidsMesure = 1.0f;
    return;
  }
  const float RADIAN = (float)DEG_TO_RAD;
  const float inclinaison = cosf(roulis * RADIAN) * cosf(tangage * RADIAN);
  const float g = accel[2] / graviteCalib;
  const float part = pousseeRelative(gaz);
  vitesseVerticale += (g * inclinaison - poidsMesure) * 9.81f * dt;
  altitude += vitesseVerticale * dt;

  if (!atterrissage) {
    // Altitude bornee = acceleration moyenne nulle : la moyenne est le poids vu par le capteur.
    // Inutile avec le capteur d'altitude, qui corrige directement la vitesse et le poids.
    if (!altitudeOk) {
      poidsMesure = constrain(poidsMesure + dt / 15.0f * (g * inclinaison - poidsMesure), 0.95f, 1.05f);
      // Une erreur de vitesse s'oublie en 3 s ; pendant la descente, il ne faut plus rien oublier.
      vitesseVerticale -= vitesseVerticale * dt / 3.0f;
    }
    rapportPoussee = rapportPoussee > 0 ? rapportPoussee + dt / (tenueAltitude ? 5.0f : 0.5f) * (g / part - rapportPoussee) : g / part;
    if (tenueAltitude) tenirAltitude(inclinaison, dt);
    return;
  }

  uint32_t duree = millis() - debutAtterrissageMs;
  porteeSol += dt / 0.1f * (g - rapportPoussee * part - porteeSol);
  if (porteeSol < SEUIL_SOL) dernierEnAirMs = millis();
  // Le capteur voit le sol loin : il faut une preuve plus longue pour couper.
  if (millis() - dernierEnAirMs > (altitudeOk && altitude > 0.25f ? 4 * DELAI_SOL_MS : DELAI_SOL_MS)) {
    desarmer("atterri");
    return;
  }
  if (duree > DUREE_ATTERRISSAGE_MS) {
    desarmer("fin du delai d'atterrissage");
    return;
  }
  if (altitudeOk) {
    // Descente mesuree, de plus en plus lente pres du sol.
    float vers = -constrain(0.8f * altitude, 0.2f, DESCENTE);
    if (altitude > 0.05f || fabsf(vitesseVerticale) > 0.15f) dernierLoinMs = millis();
    if (millis() - dernierLoinMs > DELAI_SOL_MS) {
      desarmer("atterri");
      return;
    }
    reglerPoussee(vers, 0.25f, 0.65f, inclinaison, dt);
    return;
  }
  dernierLoinMs = millis();
  float cible = -DESCENTE;
  if (duree > DELAI_DESCENTE_MS) cible = max(-DESCENTE_MAX, cible - 0.15f * (duree - DELAI_DESCENTE_MS) / 1000.0f);
  if (duree > DELAI_INSISTER_MS) cible -= 0.2f * (duree - DELAI_INSISTER_MS) / 1000.0f;
  // Au sol la vitesse reste nulle : l'integrale baisse alors les gaz jusqu'a la detection.
  reglerPoussee(cible, 0.15f, 0.65f, inclinaison, dt);
}

// Defaut ou depart du pilote : descente en vol, arret immediat au banc ou moteurs arretes.
void finirVol(const char *raison) {
  if (!MODE_VOL || etat != ARME || !modePilote || rapportPoussee <= 0) {
    desarmer(raison);
    return;
  }
  if (atterrissage) return;
  atterrissage = true;
  debutAtterrissageMs = dernierEnAirMs = millis();
  dernierLoinMs = millis();
  tenueAltitude = false;
  porteeSol = 0;
  roulisDemande = tangageDemande = lacetDemande = 0;
  dire("ATTERRISSAGE AUTOMATIQUE : %s", raison);
}

// Calcule la puissance des moteurs pour amener le drone aux angles voulus (a plat par defaut).
void stabiliser(float dt) {
  if (etat != ARME || !modeStab) return;
  const float RADIAN = (float)DEG_TO_RAD;
  const float e[3] = {(cibleRoulis - roulis) * RADIAN, (cibleTangage - tangage) * RADIAN, (lacetVoulu - lacet) * RADIAN};
  const float vitesse[3] = {0, 0, vitesseLacet};
  const float acceleration[3] = {0, 0, accelLacet * RADIAN};  // anticipation : evite de depasser le cap
  const float kp[3] = {KP_ATT, KP_ATT, KP_LACET};
  const float kd[3] = {KD_ATT, KD_ATT, KD_LACET};
  const float ki[3] = {KI_ATT, KI_ATT, KI_LACET};
  const float iMax[3] = {I_MAX_ATT, I_MAX_ATT, I_MAX_LACET};

  float couple[3];
  for (int i = 0; i < 3; i++) {
    couple[i] = INERTIE[i] * (acceleration[i] + kp[i] * e[i] + kd[i] * (vitesse[i] - gyro[i]) * RADIAN + integrale[i]);
  }

  // Poussee commune et correction de chaque moteur, en newtons.
  const float base = POUSSEE_MAX * pousseeRelative(gaz);
  const float haut = POUSSEE_MAX * pousseeRelative(PUISSANCE_STAB_MAX);
  float corr[4], echelle = 1.0f;
  for (int m = 0; m < 4; m++) {
    corr[m] = couple[0] * COTE_Y[m] / (4 * DEMI_ECART) - couple[1] * COTE_X[m] / (4 * DEMI_ECART)
              + couple[2] * SENS[m] / (4 * RATIO_LACET);
    // Reduit toutes les corrections ensemble pour rester entre 0 et la limite.
    if (base + corr[m] > haut) echelle = min(echelle, (haut - base) / corr[m]);
    if (base + corr[m] < 0) echelle = min(echelle, base / -corr[m]);
  }
  for (int m = 0; m < 4; m++) {
    puissance[m] = puissancePour((base + echelle * corr[m]) / POUSSEE_MAX);
  }

  // Pas d'integration quand les moteurs saturent.
  if (gaz > 0 && echelle >= 1.0f) {
    for (int i = 0; i < 3; i++) {
      integrale[i] = constrain(integrale[i] + ki[i] * e[i] * dt, -iMax[i], iMax[i]);
    }
  }
}

// ---------------------------------------------------------------- Commandes

void demarrerAltitude() {
  altitudeOk = false;
  dire(initialiserTof() ? "Capteur d'altitude : VL53L1X" : "Capteur d'altitude : absent");
}

void afficherEtat() {
  dire("Etat %s | IMU %s | calibration %s | roulis %.1f tangage %.1f lacet %.1f",
                nomEtat(), imuOk ? "OK" : "ERREUR", calibre ? "OK" : "NON", roulis, tangage, lacet);
  dire("Moteurs %.0f %.0f %.0f %.0f %% | batterie %.2f V (%s)",
                puissance[0], puissance[1], puissance[2], puissance[3], tension, nomBatterie());
  dire("Biais du gyroscope %.2f %.2f %.2f deg/s", biais[0], biais[1], biais[2]);
  if (altitudeOk) dire("Altitude %.2f m", altitude);
  else dire("Altitude inconnue (%s)", tofPresent ? "aucune mesure valable" : "capteur absent");
}

void afficherAide() {
  Serial.println("x          ARRET D'URGENCE immediat (sans Entree si le moniteur le permet)");
  Serial.println("arm        armer (drone a plat, calibre)");
  Serial.println("desarm     desarmer (coupe les moteurs)");
  Serial.println("atterrir   se poser puis desarmer (au banc : desarmer)");
  Serial.printf("m1 10      moteur 1 a 10 %% pendant 2 s (m1 a m4, maximum %d %%)\n", PUISSANCE_MAX);
  Serial.printf("stab 15    stabilisation a 15 %% de gaz pendant 8 s (maximum %d %%)\n", GAZ_MAX);
  Serial.println("cal        recalibrer (drone immobile)");
  Serial.println("flux       afficher ou masquer les angles en continu");
  Serial.println("etat       afficher l'etat");
  Serial.println("wifi       afficher le nom et le mot de passe du reseau");
  Serial.println("reset      quitter l'arret d'urgence");
}

// USB seulement : le mot de passe ne part jamais par radio.
void afficherWifi() {
  if (wifiOk) Serial.printf("Wi-Fi : reseau %s, mot de passe %s\n", WIFI_NOM, motDePasse);
  else Serial.println("Wi-Fi indisponible.");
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
  else if (batterie == BATT_VIDE) refus = "batterie vide, rechargez-la";
  else if (batterie != BATT_ABSENTE && tension < TENSION_ARMEMENT) refus = "batterie trop faible, rechargez-la";
  if (refus) {
    dire("Armement refuse : %s.", refus);
    return;
  }
  couperMoteurs();
  armeParRadio = false;
  // Drone pose : ce que voit le capteur est sa hauteur au-dessus du sol.
  hauteurCapteur = tofPresent && derniereDistance > 0 && derniereDistance < HAUTEUR_CAPTEUR_MAX ? derniereDistance : 0;
  altitudeOk = false;
  tofDouteuses = 0;
  etat = ARME;
  if (batterie == BATT_ABSENTE) dire("Attention : batterie non mesuree, aucune protection.");
  dire("ARME. HELICES RETIREES ? Tapez x pour tout couper.");
}

void executer(const char *c) {
  derniereCommandeMs = millis();
  int m, p;
  char reste;
  if (atterrissage && strcmp(c, "desarm") && strcmp(c, "stop") && strcmp(c, "etat") && strcmp(c, "atterrir")) {
    dire("Refuse : atterrissage en cours.");
    return;
  }
  if (!strcmp(c, "aide")) afficherAide();
  else if (!strcmp(c, "etat")) afficherEtat();
  else if (!strcmp(c, "wifi")) afficherWifi();
  else if (!strcmp(c, "flux")) fluxActif = !fluxActif;
  else if (!strcmp(c, "arm")) armer();
  else if (!strcmp(c, "desarm")) desarmer("commande");
  else if (!strcmp(c, "atterrir")) finirVol("commande");
  else if (!strcmp(c, "stop")) arretUrgence("commande stop");
  else if (!strcmp(c, "reset")) {
    if (etat == URGENCE) {
      etat = DESARME;
      dire("Arret d'urgence leve. Drone desarme.");
    }
  } else if (!strcmp(c, "cal")) {
    if (etat == ARME) {
      dire("Desarmez d'abord.");
    } else {
      calibre = false;
      imuOk = initialiserImu();
      if (imuOk) calibrer();
      demarrerAltitude();
      dernierPasUs = micros();
    }
  } else if (!strcmp(c, "pilote")) {
    if (etat != ARME) {
      dire("Refuse : drone non arme.");
    } else {
      couperMoteurs();
      for (int i = 0; i < 3; i++) integrale[i] = 0;
      lacetVoulu = lacet;
      dernierNumeroManettes = -1;
      dernieresManettesMs = millis();
      modeStab = modePilote = true;
      dire("Pilotage : gaz brides a %d %%", GAZ_MAX);
    }
  } else if (!strcmp(c, "tenir")) {
    if (etat != ARME || !modePilote || rapportPoussee <= 0) dire("Refuse : drone pas en vol.");
    else if (!altitudeOk) dire("Refuse : altitude inconnue.");
    else if (altitude < 0.2f || altitude > ALTITUDE_MAX) dire("Refuse : altitude de 0,2 a %.1f m.", ALTITUDE_MAX);
    else if (!tenueAltitude) {
      tenueAltitude = true;
      altitudeVoulue = altitude;
      monteeDemandee = integraleVerticale = 0;
      dire("Altitude tenue : %.2f m", altitude);
    }
  } else if (sscanf(c, "stab %d%c", &p, &reste) == 1) {
    if (etat != ARME) {
      dire("Refuse : drone non arme.");
    } else if (p < 0 || p > GAZ_MAX) {
      dire("Refuse : gaz de 0 a %d %%.", GAZ_MAX);
    } else {
      couperMoteurs();
      for (int i = 0; i < 3; i++) integrale[i] = 0;
      lacetVoulu = lacet;
      gaz = p;
      modeStab = (p > 0);
      dernierMoteurMs = millis();
      dire("Stabilisation : %d %% de gaz", p);
    }
  } else if (sscanf(c, "m%d %d%c", &m, &p, &reste) == 2 && m >= 1 && m <= 4) {
    if (etat != ARME) {
      dire("Refuse : drone non arme.");
    } else if (p < 0 || p > PUISSANCE_MAX) {
      dire("Refuse : puissance de 0 a %d %%.", PUISSANCE_MAX);
    } else {
      couperMoteurs();  // quitte aussi la stabilisation
      for (int i = 0; i < 4; i++) puissance[i] = (i == m - 1) ? p : 0;  // un seul a la fois
      dernierMoteurMs = millis();
      appliquerMoteurs();
      dire("Moteur %d : %d %%", m, p);
    }
  } else dire("Commande inconnue. Tapez aide.");
}

void lireSerie() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'x' || c == 'X') {  // traite des reception, sans attendre la fin de ligne
      arretUrgence("touche x");
      longueur = 0;
    } else if (c == '\n' || c == '\r') {
      ligne[longueur] = '\0';
      if (ligneTropLongue) dire("Commande trop longue, ignoree.");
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

// ---------------------------------------------------------------- Wi-Fi
//
// Application -> drone :  "H"                presence, toutes les 100 ms
//                         "X"                arret d'urgence
//                         "P <numero> <gaz> <roulis> <tangage> <lacet>"  manettes, toutes les 50 ms
//                              gaz 0 a 100, le reste -100 a 100 ; positif = droite, avant, gauche
//                         "V <numero> <montee> <roulis> <tangage> <lacet>"  idem pendant la tenue d'altitude,
//                              montee -100 a 100
//                         "C <numero> <cmd>" commande, renvoyee jusqu'a l'accuse
// Drone -> application :  "A <numero>"       accuse de reception
//                         "L <texte>"        message
//                         etat : DESARME, ARME, ATTERRIT ou URGENCE
//                         "T <etat> <imu> <calibre> <roulis> <tangage> <lacet> <m1..m4> <volts> <batterie> <altitude> <tenue>"
//                         batterie : 0 non mesuree, 1 OK, 2 faible, 3 vide
//                         altitude : cm, -1 si inconnue ; tenue : 1 si le drone tient son altitude

void demarrerWifi() {
  WiFi.mode(WIFI_AP);

  // Mot de passe tire au premier demarrage puis conserve : rien de secret dans le code.
  Preferences memoire;
  memoire.begin("drone", false);
  String garde = memoire.getString("mdp", "");
  if (garde.length() == 10) {
    strcpy(motDePasse, garde.c_str());
  } else {
    const char *alphabet = "abcdefghjkmnpqrstuvwxyz23456789";
    for (int i = 0; i < 10; i++) motDePasse[i] = alphabet[esp_random() % strlen(alphabet)];
    motDePasse[10] = '\0';
    memoire.putString("mdp", motDePasse);
  }
  memoire.end();

  wifiOk = WiFi.softAP(WIFI_NOM, motDePasse, 1, 0, 1)  // un seul telephone a la fois
           && udp.begin(PORT_UDP);
}

void lireManettes(const char *p) {
  long numero;
  int g, r, t, l;
  char reste;
  const bool tenue = p[0] == 'V';
  if (sscanf(p + 1, " %ld %d %d %d %d%c", &numero, &g, &r, &t, &l, &reste) != 5) return;
  if (g < (tenue ? -100 : 0) || g > 100 || abs(r) > 100 || abs(t) > 100 || abs(l) > 100) return;
  if (etat != ARME || !modePilote || atterrissage || numero <= dernierNumeroManettes) return;  // en retard : ignore
  dernierNumeroManettes = numero;
  dernieresManettesMs = millis();
  // Un "P" en retard pendant la tenue ne doit pas toucher aux gaz.
  if (tenue && tenueAltitude) monteeDemandee = MONTEE_PILOTE_MAX * g / 100.0f;
  if (!tenue && !tenueAltitude) {
    if (g == 0) gazDebloques = true;
    gazDemande = gazDebloques ? GAZ_MAX * g / 100.0f : 0;
  }
  roulisDemande = ANGLE_PILOTE_MAX * r / 100.0f;
  tangageDemande = ANGLE_PILOTE_MAX * t / 100.0f;
  lacetDemande = LACET_PILOTE_MAX * l / 100.0f;
  if (gazDemande > 0) derniereCommandeMs = millis();  // gaz a zero : desarmement apres 10 s
}

void traiterPaquet(char *p) {
  if (!strcmp(p, "X")) {
    arretUrgence("application");
  } else if (p[0] == 'P' || p[0] == 'V') {
    lireManettes(p);
  } else if (p[0] == 'C') {
    long numero;
    int debut = 0;
    if (sscanf(p, "C %ld %n", &numero, &debut) != 1 || debut == 0 || p[debut] == '\0') return;
    char accuse[24];
    snprintf(accuse, sizeof(accuse), "A %ld", numero);
    envoyerRadio(accuse);
    if (numero == derniereSequence) return;  // deja executee : l'accuse s'etait perdu
    derniereSequence = numero;
    executer(p + debut);
    if (etat == ARME) armeParRadio = true;
  }
}

void lireRadio() {
  if (!wifiOk) return;
  for (int n = 0; n < 10 && udp.parsePacket() > 0; n++) {
    char p[48];
    int lus = udp.read(p, sizeof(p) - 1);
    if (lus <= 0) continue;
    p[lus] = '\0';
    if (strcmp(p, "H") && strcmp(p, "X") && strncmp(p, "C ", 2) && strncmp(p, "P ", 2) && strncmp(p, "V ", 2)) continue;  // paquet inconnu
    clientIp = udp.remoteIP();
    clientPort = udp.remotePort();
    clientConnu = true;
    dernierPaquetMs = millis();
    traiterPaquet(p);
  }
}

// ---------------------------------------------------------------- Securites

void surveillerBatterie() {
  uint32_t t = millis();
  if (t - derniereMesureBattMs < PERIODE_BATTERIE_MS) return;
  derniereMesureBattMs = t;
  if (!BATTERIE_CABLEE) return;

  float v = analogReadMilliVolts(PIN_BATTERIE) * RAPPORT_PONT / 1000.0f;
  bool absente = v < TENSION_ABSENTE;
  if (batterie == BATT_ABSENTE || (absente && etat != ARME)) {
    // Branchement ou debranchement : pas de lissage entre 0 V et 4 V.
    tension = v;
    tensionCorrecteMs = t;
    batterie = absente ? BATT_ABSENTE : BATT_OK;
    if (absente) return;
  } else {
    tension += LISSAGE_BATTERIE * (v - tension);
  }

  if (tension >= TENSION_VIDE) tensionCorrecteMs = t;
  if (batterie == BATT_VIDE) {
    if (tension > TENSION_RECHARGEE) batterie = BATT_OK;
  } else if (t - tensionCorrecteMs >= DELAI_VIDE_MS) {
    batterie = BATT_VIDE;
    dire("BATTERIE VIDE : %.2f V. Rechargez-la.", tension);
    finirVol("batterie vide");
  } else if (batterie == BATT_OK && tension < TENSION_FAIBLE) {
    batterie = BATT_FAIBLE;
    dire("Batterie faible : %.2f V.", tension);
  } else if (batterie == BATT_FAIBLE && tension > TENSION_FAIBLE + 0.1f) {
    batterie = BATT_OK;
  }
}

void surveiller() {
  if (etat != ARME) return;
  uint32_t t = millis();
  if (fabsf(roulis) > ANGLE_COUPURE || fabsf(tangage) > ANGLE_COUPURE) {
    arretUrgence("inclinaison excessive");
  } else if (atterrissage) {
    return;  // rien n'interrompt la descente, sauf l'arret d'urgence et "desarm"
  } else if (armeParRadio && t - dernierPaquetMs > DELAI_LIAISON_MS) {
    finirVol("liaison Wi-Fi perdue");
  } else if (t - derniereCommandeMs > DELAI_DESARMEMENT_MS) {
    desarmer("aucune commande depuis 10 s");
  } else if (modePilote) {
    uint32_t silence = t - dernieresManettesMs;
    if (silence > DELAI_MANETTES_MS) finirVol("manettes muettes");
    else if (silence > DELAI_MANETTES_PLAT_MS) roulisDemande = tangageDemande = lacetDemande = monteeDemandee = 0;
  } else if (t - dernierMoteurMs > (modeStab ? DELAI_STAB_MS : DELAI_MOTEUR_MS)) {
    if (modeStab) dire("Fin de l'essai de stabilisation.");
    couperMoteurs();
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
    else dire("IMU en panne. Tapez cal.");
    return;
  }
  if (lu && calibre) {
    mettreAJourAngles(dt);
    suivreDerive();
  }
}

void mettreAJourLed() {
  bool allumee;
  if (etat == ARME) allumee = true;                                     // fixe : arme
  else if (etat == URGENCE || !imuOk || !calibre || batterie == BATT_VIDE) allumee = (millis() / 100) % 2;  // rapide : defaut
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
  dire("\nESP32-C3 MINI DRONE - Firmware V0.8 - ESSAIS SANS HELICES");
  if (!pwmOk) dire("ERREUR PWM : armement impossible.");

  demarrerWifi();
  afficherWifi();

  // Si le programme se bloque, la carte redemarre et les moteurs s'arretent.
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = CHIEN_DE_GARDE_MS;
  wdt.trigger_panic = true;
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  if (esp_task_wdt_add(NULL) != ESP_OK) {
    pwmOk = false;
    dire("ERREUR chien de garde : armement impossible.");
  }

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(5);
  imuOk = initialiserImu();
  if (imuOk) calibrer();
  demarrerAltitude();

  afficherAide();
  derniereCommandeMs = millis();
  dernierPasUs = micros();
}

void loop() {
  esp_task_wdt_reset();
  lireSerie();
  lireRadio();
  envoyerTelemetrie();

  uint32_t t = micros();
  if (t - dernierPasUs >= PERIODE_US) {
    float dt = min((t - dernierPasUs) * 1e-6f, 0.02f);
    dernierPasUs = t;
    pasImu(dt);
    suivreVerticale(dt);
    suivreAltitude();
    surveillerBatterie();
    surveiller();
    suivreManettes(dt);
    stabiliser(dt);
    appliquerMoteurs();
    mettreAJourLed();
  }

  if (fluxActif && millis() - dernierAffichageMs >= 100) {
    dernierAffichageMs = millis();
    dire("roulis:%.1f tangage:%.1f lacet:%.1f M1:%.0f M2:%.0f M3:%.0f M4:%.0f", roulis, tangage,
                  lacet, puissance[0], puissance[1], puissance[2], puissance[3]);
  }
}
