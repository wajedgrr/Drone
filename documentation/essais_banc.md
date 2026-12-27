# Fiche d'essai au banc

**Hélices retirées pendant toute la fiche.** Arrêtez-vous à la première étape qui échoue.

Firmware : `firmware/ESP32C3_Drone_V0_8`. Câblage : `hardware/wiring/cablage.md`.

## Préparation

- Arduino IDE : carte **ESP32C3 Dev Module**, **USB CDC On Boot = Enabled**.
- Moniteur série : 115200 bauds, fin de ligne « Nouvelle ligne ».
- L'IDE n'envoie `x` qu'après **Entrée** : gardez la main sur la batterie.
- Avec l'USB **et** la batterie, le **cavalier du régulateur doit être retiré** (voir `hardware/wiring/cablage.md`).

## 1. Capteur (USB seul, sans batterie)

| Essai | Attendu | Résultat |
|---|---|---|
| Démarrage, drone immobile | `IMU : identifiant 0x68`, puis `Calibration OK` | |
| Biais affichés | Chacun entre -25 et 25 deg/s | |
| `flux`, drone à plat | Roulis et tangage proches de 0 | |
| Côté **droit** vers le bas | Roulis **augmente** | |
| **Nez** vers le bas | Tangage **augmente** | |
| Rotation vers la **gauche** | Lacet **augmente** | |
| `etat` juste après `cal`, puis après 5 min à plat | Changement de chaque biais, en deg/s : | |

Si le roulis ou le tangage réagit au mauvais mouvement ou dans le mauvais sens, corrigez `ROTATION_IMU` (voir `hardware/wiring/cablage.md`), puis refaites toute cette partie.

Le gyroscope dérive en chauffant. Drone désarmé, posé et immobile, le firmware corrige cette dérive tout seul. **Avant chaque essai moteur, laissez donc le drone posé sans y toucher pendant au moins 5 secondes.**

## 2. Sécurités (USB seul, sans batterie)

| Essai | Attendu | Résultat |
|---|---|---|
| `m1 10` sans armer | Refusé | |
| `arm`, drone incliné à 20° | Refusé | |
| `arm` à plat, puis `x` | `ARRET D'URGENCE` | |
| `arm` sans `reset` | Refusé | |
| `reset`, `arm`, attendre 10 s | Désarmement | |
| `arm`, incliner à plus de 45° | Arrêt d'urgence | |
| `reset`, `arm`, débrancher SDA | Arrêt d'urgence | |

## 3. Moteurs (batterie branchée, SANS hélices)

Au branchement et au démarrage, **aucun moteur ne doit bouger**. Sinon, vérifiez les résistances de 10 kΩ.

| Commande | Position attendue | Sens vu de dessus | Puissance de démarrage | Résultat |
|---|---|---|---|---|
| `m1 10` | Avant gauche | Horaire | | |
| `m2 10` | Avant droite | Antihoraire | | |
| `m3 10` | Arrière droite | Horaire | | |
| `m4 10` | Arrière gauche | Antihoraire | | |

Si un moteur ne démarre pas, montez jusqu'à 20 %. S'il chauffe, arrêtez.

### Batterie

Mesurez la tension de la batterie avec un multimètre, puis tapez `etat`.

| Essai | Attendu | Résultat |
|---|---|---|
| Tension affichée par le drone | À 0,05 V près de celle du multimètre | |
| USB seul, GPIO0 relié au pont diviseur | `non mesuree` | |

En cas d'écart, corrigez `RAPPORT_PONT` dans le firmware : nouvelle valeur = ancienne valeur × tension du multimètre ÷ tension affichée. **Ne déchargez pas volontairement une batterie LiPo** pour tester les seuils : ils sont vérifiés par les tests sur PC.

## 4. Stabilisation (batterie branchée, SANS hélices)

Tapez `arm`, puis `stab 15`, et inclinez le drone à la main.

| Mouvement | Moteurs qui accélèrent | Résultat |
|---|---|---|
| Côté droit vers le bas | M2 et M3 | |
| Côté gauche vers le bas | M1 et M4 | |
| Nez vers le bas | M1 et M2 | |
| Queue vers le bas | M3 et M4 | |

**Une réaction inversée = ne jamais monter les hélices** avant correction.

## 5. Application (SANS hélices)

Voir `mobile_app/README.md`. Commencez sans batterie.

| Essai | Attendu | Résultat |
|---|---|---|
| Connexion au Wi-Fi MiniDrone, puis **Se connecter** | « Prêt, désarmé » | |
| Incliner le drone | L'horizon suit | |
| Armer, puis **ARRÊT D'URGENCE** | « Arrêt d'urgence actif » | |
| Lever l'arrêt, armer, couper le Wi-Fi du téléphone | Désarmement en 0,5 s (message par USB) | |
| Armer, puis quitter l'application | Désarmement | |
| Avec la batterie : essai d'un moteur, puis arrêt d'urgence | Le moteur s'arrête aussitôt | |

### Manettes (batterie branchée, SANS hélices)

Armez, touchez **Ouvrir les manettes**, tenez le drone à plat et montez les gaz vers 60 %.

| Manette | Moteurs qui accélèrent | Résultat |
|---|---|---|
| Droite, vers la droite | M1 et M4 | |
| Droite, vers la gauche | M2 et M3 | |
| Droite, vers le haut (avancer) | M3 et M4 | |
| Droite, vers le bas (reculer) | M1 et M2 | |
| Gauche, vers la gauche (rotation à gauche) | M1 et M3 | |
| Gauche, vers la droite (rotation à droite) | M2 et M4 | |

| Essai | Attendu | Résultat |
|---|---|---|
| Lever le doigt droit | Les quatre moteurs reviennent à la même puissance | |
| Couper le Wi-Fi du téléphone | Arrêt en 0,5 s environ | |

### Altitude (VL53L1X, SANS hélices)

Tapez `cal`, drone posé, puis `etat`. Les hauteurs sont mesurées depuis le sol jusqu'au dessous du drone.

| Essai | Attendu | Résultat |
|---|---|---|
| Message après `cal` | « Capteur d'altitude : VL53L1X » | |
| Drone tenu à 50 cm, puis 1 m (mètre ruban) | Altitude à 3 cm près dans l'application, après armement | |
| Main qui passe vite sous le drone | L'altitude ne saute pas longtemps | |
| Drone tenu à 1 m, gaz à 60 %, **Tenir l'altitude** | « Altitude tenue » | |
| Baisser doucement le drone de 20 cm | Les moteurs accélèrent | |
| Lever doucement le drone de 20 cm | Les moteurs ralentissent | |
| Cacher le capteur avec la main pendant la tenue | Moteurs coupés en 1 s environ, « altitude perdue » | |

### Atterrissage automatique

Ne le testez pas au banc : `MODE_VOL` reste à `false`, et une liaison perdue ou une batterie vide **coupe les moteurs aussitôt**. En vol (`MODE_VOL = true`), les mêmes défauts déclenchent une descente d'environ 0,5 m/s.

Avec le VL53L1X, le drone se pose sur le modèle à environ 0,2 m/s. Sans ce capteur, la descente reste approximative. Sur le modèle, le drone touche alors le sol entre 0,4 et 1,4 m/s, mais il peut d'abord monter si l'accéléromètre est mal calibré ou si la panne arrive en pleine montée. Calibrez avant chaque vol et gardez l'arrêt d'urgence à portée de main.

## 6. Mesures pour la suite

La simulation utilise des valeurs supposées. Elles sont à remplacer par les vôtres.

| Grandeur | Valeur simulée | Valeur mesurée |
|---|---|---|
| Masse complète, batterie comprise | 60 g | |
| Distance du centre à un moteur | 55 mm | |
| Poussée maximale d'un moteur | 0,35 N (36 g) | |
| Référence des moteurs | – | |
| Référence des hélices | – | |
| Référence de la batterie | – | |

### Poussée (plus tard, moteur sur un support fixé)

Pour voler correctement, la poussée totale doit atteindre environ deux fois le poids.

Le firmware suppose que la poussée est proportionnelle à la puissance (`EXPOSANT_POUSSEE = 1`). Pour le vérifier, mesurez la poussée à une puissance, puis au double, avec une batterie chargée :

| Poussée au double de puissance ÷ poussée de départ | `EXPOSANT_POUSSEE` |
|---|---|
| 1,8 | 0,85 |
| 2 | 1 |
| 2,8 | 1,5 |
| 4 | 2 |

Sur PC, la valeur 1 reste sûre pour des moteurs de 0,85 à 2. L'essai moteur est limité à 20 % : ne montez pas cette limite vous-même avec une hélice.
