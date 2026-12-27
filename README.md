# ESP32-C3 Mini Drone

Mini drone à quatre moteurs piloté par un ESP32-C3 : simulation en Python, firmware Arduino et application mobile.

**État : essais au banc, sans hélices.** Le firmware est bridé et ne peut pas voler. Il a été testé sur PC, pas encore sur une carte. La simulation utilise des valeurs supposées : elle ne prouve pas que le vrai drone volera.

**Réglementation :** renseignez-vous avant tout vol. En Tunisie, une autorisation préalable semble nécessaire, voir `hardware/pieces.md`.

## Contenu

| Dossier | Contenu |
|---|---|
| `simulation/physics` | Simulation du vol. Version actuelle : `full_drone_simulation_V2_17.py` |
| `firmware/ESP32C3_Drone_V0_8` | Firmware actuel : MPU6050, sécurités, batterie, stabilisation et pilotage bridés, altitude (VL53L1X), atterrissage automatique (désactivé au banc), Wi-Fi |
| `firmware/ESP32C3_Drone_V0_3`, `V0_2` | Versions précédentes, par USB seulement |
| `mobile_app` | Application Flutter pour les essais au banc |
| `firmware/tests` | Tests du firmware sur PC |
| `hardware/pieces.md` | Liste d'achat, poids et calculs |
| `hardware/chassis` | Châssis à imprimer et montage |
| `hardware/wiring/cablage.md` | Brochage et câblage |
| `documentation/essais_banc.md` | Fiche d'essai à suivre et à remplir |

## Simulation

Depuis la racine du projet, sous Windows :

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe simulation\physics\full_drone_simulation_V2_17.py
```

Ajoutez `--test` à la dernière commande pour lancer les scénarios de robustesse au lieu des graphiques.

## Firmware

1. Câblez le drone selon `hardware/wiring/cablage.md`.
2. Ouvrez `ESP32C3_Drone_V0_8.ino` dans l'IDE Arduino (core ESP32 4.0.0, aucune autre bibliothèque).
3. Choisissez **ESP32C3 Dev Module** et **USB CDC On Boot = Enabled**.
4. Suivez `documentation/essais_banc.md`.

Tests sur PC, avec g++ installé :

```powershell
.venv\Scripts\python.exe firmware\tests\lancer_tests.py
```

## Suite

- Remplir la fiche d'essai et remplacer les valeurs supposées par des mesures.
- Essayer le capteur d'altitude sur la carte, puis ajouter le flux optique.
- Après les essais au banc : lever la limite des gaz, activer l'intégrale et `MODE_VOL` (atterrissage automatique).
