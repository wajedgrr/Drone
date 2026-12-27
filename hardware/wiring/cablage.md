# Câblage

Brochage utilisé par les firmwares V0.2 à V0.8. Vérifiez que votre carte ESP32-C3 sort bien ces broches.

## Broches

| GPIO | Fonction | État |
|---|---|---|
| 1 | Moteur 1, avant gauche | Utilisé |
| 3 | Moteur 2, avant droite | Utilisé |
| 4 | Moteur 3, arrière droite | Utilisé |
| 7 | Moteur 4, arrière gauche | Utilisé |
| 5 | SDA (I2C) | Utilisé |
| 6 | SCL (I2C) | Utilisé |
| 0 | Tension batterie | Utilisé, protection de la batterie |
| 8 | LED d'état | Utilisé |
| 10 | INT du MPU6050 | Réservé |
| 20 | RX du flux optique (UART) | Réservé |
| 21 | Libre | Des messages y sortent au démarrage |
| 2, 9 | Ne pas utiliser | Mode de démarrage |
| 18, 19 | USB | Programmation |

## MPU6050

| MPU6050 | ESP32-C3 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO5 |
| SCL | GPIO6 |
| AD0 | GND (adresse 0x68) |

Orientation : **puce vers le haut**, au plus près du centre du drone. Les flèches X et Y sont imprimées sur la carte. Réglez `ROTATION_IMU` dans le firmware selon la flèche X, vue de dessus :

| Flèche X vers | `ROTATION_IMU` |
|---|---|
| L'avant | 0 (valeur actuelle) |
| La gauche | 90 |
| L'arrière | 180 |
| La droite | 270 |

Un mauvais réglage rend le drone incontrôlable : faites toujours la partie 1 de `documentation/essais_banc.md` après un changement.

## VL53L1X (altitude, facultatif)

| VL53L1X | ESP32-C3 |
|---|---|
| VIN | 3V3 |
| GND | GND |
| SDA | GPIO5, avec le MPU6050 |
| SCL | GPIO6, avec le MPU6050 |
| XSHUT, GPIO1 | Non branchés |

Placez-le **sous le drone, face au sol**, vitre dégagée et film de protection retiré. Rien ne doit passer devant : ni fil, ni pied, ni hélice. Il voit jusqu'à environ 3,5 m, beaucoup moins en plein soleil ou sur un sol noir.

Prenez un module dont la notice indique que XSHUT est tiré à l'état haut ; sinon, reliez XSHUT à 3V3. Ne le confondez pas avec le VL53L0X, que ce firmware ne reconnaît pas.

L'I2C doit rester en 3,3 V : les broches de l'ESP32-C3 ne supportent pas le 5 V.

## Moteurs à balais (un montage par moteur)

```
 Batterie + ───┬──────────────┐
               │              │
            Moteur        Diode (trait côté batterie +)
               │              │
               ├──────────────┘
               │
             Drain
 GPIO ─ 100 Ω ─ Grille   MOSFET canal N
          │  Source
        10 kΩ  │
          │    │
 GND ─────┴────┴───── Batterie − et GND de l'ESP32
```

- **MOSFET :** canal N dont la résistance est garantie pour une grille à 2,5 V ou 3,3 V (AO3400, par exemple). Vérifiez que son courant dépasse le courant de blocage du moteur.
- **Résistance de 10 kΩ :** indispensable. Elle garde le moteur arrêté tant que l'ESP32 n'a pas démarré.
- **Diode :** Schottky, dimensionnée pour le courant du moteur.
- **Condensateur :** 220 à 470 µF entre batterie + et −, près des moteurs.

Pour des moteurs **sans balais**, ce montage ne convient pas : il faut des ESC et un autre firmware.

## Sens de rotation, vu de dessus

```
              AVANT
   M1 horaire      M2 antihoraire
            \      /
             \    /
             /    \
            /      \
   M4 antihoraire  M3 horaire
```

Sur un moteur à balais, inversez les deux fils pour changer de sens. Chaque hélice doit correspondre au sens de son moteur et souffler vers le bas.

## Batterie (1S, 4,2 V maximum)

- Mesure : batterie + → 100 kΩ → GPIO0 → 100 kΩ → GND.
- **Le pont diviseur est nécessaire** pour la protection de la batterie. Sans lui, GPIO0 reste en l'air et la tension lue est fausse. Pour des essais par USB sans pont, reliez GPIO0 à GND.
- Seuils du firmware V0.8 : armement refusé sous 3,6 V, alerte sous 3,5 V, moteurs coupés après 1 s sous 3,2 V. À adapter à la fiche technique de votre batterie.
- Prévoyez un **interrupteur ou un connecteur facile à arracher**.
- Alimentation de la carte : batterie → régulateur 3,3 V élévateur-abaisseur → **cavalier** → broche 3V3. Le régulateur de la carte ne suffit pas : il ne peut pas tenir 3,3 V quand la batterie passe en dessous, et l'ESP32 redémarrerait en vol.
- **Avec l'USB, retirez le cavalier.** La batterie n'alimente alors que les moteurs. Gardez les GND reliés. Remettez-le seulement une fois l'USB débranché.
