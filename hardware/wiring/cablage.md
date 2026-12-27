# Câblage

Brochage utilisé par les firmwares V0.2 à V0.5. Vérifiez que votre carte ESP32-C3 sort bien ces broches.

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

Orientation : **X vers l'avant, Y vers la gauche, puce vers le haut**, au plus près du centre du drone.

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
- Seuils du firmware V0.5 : armement refusé sous 3,6 V, alerte sous 3,5 V, moteurs coupés après 1 s sous 3,2 V. À adapter à la fiche technique de votre batterie.
- Prévoyez un **interrupteur ou un connecteur facile à arracher**.
- Ne branchez pas l'USB et la batterie sur l'alimentation de la carte en même temps, sauf si son schéma montre qu'elle le permet.
- Vérifiez que le régulateur de la carte tient 3,3 V quand la batterie baisse. Sinon l'ESP32 redémarrera en vol.
