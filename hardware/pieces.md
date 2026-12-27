# Liste des pièces

Choix fait pour le firmware et la simulation actuels : 4 moteurs à balais, batterie 1S, 55 mm du centre à chaque moteur. Les prix et les stocks ne sont pas vérifiés : ils dépendent de votre pays.

## Dans quel ordre acheter

1. **Commande 1, pour tester sans danger :** ESP32-C3, MPU6050, VL53L1X, plaque d'essai, fils Dupont, câble USB-C, fer à souder. Suffit pour les parties 1 et 2 de la fiche d'essai et pour la mesure d'altitude.
2. **Commande 2, une fois la commande 1 validée :** tout le reste.

## À acheter

### Électronique

| Pièce | Qté | À vérifier avant d'acheter |
|---|---|---|
| ESP32-C3 Super Mini | 1 | Broches 0, 1, 3, 4, 5, 6 et 7 accessibles |
| Module MPU6050 (GY-521) | 1 | |
| Module **VL53L1X** | 1 | Pas un VL53L0X. XSHUT tiré à l'état haut |
| Régulateur 3,3 V **élévateur-abaisseur** (Pololu S7V8F3 ou équivalent) | 1 | Entrée dès 2,7 V, au moins 500 mA |

### Propulsion

| Pièce | Qté | À vérifier avant d'acheter |
|---|---|---|
| Moteurs 8520 (8,5 × 20 mm), axe de 1 mm, 3,7 V | 4 + 2 de rechange | **2 horaires et 2 antihoraires** |
| Hélices de 65 mm, trou de 1 mm | 4 + 8 de rechange | 2 sens, assortis aux moteurs. Pas de 75 mm : trop près les unes des autres |
| MOSFET AO3400A (SOT-23) | 4 + 2 | Résistance garantie à 2,5 V |
| Diode Schottky SS34 | 4 + 2 | 3 A, 40 V |
| Résistances 100 Ω et 10 kΩ | 4 de chaque | |
| Résistances 100 kΩ | 2 | Pont diviseur de la batterie |
| Condensateur 470 µF, 6,3 V ou plus | 1 | Faible résistance série (« low ESR ») |

### Énergie

| Pièce | Qté | À vérifier avant d'acheter |
|---|---|---|
| Batterie LiPo 1S, 600 mAh, 30C ou plus | 2 | 12 à 14 g, environ 60 × 19 × 7 mm |
| Connecteur **BT2.0** (mâle et femelle) | 2 paires | Le même que la batterie. Le PH2.0 est trop juste, voir plus bas |
| Chargeur LiPo 1S | 1 | Connecteur compatible, 0,6 A au plus |
| Sac ignifugé pour LiPo | 1 | |

### Montage et mesure

| Pièce | Qté |
|---|---|
| Fil silicone 24 AWG (batterie, moteurs) et 30 AWG (signaux) | 1 m de chaque |
| Élastiques pour la batterie | 4 |
| Filament PETG (environ 15 g par châssis) | 1 bobine |
| Cavalier 2 broches (2,54 mm), entre régulateur et 3V3 | 1 |
| Petite plaque à trous ou adaptateurs SOT-23 | 1 |
| Mousse adhésive pour le MPU6050 (vibrations) | 1 |
| Plaque d'essai et fils Dupont | 1 lot |
| Câble USB-C **de données** (certains ne font que charger) | 1 |
| Fer à souder à pointe fine et étain | 1 |
| Multimètre et balance au 0,1 g | 1 de chaque |

## Poids

| Élément | Poids | Origine |
|---|---|---|
| 4 moteurs | 20,8 g | Vendeur : 5,2 g pièce |
| Batterie | 14 g | Vendeur : 12 à 14 g |
| VL53L1X et régulateur | 1,1 g | Pololu : 0,5 g et 0,6 g |
| Châssis et pieds imprimés | 14 g | Modèle 3D, voir `hardware/chassis` |
| Fils et connecteur | 4 g | Estimation |
| ESP32-C3 et MPU6050 | 5 g | Estimation |
| MOSFET, diodes, condensateur | 2,5 g | Estimation |
| Hélices | 2,4 g | Estimation |
| **Total** | **environ 64 g** | Simulation : 60 g |

## Calculs

| Grandeur | Résultat | Avis |
|---|---|---|
| Poussée totale ÷ poids, moteurs de 35 g | 2,2 | Correct (viser 2) |
| Même calcul, mauvais moteurs de 30 g | 1,9 | Limite |
| Courant en vol stationnaire | 3,6 à 4,5 A | |
| Courant maximal | environ 11 A | Batterie 600 mAh 30C : 18 A |
| Autonomie | **environ 5 min** | Le calcul donne 6,5 à 8 min ; un drone réel presque identique tient 5 à 6 min avec 650 mAh |
| Échauffement d'un MOSFET à 2,8 A | 0,4 W | Limite : 1,4 W |
| Espace entre deux hélices de 65 mm | 13 mm | Correct |

**Pourquoi le BT2.0 :** son fabricant l'annonce pour 9 A en continu, contre 4,5 A pour le PH2.0. Le vol stationnaire demande déjà environ 4 A.

**Pourquoi le régulateur :** celui de la carte ne fait qu'abaisser la tension. Quand les moteurs accélèrent, une batterie 1S peut passer sous 3,3 V et l'ESP32 redémarrerait en vol. Branchement : batterie → régulateur → **cavalier** → broche 3V3. **Retirez le cavalier avant de brancher l'USB** : la carte est alors alimentée par l'USB, et la batterie n'alimente que les moteurs.

## À confirmer à la réception

1. **Pesez tout.** Au-delà de 70 g, le rapport poussée ÷ poids passe sous 2.
2. **Mesurez la poussée** d'un moteur, sur un support fixé. Les vendeurs annoncent 35 à 45 g, un essai indépendant « 30 g ou plus ».
3. **Relevez la poussée à plusieurs puissances.** Le firmware la suppose proportionnelle à la commande, comme l'a mesuré un banc d'essai sur un 8520. Voir « Poussée » dans `documentation/essais_banc.md`.
4. **Relevez la tension limite** de la batterie dans sa notice (seuils du firmware : 3,6, 3,5 et 3,2 V).

## Sources

- [Essai de moteurs 8520 : rendement de 4 à 5 g/W, poussée selon la commande](https://notblackmagic.com/projects/motor-test-stand/)
- [Drone réel de 59 à 65 g en 8520, hélices de 65 mm, 5 à 6 min](https://rotorbuilds.com/build/27142)
- [Essai de poussée avec hélices de 55, 60 et 66 mm](https://www.remma.net/?p=1243)
- [Moteurs 8520 et hélices de 65 mm, avis avec mesures](https://robu.in/?p=46494)
- [AO3400A, fabricant](https://www.aosmd.com/products/mosfets/low-voltage-mosfets-12v-30v/ao3400a)
- [Régulateur Pololu S7V8F3](https://www.pololu.com/product/2122) et [module VL53L1X Pololu](https://www.pololu.com/product/3415/specs)
- [Batterie 1S 600 mAh, 12 g](https://alofthobbies.com/products/gens-ace-1s-600mah-45c-jst-phr-2-0) et [14 g](https://pyrodrone.com/collections/1s-batteries/products/pyrodrone-1s-600mah-50c-lipo-5-pk)
- [Connecteurs BT2.0 et PH2.0](https://betafpv.com/collections/products-excluding-o4-series/products/bt2-0-connectors-10pcs)
- [ESP32-C3 Super Mini, brochage](https://lastminuteengineers.com/esp32-c3-super-mini-pinout-reference/)
