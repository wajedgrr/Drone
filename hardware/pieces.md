# Liste des pièces

Choix fait pour le firmware et la simulation actuels : 4 moteurs à balais, batterie 1S, 55 mm du centre à chaque moteur. Les liens tunisiens sont plus bas.

## Dans quel ordre acheter

1. **Commande 1, pour tester sans danger :** ESP32-C3, MPU6050, VL53L1X, plaque d'essai, fils Dupont, câble USB-C, fer à souder. Suffit pour les parties 1 et 2 de la fiche d'essai et pour la mesure d'altitude.
2. **Commande 2, une fois la commande 1 validée :** tout le reste.

## En Tunisie

**Avant d'acheter les moteurs, les hélices et la batterie, et avant tout vol, même en intérieur, renseignez-vous auprès de l'OACA** (aviation civile). D'après les sources ci-dessous, l'importation et l'utilisation d'un drone demandent une autorisation préalable, avec un risque de confiscation et de sanctions. Aucun texte officiel tunisien précisant le cas d'un petit drone fait maison n'a été trouvé.

- [Diplomatie belge](https://diplomatie.belgium.be/fr/pays/tunisie/voyager-en-tunisie-conseils-aux-voyageurs/legislation-locale-en-tunisie)
- [Diplomatie française](https://www.diplomatie.gouv.fr/fr/information-par-pays/tunisie/conseils-aux-voyageurs-informations-utiles)
- [Ilboursa, loi de finances 2026](https://www.ilboursa.com/marches/les-agriculteurs-desormais-autorises-a-importer-posseder-et-utiliser-des-drones_58140)

Relevé du 27 décembre 2026. Prix et stocks à confirmer avant de payer.

### Commande 1 : essais par USB

| Pièce | Qté | Boutique | Prix unitaire | Remarque |
|---|---|---|---|---|
| ESP32-C3 Mini, USB-C | 1 | [Souilah](https://souilah-electronique.tn/accueil/2488-carte-de-developpement-esp32-c3-mini-avec-port-usb-c.html) | 20 DT | Autre choix : [Didactico](https://didactico.tn/produit/super-mini-carte-esp32-c3/), 32 DT, en stock |
| MPU6050 GY-521 | 1 | [CoThings](https://cothings.net/products/module-mpu-6050-gy-521-3-axes-gyro-accelerometer) | 8,5 DT | Aussi chez [Seli](https://seli.tn/product/mpu6050-gy-521-accelerometre-et-gyroscope-3-axes/) |
| Plaque d'essai 830 points | 1 | [CoThings](https://cothings.net/products/plaque-dessai-830-points) | 6,7 DT |  |
| 40 fils mâle-mâle | 1 | [CoThings](https://cothings.net/products/jeux-de-40-fils-connexion-malemale-10cm-pour-arduino) | 5,4 DT |  |
| 40 fils mâle-femelle | 1 | [CoThings](https://cothings.net/products/jeux-de-40-fils-connexion-malefemelle-10cm-pour-arduino) | 5,4 DT |  |
| Câble USB-C, données et charge | 1 | [Souilah](https://souilah-electronique.tn/accueil/2471-cable-usb-type-c-pour-esp32-longueur-1m-data-charge.html) | 8 DT |  |
| Fer à souder 60 W réglable | 1 | [CoThings](https://cothings.net/products/fer-a-souder-60w-220v-eu-plug) | 12,15 DT |  |
| Étain 0,5 mm, 50 g | 1 | [CoThings](https://cothings.net/products/fil-de-soudure-0-5mm-50g) | 9 DT |  |

Chez Seli, l'ESP32-C3 Super Mini « Simple » était en rupture. L'option « Extension » à 12 DT n'est pas la carte.

### Commande 2 : vol (voir d'abord la réglementation ci-dessus)

| Pièce | Qté | Boutique | Prix unitaire | Remarque |
|---|---|---|---|---|
| Moteur « 8523 » horaire (CW) | 3 | [2B Trading](https://2btrading.tn/moteur-servo-pompe/8225-micro-moteur-8523-cc-37v.html) | 11,2 DT | Longueur à confirmer, 20 ou 23 mm. Le [8520 CW](https://2btrading.tn/robotique/9731-micro-moteur-8520-37v-14800rpm-cw.html) est en rupture |
| Moteur « 8523 » antihoraire (CCW) | 3 | [2B Trading](https://2btrading.tn/moteur-servo-pompe/8226-micro-moteur-8523-ccw-37v.html) | 11,2 DT | Ne pas mélanger avec le [8520 CCW](https://2btrading.tn/robotique/10533-micro-moteur-8520-37v-14800rpm-ccw.html), 8 DT |
| Hélices 75 mm L/R | 6 de chaque sens | [2B Trading](https://2btrading.tn/accueil/2783-helice-75mm-lr-rouge-noir.html) | 5 DT | Trou de 1 mm et vente par paire à confirmer. 65 mm introuvable |
| MOSFET AO3400 | 6 | [Seli](https://seli.tn/product/ao3400-30v-58a-transistor-mosfet-n-channel/) | 0,8 DT |  |
| Diode SS34 | 6 | [SNE Sometel](https://snesometel.tn/fr/diodes/13375-diode-schottky-ss34-3a-40v-smd.html) | 0,6 DT | Mégrine |
| Résistances 100 Ω (10) | 1 | [CoThings](https://cothings.net/products/resistance-100o-14w-1-pieces) | 0,5 DT |  |
| Résistances 10 kΩ (10) | 1 | [CoThings](https://cothings.net/products/resistor-10k-1-4w-1-10pcs) | 0,5 DT |  |
| Résistances 100 kΩ (10) | 1 | [CoThings](https://cothings.net/products/resistance-100k-14w-1-pieces) | 0,5 DT |  |
| Condensateur 470 µF 16 V | 1 | [CoThings](https://cothings.net/products/condensateur-16v-470uf) | 0,45 DT | « Low ESR » non précisé |
| Élévateur MT3608 | 1 | [CoThings](https://cothings.net/products/mt3608-2a-max-dc-module-de-puissance-booster-power) | 3,7 DT | Remplace le régulateur 3,3 V, introuvable. Voir ci-dessous |
| LiPo 1S 650 mAh 70C | 2 | [2B Trading](https://2btrading.tn/batteries-et-chargeurs/4266-batterie-turnigy-nano-tech-plus-650mah-1s-70c-lipo-pack-wjst-ph.html) | 25,5 DT | 20 g, 53 × 31 × 7 mm : châssis à adapter |
| Connecteurs XT30, mâle et femelle | 2 | [2B Trading](https://2btrading.tn/robotique/4999-xt30u-connecteur-male-femelle.html) | 3,5 DT | Remplacent le BT2.0, introuvable |
| Chargeur USB LiPo 1S, 500 mA | 1 | [CoThings](https://cothings.net/products/chargeur-usb-pour-batterie-lipo-3-7v-1s-a-2pin-jst-2-54mm-1) | 7 DT | Prise différente de la batterie : adaptateur à faire |
| Fil silicone 18 AWG, 1 m | 2 couleurs | [2B Trading](https://2btrading.tn/cordon-cable/7314-1782-cable-silicone-fil-flexible-18awg-par-metre.html) | 9,5 DT | Batterie |
| Fil souple 0,12 mm², 1 m | 4 | [Celectronix](https://www.celectronix.com/autres-c-bles-et-fils/3639-fils-souple-0-12mm-violet-par-metre.html) | 0,25 DT | Signaux |
| Plaque à trous 2 × 8 cm | 1 | [CoThings](https://cothings.net/products/carte-de-prototype-pcb-perforee-double-face-2x8cm) | 1,5 DT |  |
| Barrette mâle 40 broches | 1 | [CoThings](https://cothings.net/products/bande-de-connecteurs-males-1-x-40-broches-rouge-2-54-mm-copie) | 0,5 DT |  |
| Cavalier 2,54 mm | 1 | [CoThings](https://cothings.net/products/cavalier-jumper-noir-2-54mm) | 0,15 DT |  |
| Gaine thermorétractable 4 mm, 1 m | 1 | [CoThings](https://cothings.net/products/gaine-thermoretractable-4mm-noir-1-metre) | 1 DT |  |
| Ruban double face | 1 | [CoThings](https://cothings.net/products/scotch-double-face-18mmx-10m) | 2,5 DT | Préférer une version mousse en quincaillerie |

### Altitude et outils

| Pièce | Qté | Boutique | Prix unitaire | Remarque |
|---|---|---|---|---|
| Capteur 4 m GY-56 (VL53L1X annoncé) | 1 | [2B Trading](https://2btrading.tn/accueil/10043-module-capteur-de-distance-laser-gy-56-gy56-i2c-iic-tof-temps-de-vol-4m-vl53llx-avec-couvercle-optique.html) | 45 DT | **Pas reconnu par le firmware V0.8** : un microcontrôleur intégré répond à la place du capteur |
| Multimètre | 1 | [CoThings](https://cothings.net/products/multimetre-digital-600v-10a-total) | 50 DT |  |
| Balance 0,01 g, 200 g | 1 | [BigShop](https://www.bigshop.com.tn/product/balance-de-precision-numerique-pour-bijoux-et-cuisine-0-01-a-200g) | 35 DT |  |
| Pince coupante | 1 | [CoThings](https://cothings.net/products/plato-170-pince-coupante-diagonale-electronique) | 5,8 DT |  |
| Lunettes de protection | 1 | [CoThings](https://cothings.net/products/total-lunettes-de-protection-tsp304) | 6 DT |  |

### Ce que ces pièces changent

- **Hélices de 75 mm et batterie de 31 mm de large :** le châssis actuel ne convient pas. Ne l'imprimez pas avant son adaptation.
- **MT3608 :** réglez-le à 5,0 V au multimètre **avant** de le relier à la carte. Branchement : batterie → MT3608 → cavalier → broche **5V** (jamais 3V3). Retirez le cavalier avant de brancher l'USB. Montage non essayé.
- **Poids :** environ 73 g au lieu de 64 g, soit un rapport poussée ÷ poids d'environ 1,9 avec 35 g par moteur. La poussée du 8523 avec une hélice de 75 mm reste à mesurer.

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

### Montage et mesure

| Pièce | Qté |
|---|---|
| Fil silicone 24 AWG (batterie, moteurs) et 30 AWG (signaux) | 1 m de chaque |
| Élastiques pour la batterie | 4 |
| Châssis imprimé en PETG par un atelier (environ 15 g) | 1 |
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
