# Châssis imprimé

![Aperçu du châssis](apercu.png)

`chassis_drone.3mf` contient le châssis et ses 4 pieds, prêts pour le logiciel d'impression. **Jamais imprimé ni essayé.** Les cotes viennent de fiches techniques ou d'estimations.

## Avant d'imprimer

| À mesurer sur vos pièces | Prévu |
|---|---|
| Diamètre et longueur d'un moteur | 8,5 × 20 mm |
| MPU6050 | 21 × 16 mm, largeur de 21 mm en travers du drone |
| ESP32-C3 | 18 × 23 mm |
| Batterie | 60 × 19 × 7 mm |
| VL53L1X | 13 × 18 mm |

**MPU6050 :** la flèche X de la carte doit pointer vers l'avant et Y vers la gauche. Le logement ne permet pas de tourner la carte d'un quart de tour. Si les flèches ne correspondent pas, ne montez pas la carte ainsi : il faut adapter le châssis ou le firmware.

## Impression

- Matière : **PETG**. Le PLA ramollit près des moteurs chauds.
- 3 parois, remplissage 100 %, à plat, sans support. Environ 15 g de filament.
- **Imprimez d'abord un seul pied.** Le moteur doit entrer en forçant un peu. Sinon, il faut changer le serrage (0,15 mm) dans le modèle.

## Montage

1. Glissez chaque moteur dans son manchon **par le bas**, jusqu'à la butée.
2. Emboîtez un pied sous chaque moteur, fente vers le centre pour laisser sortir les fils.
3. Collez le MPU6050 au centre avec de la mousse adhésive, l'ESP32 à l'avant (USB vers l'avant), la carte des moteurs à l'arrière et le régulateur sur l'aile droite.
4. Collez le VL53L1X **sous** l'aile gauche, face au sol.
5. Fixez la batterie dessous avec deux élastiques, sur les crochets.
6. Attachez les fils le long des bras, loin des hélices.
7. **Hélices en dernier**, après tous les essais au banc.

La flèche gravée montre l'avant.

## Calculs

| | Résultat |
|---|---|
| Poids du châssis et des pieds | environ 14 g |
| Poids total du drone | environ 64 g |
| Atterrissage dur, 10 N sur un pied | facteur de sécurité estimé 2,3 |
| Choc de côté, 10 N | facteur de sécurité estimé 2,3 |
| Poussée maximale | facteur de sécurité estimé 20 |

Les vibrations et les vraies chutes ne sont pas calculées. Une mauvaise impression résisterait moins bien.

L'inertie tirée du modèle (environ 0,00005 kg·m² en roulis et tangage) est plus faible que celle du firmware (0,00012). Sur PC, le firmware reste stable avec cette valeur ; la réduire dans le firmware diminuait la précision avec des moteurs inégaux. Ne la changez pas sans essai.

## Précautions

- Les hélices n'ont **pas de protection** : tenez-vous à distance, visage compris.
- La batterie est exposée sous le drone, à environ 6 mm du sol. Posez-le sur une surface lisse, et ne réutilisez pas une batterie percée, pliée ou gonflée.
- Faites vérifier le châssis par une personne compétente avant le premier vol.
