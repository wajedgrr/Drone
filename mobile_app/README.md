# Application Mini Drone

Application Flutter (Android, iOS) pour les essais au banc du drone, **sans hélices**. Elle demande le firmware `ESP32C3_Drone_V0_4`. Ce n'est pas une radiocommande de vol.

Elle affiche les angles, la puissance des moteurs et la tension, et permet de calibrer, d'armer, d'essayer un moteur, de lancer la stabilisation et de tout arrêter.

## Utilisation

1. Au premier démarrage du drone, notez le mot de passe Wi-Fi affiché par USB (commande `wifi` pour le revoir).
2. Connectez le téléphone au réseau **MiniDrone**. S'il signale l'absence d'Internet, restez connecté.
3. Ouvrez l'application et touchez **Se connecter**.

Le drone se désarme si l'application ne répond plus pendant 0,5 s, ou si elle passe en arrière-plan.

## Installer sur un téléphone Android

Depuis `mobile_app` :

```powershell
flutter build apk --release
```

Copiez `build/app/outputs/flutter-apk/app-release.apk` sur le téléphone et ouvrez-le. Cet APK est signé avec une clé de test : il ne convient pas au Play Store.

## Essayer sans le drone

**Mode démo :** sur l'écran de connexion, touchez **Essayer sans drone**. Un bandeau jaune reste affiché et rien n'est envoyé sur le réseau.

**Firmware simulé sur PC**, plus fidèle. Depuis la racine du projet :

```powershell
.venv\Scripts\python.exe firmware\tests\lancer_simulateur.py
```

Dans l'émulateur Android, saisissez l'adresse `10.0.2.2`.

## Tests

`flutter test` vérifie l'écran. Pour tester aussi le dialogue avec le firmware simulé, depuis la racine :

```powershell
.venv\Scripts\python.exe firmware\tests\lancer_simulateur.py --compiler mobile_app\build\simulateur.exe
```

Puis, depuis `mobile_app` :

```powershell
$env:SIMULATEUR = "$PWD\build\simulateur.exe"; flutter test
```
