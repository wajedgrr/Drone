// Fait dialoguer la vraie liaison de l'application avec le vrai firmware, compilé pour PC :
//   python firmware/tests/lancer_simulateur.py --compiler simulateur.exe
//   (variable d'environnement SIMULATEUR = chemin de simulateur.exe)
import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:mini_drone/drone_link.dart';

void main() {
  final exe = Platform.environment['SIMULATEUR'];

  Future<void> attendre(bool Function() vrai, String quoi, {int ms = 3000}) async {
    final h = Stopwatch()..start();
    while (!vrai()) {
      if (h.elapsedMilliseconds > ms) fail('Délai dépassé : $quoi');
      await Future<void>.delayed(const Duration(milliseconds: 10));
    }
  }

  test('application et firmware', () async {
    final sim = await Process.start(exe!, []);
    addTearDown(sim.kill);
    // Sans lecture, le tampon de sortie se remplit et bloque le simulateur.
    sim.stdout.drain<void>();
    sim.stderr.drain<void>();
    final lien = DroneLink();
    addTearDown(lien.dispose);
    bool etat(String e) => lien.telemetrie?.etat == e;

    await lien.connecter(adresse: '127.0.0.1');
    await attendre(() => lien.connecte && lien.telemetrie!.calibre, 'connexion', ms: 10000);

    lien.commander('arm');
    await attendre(() => etat('ARME'), 'armement');
    lien.commander('m2 12');
    await attendre(() => lien.telemetrie!.moteurs[1] == 12, 'moteur 2');
    lien.commander('stab 15');
    await attendre(() => lien.telemetrie!.moteurs.every((m) => m > 0), 'stabilisation');

    // Pilotage : au-delà des 0,5 s de silence tolérées, puis arrêt par la page.
    expect(lien.demarrerPilotage(), isTrue);
    await Future<void>.delayed(const Duration(milliseconds: 300));
    expect(lien.telemetrie!.moteurs, everyElement(0));
    lien.gaz = 0.8;
    await Future<void>.delayed(const Duration(milliseconds: 2500));
    expect(etat('ARME'), isTrue);
    double cote(int a, int b) => lien.telemetrie!.moteurs[a] + lien.telemetrie!.moteurs[b];
    lien.manetteRoulis = 1; // cible 10° à droite, le drone reste sous 6° : la gauche doit pousser
    await attendre(() => cote(0, 3) > cote(1, 2) + 5, 'réaction à la manette');
    lien.manetteRoulis = 0;
    await attendre(() => lien.telemetrie!.altitude != null, 'altitude');
    expect(lien.telemetrie!.altitude, closeTo(0.6, 0.15));
    expect(lien.tenirAltitude(), isTrue);
    await attendre(() => lien.telemetrie!.tenue, 'tenue d’altitude');
    await Future<void>.delayed(const Duration(milliseconds: 1500));
    expect(lien.telemetrie!.tenue, isTrue);
    lien.arreterPilotage();
    await attendre(() => etat('DESARME'), 'fin du pilotage');
    expect(lien.telemetrie!.moteurs, everyElement(0));
    lien.commander('arm');
    await attendre(() => etat('ARME'), 'réarmement');
    lien.demarrerPilotage();
    await Future<void>.delayed(const Duration(milliseconds: 200));

    // Arrêt d'urgence, confirmé par le drone.
    final h = Stopwatch()..start();
    lien.arretUrgence();
    expect(lien.commander('arm'), isFalse);
    await attendre(() => etat('URGENCE'), 'arrêt d’urgence');
    printOnFailure('arrêt confirmé en ${h.elapsedMilliseconds} ms');
    expect(h.elapsedMilliseconds, lessThan(300));
    expect(lien.telemetrie!.moteurs, everyElement(0));
    lien.commander('arm');
    await Future<void>.delayed(const Duration(milliseconds: 300));
    expect(etat('URGENCE'), isTrue);
    lien.commander('reset');
    await attendre(() => etat('DESARME'), 'reset');

    // La calibration bloque le drone 2 s sans faire perdre la liaison.
    lien.journal.clear();
    lien.commander('cal');
    await attendre(() => lien.journal.any((m) => m.startsWith('Calibration OK')), 'calibration', ms: 6000);
    await Future<void>.delayed(const Duration(seconds: 3));
    expect(lien.journal, isNot(contains('Liaison perdue')));

    // Déconnexion : le drone est désarmé.
    lien.commander('arm');
    await attendre(() => etat('ARME'), 'second armement');
    lien.deconnecter();
    await lien.connecter(adresse: '127.0.0.1');
    await attendre(() => lien.connecte, 'reconnexion');
    expect(etat('DESARME'), isTrue);

    // Drone éteint : l'application le signale.
    sim.kill();
    await attendre(() => lien.liaison == Liaison.recherche, 'perte de liaison');
    expect(lien.telemetrie, isNull);
    expect(lien.commander('arm'), isFalse);
  }, skip: exe == null ? 'SIMULATEUR non défini' : false, timeout: const Timeout(Duration(seconds: 50)));
}
