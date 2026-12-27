import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:mini_drone/drone_link.dart';
import 'package:mini_drone/home_page.dart';
import 'package:mini_drone/manette.dart';
import 'package:mini_drone/pilotage_page.dart';

/// Liaison sans réseau, qui note les commandes.
class FauxLien extends DroneLink {
  final envoyees = <String>[];
  int arrets = 0;

  void simuler(String etat, {bool imu = true, bool calibre = true, String batterie = '3.90 1'}) {
    liaison = Liaison.connectee;
    telemetrie = Telemetrie.lire('T $etat ${imu ? 1 : 0} ${calibre ? 1 : 0} 1.5 -2.0 3.0 0 10 0 0 $batterie');
    notifyListeners();
  }

  @override
  bool commander(String texte) {
    envoyees.add(texte);
    return true;
  }

  @override
  void arretUrgence() => arrets++;
}

void main() {
  group('Télémétrie', () {
    test('message valide', () {
      final t = Telemetrie.lire('T ARME 1 0 1.5 -2.0 30.1 0 10 20 35 3.95 2')!;
      expect(t.arme, isTrue);
      expect(t.imuOk, isTrue);
      expect(t.calibre, isFalse);
      expect([t.roulis, t.tangage, t.lacet, t.tension], [1.5, -2.0, 30.1, 3.95]);
      expect(t.batterie, Batterie.faible);
      expect(t.moteurs, [0, 10, 20, 35]);
    });

    test('firmware V0.4 : batterie non mesurée', () {
      expect(Telemetrie.lire('T ARME 1 1 0 0 0 0 0 0 0 3.95')!.batterie, Batterie.nonMesuree);
    });

    test('altitude et tenue', () {
      Telemetrie t(String fin) => Telemetrie.lire('T ARME 1 1 0 0 0 0 0 0 0 3.95 1$fin')!;
      expect([t('').altitude, t('').tenue], [null, false]);
      expect([t(' 123 1').altitude, t(' 123 1').tenue], [1.23, true]);
      expect(t(' -1 0').altitude, isNull);
      expect(t(' -2 0').altitude, 0);
      expect(Telemetrie.lire('T ARME 1 1 0 0 0 0 0 0 0 3.95 1 12'), isNull);
      expect(Telemetrie.lire('T ARME 1 1 0 0 0 0 0 0 0 3.95 1 x 0'), isNull);
    });

    test('messages invalides refusés', () {
      for (final m in [
        'T ARME 1 1 1 2 3 0 0 0 0 3 4',
        'T ARME 1 1 1 2 3 0 0 0 0 3 x',
        '', 'T', 'T ARME 1 1 1 2 3', 'T VOL 1 1 1 2 3 0 0 0 0 3', 'T ARME 1 1 nan 2 3 0 0 0 0 3']) {
        expect(Telemetrie.lire(m), isNull, reason: m);
      }
    });
  });

  group('Écran', () {
    late FauxLien lien;
    setUp(() => lien = FauxLien());

    Future<void> ouvrir(WidgetTester tester, {Size taille = const Size(360, 640), double texte = 1}) async {
      tester.view.physicalSize = taille;
      tester.view.devicePixelRatio = 1;
      addTearDown(tester.view.reset);
      await tester.pumpWidget(
        MaterialApp(
          home: MediaQuery(
            data: MediaQueryData(size: taille, textScaler: TextScaler.linear(texte)),
            child: HomePage(lien: lien),
          ),
        ),
      );
    }

    testWidgets('sans liaison : aucune commande', (tester) async {
      await ouvrir(tester);
      expect(find.text('Se connecter'), findsOneWidget);
      expect(find.text('Armer'), findsNothing);
    });

    testWidgets('armer demande confirmation', (tester) async {
      await ouvrir(tester);
      lien.simuler('DESARME');
      await tester.pump();
      await tester.scrollUntilVisible(find.text('Armer'), 100);
      await tester.tap(find.text('Armer'));
      await tester.pumpAndSettle();
      expect(lien.envoyees, isEmpty);
      await tester.tap(find.text('Annuler'));
      await tester.pumpAndSettle();
      expect(lien.envoyees, isEmpty);
      await tester.tap(find.text('Armer'));
      await tester.pumpAndSettle();
      await tester.tap(find.text('Hélices retirées, armer'));
      await tester.pumpAndSettle();
      expect(lien.envoyees, ['arm']);
    });

    testWidgets('armement impossible sans calibration ou capteur', (tester) async {
      await ouvrir(tester);
      for (final (imu, cal) in [(true, false), (false, true)]) {
        lien.simuler('DESARME', imu: imu, calibre: cal);
        await tester.pump();
        await tester.scrollUntilVisible(find.text('Armer'), 100);
        await tester.tap(find.text('Armer'));
        await tester.pumpAndSettle();
        expect(find.byType(AlertDialog), findsNothing);
      }
    });

    testWidgets('alertes de batterie', (tester) async {
      await ouvrir(tester, taille: const Size(400, 1600));
      final alerte = find.byIcon(Icons.battery_alert);
      Future<void> tension(String b) async {
        lien.simuler('DESARME', batterie: b);
        await tester.pump();
      }

      await tension('3.90 1');
      expect(alerte, findsNothing);
      await tension('0.00 0');
      expect(alerte, findsNothing);
      expect(find.text('Non mesurée'), findsOneWidget);
      await tension('3.45 2');
      expect(find.textContaining('Batterie faible'), findsOneWidget);
      await tension('3.10 3');
      expect(find.textContaining('Batterie vide'), findsOneWidget);
      await tester.tap(find.text('Armer'));
      await tester.pumpAndSettle();
      expect(find.byType(AlertDialog), findsNothing);
    });

    testWidgets('atterrissage automatique affiché, arrêt disponible', (tester) async {
      await ouvrir(tester, taille: const Size(400, 1600));
      lien.simuler('ATTERRIT', batterie: '3.10 3');
      await tester.pump();
      expect(find.text('Atterrissage automatique'), findsOneWidget);
      expect(find.text('Batterie vide : atterrissage en cours.'), findsOneWidget);
      expect(find.text('Armer'), findsNothing);
      expect(find.text('Désarmer'), findsNothing);
      final g = await tester.startGesture(tester.getCenter(find.text('ARRÊT D’URGENCE')));
      expect(lien.arrets, greaterThan(0));
      await g.up();
    });

    for (final cause in ['quitter', 'batterie', 'arrêt']) {
      testWidgets('démo : atterrissage ($cause)', (tester) async {
        final demo = DroneLink()..demarrerDemo();
        addTearDown(demo.dispose);
        Future<void> passer(int ms) async {
          for (var i = 0; i < ms; i += 50) {
            await tester.pump(const Duration(milliseconds: 50));
          }
        }

        demo.commander('arm');
        demo.demarrerPilotage();
        await passer(200);
        demo.gaz = 0.8;
        await passer(2500);
        if (cause == 'batterie') {
          for (var i = 0; i < 200 && !demo.telemetrie!.atterrit; i++) {
            await passer(1000);
          }
          expect(demo.telemetrie!.batterie, Batterie.vide);
        } else {
          demo.arreterPilotage();
          await passer(200);
        }
        expect(demo.telemetrie!.atterrit, isTrue);
        expect(demo.telemetrie!.moteurs, everyElement(greaterThan(0)));
        demo.commander('m1 10');
        await passer(200);
        expect(demo.telemetrie!.atterrit, isTrue);
        if (cause == 'arrêt') {
          demo.arretUrgence();
          await passer(100);
          expect(demo.telemetrie!.urgence, isTrue);
        } else {
          await passer(7000);
          expect(demo.telemetrie!.etat, 'DESARME');
          expect(demo.journal.any((m) => m.contains('atterri')), isTrue);
        }
        expect(demo.telemetrie!.moteurs, everyElement(0));
        demo.deconnecter();
      });
    }

    testWidgets('démo : la batterie se vide et coupe les moteurs', (tester) async {
      final demo = DroneLink()..demarrerDemo();
      demo.commander('arm');
      var faible = false;
      for (var i = 0; i < 1500 && demo.telemetrie!.batterie != Batterie.vide; i++) {
        if (i % 50 == 0) demo.commander('stab 15');
        await tester.pump(const Duration(milliseconds: 100));
        faible = faible || demo.telemetrie!.batterie == Batterie.faible;
      }
      expect(faible, isTrue);
      expect(demo.telemetrie!.batterie, Batterie.vide);
      expect(demo.telemetrie!.arme, isFalse);
      expect(demo.telemetrie!.moteurs, everyElement(0));
      demo.commander('arm');
      await tester.pump(const Duration(milliseconds: 200));
      expect(demo.telemetrie!.arme, isFalse);
      demo.demarrerDemo(); // relancer la démo remet la batterie à neuf
      expect(demo.telemetrie!.batterie, Batterie.ok);
      demo.dispose();
    });

    testWidgets('arrêt dès le contact du doigt, dans tous les états', (tester) async {
      await ouvrir(tester);
      for (final etat in ['DESARME', 'ARME', 'URGENCE']) {
        lien.simuler(etat);
        await tester.pump();
        final avant = lien.arrets;
        final doigt = await tester.startGesture(tester.getCenter(find.text('ARRÊT D’URGENCE')));
        expect(lien.arrets, avant + 1, reason: etat);
        await doigt.up();
      }
    });

    testWidgets('commandes moteur et stabilisation', (tester) async {
      await ouvrir(tester, taille: const Size(400, 1600));
      lien.simuler('ARME');
      await tester.pump();
      await tester.tap(find.widgetWithText(OutlinedButton, 'M3 arrière D'));
      await tester.tap(find.text('Lancer la stabilisation'));
      await tester.tap(find.text('Désarmer'));
      expect(lien.envoyees, ['m3 10', 'stab 15', 'desarm']);
    });

    testWidgets('pas de débordement sur petit écran avec grand texte', (tester) async {
      for (final etat in ['DESARME', 'ARME', 'URGENCE']) {
        await ouvrir(tester, taille: const Size(320, 568), texte: 1.6);
        lien.simuler(etat);
        await tester.pump();
        await tester.drag(find.byType(ListView), const Offset(0, -600));
        await tester.pump();
        expect(tester.takeException(), isNull, reason: etat);
      }
    });

    testWidgets('mode démo : parcours complet', (tester) async {
      final vrai = DroneLink();
      tester.view.physicalSize = const Size(400, 1600);
      tester.view.devicePixelRatio = 1;
      addTearDown(tester.view.reset);
      await tester.pumpWidget(MaterialApp(home: HomePage(lien: vrai)));
      final bandeau = find.textContaining('aucun drone réel');
      Future<void> passer(int ms) async {
        for (var i = 0; i < ms; i += 100) {
          await tester.pump(const Duration(milliseconds: 100));
        }
      }

      expect(bandeau, findsNothing);
      await tester.tap(find.text('Essayer sans drone'));
      await passer(200);
      expect(bandeau, findsOneWidget);
      expect(find.text('Prêt, désarmé'), findsOneWidget);

      Future<void> armer() async {
        await tester.tap(find.text('Armer'));
        await passer(500);
        await tester.tap(find.text('Hélices retirées, armer'));
        await passer(500);
        expect(vrai.telemetrie!.arme, isTrue);
      }

      await armer();
      await tester.tap(find.widgetWithText(OutlinedButton, 'M2 avant D'));
      await passer(200);
      expect(vrai.telemetrie!.moteurs, [0, 10, 0, 0]);
      await passer(2200);
      expect(vrai.telemetrie!.moteurs, [0, 0, 0, 0]);

      await tester.tap(find.text('Lancer la stabilisation'));
      for (var i = 0; i < 70; i++) {
        await passer(100);
        final t = vrai.telemetrie!;
        expect(t.moteurs.every((p) => p >= 0 && p <= 35), isTrue);
        // Côté droit bas : M2 + M3 poussent plus que M1 + M4.
        if (t.roulis > 2) expect(t.moteurs[1] + t.moteurs[2], greaterThan(t.moteurs[0] + t.moteurs[3]));
        if (t.roulis < -2) expect(t.moteurs[1] + t.moteurs[2], lessThan(t.moteurs[0] + t.moteurs[3]));
      }
      await tester.tap(find.text('ARRÊT D’URGENCE'));
      await passer(200);
      expect(vrai.telemetrie!.urgence, isTrue);
      expect(vrai.telemetrie!.moteurs, [0, 0, 0, 0]);
      expect(vrai.arretEnAttente, isFalse);
      await tester.tap(find.text('Lever l’arrêt d’urgence'));
      await passer(200);

      await armer();
      await passer(10500);
      expect(vrai.telemetrie!.arme, isFalse); // désarmement automatique

      await tester.tap(find.textContaining('Calibrer'));
      await passer(300);
      expect(find.text('Non calibré'), findsOneWidget);
      await passer(2200);
      expect(find.text('Prêt, désarmé'), findsOneWidget);

      await tester.tap(find.text('Quitter'));
      await passer(200);
      expect(vrai.liaison, Liaison.arretee);
      expect(vrai.journal, isEmpty);
      expect(bandeau, findsNothing);
    });

    testWidgets('manettes : gaz conservés, le reste revient au centre', (tester) async {
      final demo = DroneLink();
      addTearDown(demo.dispose);
      tester.view.physicalSize = const Size(640, 360);
      tester.view.devicePixelRatio = 1;
      addTearDown(tester.view.reset);
      Future<void> passer(int ms) async {
        for (var i = 0; i < ms; i += 50) {
          await tester.pump(const Duration(milliseconds: 50));
        }
      }

      await tester.pumpWidget(MaterialApp(home: HomePage(lien: demo)));
      demo.demarrerDemo();
      demo.commander('arm');
      await passer(300);
      final ouvrirManettes = find.text('Ouvrir les manettes');
      Future<void> entrer() async {
        await tester.scrollUntilVisible(ouvrirManettes, 200, scrollable: find.byType(Scrollable).first);
        await tester.ensureVisible(ouvrirManettes);
        await tester.pump();
        await tester.tap(ouvrirManettes);
        await passer(600);
        expect(demo.pilotage, isTrue);
        expect(find.byType(Manette), findsNWidgets(2));
      }

      await entrer();
      expect(find.textContaining('aucun drone réel'), findsOneWidget);
      expect(find.text('ARRÊT D’URGENCE'), findsOneWidget);
      expect(demo.telemetrie!.moteurs, everyElement(0));

      final centreG = tester.getCenter(find.byType(Manette).first);
      final centreD = tester.getCenter(find.byType(Manette).last);
      expect(tester.getSize(find.byType(Manette).first).width, greaterThan(150));

      // Poser le doigt n'importe où ne donne pas de gaz.
      final g = await tester.startGesture(centreG, pointer: 1);
      await passer(100);
      expect(demo.gaz, 0);
      await g.moveBy(const Offset(0, -80));
      // Deux doigts en même temps.
      final d = await tester.startGesture(centreD, pointer: 2);
      await d.moveBy(const Offset(200, 0));
      await passer(2000);
      expect(demo.gaz, greaterThan(0.5));
      expect(demo.manetteLacet, 0);
      expect(demo.manetteRoulis, closeTo(1, 0.01));
      expect(demo.telemetrie!.roulis, closeTo(10, 1)); // à droite = roulis positif
      expect(demo.telemetrie!.moteurs, everyElement(inExclusiveRange(0, 36)));

      await d.moveBy(const Offset(-200, -200));
      expect(demo.manetteTangage, greaterThan(0.9)); // vers le haut = avancer
      await d.up();
      expect([demo.manetteRoulis, demo.manetteTangage], [0, 0]);
      await g.moveBy(const Offset(-200, 0));
      expect(demo.manetteLacet, closeTo(1, 0.01)); // vers la gauche = rotation à gauche
      await g.up();
      expect(demo.manetteLacet, 0);
      expect(demo.gaz, greaterThan(0.5));
      await passer(1500);
      expect(demo.telemetrie!.roulis.abs(), lessThan(1));

      // Arrêt d'urgence : retour à l'écran principal.
      final arret = await tester.startGesture(tester.getCenter(find.text('ARRÊT D’URGENCE')), pointer: 3);
      await passer(100);
      expect(demo.telemetrie!.urgence, isTrue);
      expect(demo.pilotage, isFalse);
      await arret.up();
      await passer(600);
      expect(find.byType(Manette), findsNothing);
      expect(find.text('Arrêt d’urgence actif'), findsOneWidget);

      // Bouton retour du téléphone : désarmement.
      demo.commander('reset');
      demo.commander('arm');
      await passer(300);
      await entrer();
      await tester.binding.handlePopRoute();
      await passer(600);
      expect(find.byType(Manette), findsNothing);
      expect(demo.telemetrie!.etat, 'DESARME');

      // Gaz à zéro pendant 10 s : le drone se désarme et la page se ferme.
      demo.commander('arm');
      await passer(300);
      await entrer();
      await passer(11000);
      expect(demo.telemetrie!.arme, isFalse);
      expect(find.byType(Manette), findsNothing);
      demo.deconnecter();
      await tester.pump();
    });

    testWidgets('démo : tenir l’altitude', (tester) async {
      final demo = DroneLink()..demarrerDemo();
      addTearDown(demo.dispose);
      tester.view.physicalSize = const Size(640, 360);
      tester.view.devicePixelRatio = 1;
      addTearDown(tester.view.reset);
      Future<void> passer(int ms) async {
        for (var i = 0; i < ms; i += 50) {
          await tester.pump(const Duration(milliseconds: 50));
        }
      }

      demo.commander('arm');
      demo.demarrerPilotage();
      await tester.pumpWidget(MaterialApp(home: PilotagePage(lien: demo)));
      await passer(200);
      final bouton = find.text('Tenir l’altitude');
      await tester.tap(bouton); // au sol : bouton inactif
      await passer(200);
      expect(demo.telemetrie!.tenue, isFalse);

      final gauche = find.byType(Manette).first;
      final g = await tester.startGesture(tester.getCenter(gauche));
      await g.moveBy(const Offset(0, -110));
      await passer(4000);
      expect(demo.telemetrie!.altitude, greaterThan(0.5));
      expect(tester.getRect(find.byType(FilledButton).first).height, greaterThan(36)); // facile à toucher
      await tester.tap(bouton, pointer: 7);
      await passer(300);
      expect(demo.telemetrie!.tenue, isTrue);
      expect(find.text('Altitude tenue'), findsOneWidget);
      expect(bouton, findsNothing);
      await g.moveBy(const Offset(0, -40));
      expect(demo.manetteMontee, 0);
      await g.up(); // doigt resté posé pendant le changement de rôle
      await passer(3000);
      final h = demo.telemetrie!.altitude!;
      await passer(11000); // sans toucher aux manettes : ni dérive ni désarmement
      expect(demo.telemetrie!.altitude, closeTo(h, 0.03));

      final d = await tester.startGesture(tester.getCenter(gauche));
      await d.moveBy(const Offset(0, 200));
      await passer(1000);
      expect(demo.manetteMontee, closeTo(-1, 0.01));
      await d.up();
      expect(demo.manetteMontee, 0);
      await passer(2000);
      expect(demo.telemetrie!.altitude, closeTo(h - 0.5, 0.12));

      demo.arreterPilotage();
      await passer(300);
      expect(demo.telemetrie!.atterrit, isTrue);
      await passer(8000);
      expect(demo.telemetrie!.etat, 'DESARME');
      expect(demo.telemetrie!.altitude, 0);
      demo.deconnecter();
      await tester.pumpWidget(const SizedBox());
    });

    for (final taille in const [Size(568, 320), Size(320, 568), Size(900, 400)]) {
      testWidgets('manettes en ${taille.width.round()} x ${taille.height.round()}, grand texte', (tester) async {
        lien.demarrerDemo();
        tester.view.physicalSize = taille;
        tester.view.devicePixelRatio = 1;
        addTearDown(tester.view.reset);
        await tester.pumpWidget(
          MaterialApp(
            home: MediaQuery(
              data: MediaQueryData(size: taille, textScaler: const TextScaler.linear(1.6)),
              child: PilotagePage(lien: lien),
            ),
          ),
        );
        expect(tester.takeException(), isNull);
        expect(tester.getSize(find.byType(Manette).first).width, greaterThan(120));
        await tester.pumpWidget(const SizedBox());
        lien.deconnecter();
      });
    }

    testWidgets('démo sur petit écran avec grand texte', (tester) async {
      lien.demarrerDemo();
      await ouvrir(tester, taille: const Size(320, 568), texte: 1.6);
      expect(tester.takeException(), isNull);
      lien.deconnecter();
      await tester.pump();
    });

    testWidgets('mise en arrière-plan : liaison coupée', (tester) async {
      await ouvrir(tester);
      lien.simuler('ARME');
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.inactive);
      expect(lien.liaison, Liaison.arretee);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.resumed);
    });
  });
}
