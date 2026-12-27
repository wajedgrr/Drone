import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:mini_drone/drone_link.dart';
import 'package:mini_drone/home_page.dart';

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
