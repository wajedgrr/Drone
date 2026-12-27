import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:mini_drone/drone_link.dart';
import 'package:mini_drone/home_page.dart';

/// Liaison sans réseau, qui note les commandes.
class FauxLien extends DroneLink {
  final envoyees = <String>[];
  int arrets = 0;

  void simuler(String etat, {bool imu = true, bool calibre = true}) {
    liaison = Liaison.connectee;
    telemetrie = Telemetrie.lire('T $etat ${imu ? 1 : 0} ${calibre ? 1 : 0} 1.5 -2.0 3.0 0 10 0 0 3.90');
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
      final t = Telemetrie.lire('T ARME 1 0 1.5 -2.0 30.1 0 10 20 35 3.95')!;
      expect(t.arme, isTrue);
      expect(t.imuOk, isTrue);
      expect(t.calibre, isFalse);
      expect([t.roulis, t.tangage, t.lacet, t.batterie], [1.5, -2.0, 30.1, 3.95]);
      expect(t.moteurs, [0, 10, 20, 35]);
    });

    test('messages invalides refusés', () {
      for (final m in ['', 'T', 'T ARME 1 1 1 2 3', 'T VOL 1 1 1 2 3 0 0 0 0 3', 'T ARME 1 1 nan 2 3 0 0 0 0 3']) {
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

    testWidgets('mise en arrière-plan : liaison coupée', (tester) async {
      await ouvrir(tester);
      lien.simuler('ARME');
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.inactive);
      expect(lien.liaison, Liaison.arretee);
      tester.binding.handleAppLifecycleStateChanged(AppLifecycleState.resumed);
    });
  });
}
