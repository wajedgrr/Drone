import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

import 'drone_link.dart';
import 'elements.dart';
import 'horizon.dart';
import 'manette.dart';

/// Pilotage à deux manettes. Quitter cette page, par n'importe quel moyen, pose ou désarme le drone.
class PilotagePage extends StatefulWidget {
  const PilotagePage({super.key, required this.lien});

  final DroneLink lien;

  @override
  State<PilotagePage> createState() => _PilotagePageState();
}

class _PilotagePageState extends State<PilotagePage> {
  static final _bouton = ButtonStyle(
    minimumSize: const WidgetStatePropertyAll(Size.fromHeight(40)),
    maximumSize: const WidgetStatePropertyAll(Size.fromHeight(40)),
    padding: const WidgetStatePropertyAll(EdgeInsets.symmetric(horizontal: 12)),
  );

  bool _fermee = false;
  bool _tenue = false;

  DroneLink get lien => widget.lien;

  @override
  void initState() {
    super.initState();
    lien.addListener(_surveiller);
    SystemChrome.setPreferredOrientations([DeviceOrientation.landscapeLeft, DeviceOrientation.landscapeRight]);
    // Évite qu'un glissement près du bord déclenche le geste « retour ».
    SystemChrome.setEnabledSystemUIMode(SystemUiMode.immersiveSticky);
  }

  @override
  void dispose() {
    lien.removeListener(_surveiller);
    SystemChrome.setPreferredOrientations([]);
    SystemChrome.setEnabledSystemUIMode(SystemUiMode.edgeToEdge);
    super.dispose();
  }

  /// Drone désarmé, arrêté, perdu ou en atterrissage automatique : retour à l'écran principal, qui en donne la raison.
  void _surveiller() {
    final tenue = lien.telemetrie?.tenue ?? false;
    if (tenue != _tenue) setState(() => _tenue = tenue);
    if (_fermee || (lien.telemetrie?.arme ?? false)) return;
    _fermer();
  }

  void _fermer() {
    if (_fermee) return;
    _fermee = true;
    lien.arreterPilotage();
    Navigator.pop(context);
  }

  @override
  Widget build(BuildContext context) {
    final gauche = Manette(
      // La clé recentre la manette quand son rôle change.
      key: ValueKey(_tenue),
      nom: _tenue ? 'Manette gauche : monter, descendre et rotation' : 'Manette gauche : gaz et rotation',
      garderY: !_tenue,
      onChange: (x, y) => setState(() {
        if (_tenue) {
          lien.manetteMontee = y;
        } else {
          lien.gaz = y;
        }
        lien.manetteLacet = -x; // positif = rotation à gauche
      }),
    );
    final droite = Manette(
      nom: 'Manette droite : avancer, reculer, côtés',
      onChange: (x, y) {
        lien.manetteRoulis = x;
        lien.manetteTangage = y;
      },
    );
    return PopScope(
      canPop: false,
      onPopInvokedWithResult: (sorti, _) {
        if (!sorti) _fermer();
      },
      child: Scaffold(
        appBar: lien.demo ? const BandeauDemo() : null,
        body: SafeArea(
          child: Padding(
            padding: const EdgeInsets.fromLTRB(16, 8, 16, 0),
            child: OrientationBuilder(
              builder: (context, orientation) {
                final infos = ListenableBuilder(listenable: lien, builder: (context, _) => _infos(context));
                if (orientation == Orientation.landscape) {
                  return Row(
                    children: [
                      Expanded(flex: 3, child: Center(child: gauche)),
                      const SizedBox(width: 12),
                      Expanded(flex: 2, child: infos),
                      const SizedBox(width: 12),
                      Expanded(flex: 3, child: Center(child: droite)),
                    ],
                  );
                }
                return Column(
                  children: [
                    Expanded(child: infos),
                    Row(
                      children: [
                        Expanded(child: gauche),
                        const SizedBox(width: 16),
                        Expanded(child: droite),
                      ],
                    ),
                  ],
                );
              },
            ),
          ),
        ),
        bottomNavigationBar: ListenableBuilder(
          listenable: lien,
          builder: (context, _) => BarreArret(lien: lien, hauteur: 56),
        ),
      ),
    );
  }

  Widget _infos(BuildContext context) {
    final t = lien.telemetrie;
    if (t == null) return const SizedBox.shrink();
    final c = Theme.of(context).colorScheme;
    final basse = t.batterie == Batterie.faible || t.batterie == Batterie.vide;
    final texte = Theme.of(context).textTheme;
    return Column(
      children: [
        Expanded(child: Horizon(roulis: t.roulis, tangage: t.tangage)),
        const SizedBox(height: 8),
        Flexible(
          child: FittedBox(
            fit: BoxFit.scaleDown,
            child: Column(
              children: [
                Text(
                  _tenue ? 'Altitude tenue' : 'Gaz ${(lien.gaz * 100).round()} %',
                  style: texte.titleLarge,
                ),
                if (t.altitude != null) Text('${t.altitude!.toStringAsFixed(2)} m', style: texte.titleLarge),
                Text(
                  switch (t.batterie) {
                    Batterie.nonMesuree => 'Batterie non mesurée',
                    _ when basse => 'Batterie faible : ${t.tension.toStringAsFixed(2)} V',
                    _ => 'Batterie ${t.tension.toStringAsFixed(2)} V',
                  },
                  style: texte.bodyMedium?.copyWith(
                    color: basse ? c.error : null,
                    fontWeight: basse ? FontWeight.bold : null,
                  ),
                ),
              ],
            ),
          ),
        ),
        // Hors du bloc réduit : ces boutons gardent une taille facile à toucher.
        if (t.altitude != null && !_tenue)
          FilledButton.tonal(
            style: _bouton,
            onPressed: t.altitude! >= 0.2 && lien.gaz > 0 ? lien.tenirAltitude : null,
            child: const FittedBox(child: Text('Tenir l’altitude')),
          ),
        TextButton(
          style: _bouton,
          onPressed: _fermer,
          child: const FittedBox(child: Text('Quitter')),
        ),
      ],
    );
  }
}
