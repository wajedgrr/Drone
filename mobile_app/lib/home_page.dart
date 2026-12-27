import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

import 'drone_link.dart';
import 'elements.dart';
import 'horizon.dart';
import 'pilotage_page.dart';

class HomePage extends StatefulWidget {
  const HomePage({super.key, required this.lien});

  final DroneLink lien;

  @override
  State<HomePage> createState() => _HomePageState();
}

class _HomePageState extends State<HomePage> with WidgetsBindingObserver {
  static const _reseau = MethodChannel('mini_drone/reseau');
  static const _nomsMoteurs = ['M1 avant G', 'M2 avant D', 'M3 arrière D', 'M4 arrière G'];

  final _adresse = TextEditingController(text: DroneLink.adresseParDefaut);
  final _defilement = ScrollController();
  double _puissance = 10;
  double _gaz = 15;

  DroneLink get lien => widget.lien;

  @override
  void initState() {
    super.initState();
    WidgetsBinding.instance.addObserver(this);
  }

  @override
  void dispose() {
    WidgetsBinding.instance.removeObserver(this);
    _adresse.dispose();
    _defilement.dispose();
    super.dispose();
  }

  @override
  void didChangeAppLifecycleState(AppLifecycleState state) {
    // Le bouton d'arrêt n'est plus accessible : on coupe la liaison, ce qui désarme le drone.
    if (state != AppLifecycleState.resumed && lien.liaison != Liaison.arretee && !lien.demo) {
      lien.deconnecter();
    }
  }

  Future<void> _connecter() async {
    FocusScope.of(context).unfocus();
    try {
      // Android : passer par le Wi-Fi du drone même s'il n'a pas d'accès à Internet.
      await _reseau.invokeMethod<bool>('utiliserWifi');
    } on PlatformException {
      // On essaie quand même avec le réseau par défaut.
    } on MissingPluginException {
      // iOS et tests : rien à faire.
    }
    if (mounted) await lien.connecter(adresse: _adresse.text);
  }

  Future<void> _armer() async {
    final ok = await showDialog<bool>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('Les hélices sont-elles retirées ?'),
        content: const Text('Les moteurs pourront tourner. Ce firmware est réservé aux essais sans hélices.'),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context, false), child: const Text('Annuler')),
          FilledButton(
            onPressed: () => Navigator.pop(context, true),
            child: const Text('Hélices retirées, armer'),
          ),
        ],
      ),
    );
    if (ok == true) lien.commander('arm');
  }

  Future<void> _piloter() async {
    if (!lien.demarrerPilotage()) return;
    await Navigator.push(context, MaterialPageRoute<void>(builder: (_) => PilotagePage(lien: lien)));
    // L'état du drone, en haut de page, explique pourquoi le pilotage s'est arrêté.
    if (_defilement.hasClients) _defilement.jumpTo(0);
  }

  @override
  Widget build(BuildContext context) {
    return ListenableBuilder(
      listenable: lien,
      builder: (context, _) {
        final t = lien.telemetrie;
        return Scaffold(
          appBar: AppBar(
            title: const Text('Mini Drone Wajed'),
            actions: [
              if (lien.liaison != Liaison.arretee)
                TextButton(onPressed: lien.deconnecter, child: Text(lien.demo ? 'Quitter' : 'Déconnecter')),
            ],
            bottom: lien.demo ? const BandeauDemo() : null,
          ),
          body: ListView(
            controller: _defilement,
            padding: const EdgeInsets.fromLTRB(16, 8, 16, 24),
            children: [
              _etat(context, t),
              if (t != null && (t.batterie == Batterie.faible || t.batterie == Batterie.vide))
                _alerteBatterie(context, t),
              if (lien.liaison != Liaison.connectee) _connexion(context),
              if (t != null) ...[
                const SizedBox(height: 16),
                _attitude(context, t),
                const SizedBox(height: 24),
                _commandes(context, t),
              ],
              if (lien.journal.isNotEmpty) ...[
                const SizedBox(height: 24),
                Text('Messages', style: Theme.of(context).textTheme.titleMedium),
                const SizedBox(height: 4),
                for (final m in lien.journal.take(12))
                  Padding(padding: const EdgeInsets.symmetric(vertical: 2), child: Text(m)),
              ],
            ],
          ),
          bottomNavigationBar: lien.liaison == Liaison.arretee ? null : BarreArret(lien: lien),
        );
      },
    );
  }

  Widget _etat(BuildContext context, Telemetrie? t) {
    final c = Theme.of(context).colorScheme;
    final (String texte, IconData icone, Color fond, Color encre) = switch (lien.liaison) {
      Liaison.arretee => ('Non connecté', Icons.wifi_off, c.surfaceContainerHighest, c.onSurface),
      Liaison.recherche => ('Recherche du drone…', Icons.wifi_find, c.surfaceContainerHighest, c.onSurface),
      Liaison.connectee when t!.urgence =>
        ('Arrêt d’urgence actif', Icons.dangerous, c.errorContainer, c.onErrorContainer),
      Liaison.connectee when t!.atterrit =>
        ('Atterrissage automatique', Icons.flight_land, c.tertiaryContainer, c.onTertiaryContainer),
      Liaison.connectee when t!.arme =>
        ('Armé : les moteurs peuvent tourner', Icons.warning_amber, c.tertiaryContainer, c.onTertiaryContainer),
      Liaison.connectee when !t!.imuOk =>
        ('Capteur en erreur : vérifiez le câblage', Icons.sensors_off, c.errorContainer, c.onErrorContainer),
      Liaison.connectee when !t!.calibre =>
        ('Non calibré', Icons.tune, c.secondaryContainer, c.onSecondaryContainer),
      _ => ('Prêt, désarmé', Icons.check_circle, c.primaryContainer, c.onPrimaryContainer),
    };
    return Container(
      padding: const EdgeInsets.all(16),
      decoration: BoxDecoration(color: fond, borderRadius: BorderRadius.circular(12)),
      child: Row(
        children: [
          Icon(icone, color: encre),
          const SizedBox(width: 12),
          Expanded(
            child: Text(texte, style: Theme.of(context).textTheme.titleMedium?.copyWith(color: encre)),
          ),
        ],
      ),
    );
  }

  Widget _alerteBatterie(BuildContext context, Telemetrie t) {
    final c = Theme.of(context).colorScheme;
    final vide = t.batterie == Batterie.vide;
    return Container(
      margin: const EdgeInsets.only(top: 8),
      padding: const EdgeInsets.all(16),
      decoration: BoxDecoration(
        color: vide ? c.error : c.errorContainer,
        borderRadius: BorderRadius.circular(12),
      ),
      child: Row(
        children: [
          Icon(Icons.battery_alert, color: vide ? c.onError : c.onErrorContainer),
          const SizedBox(width: 12),
          Expanded(
            child: Text(
              vide && t.atterrit
                  ? 'Batterie vide : atterrissage en cours.'
                  : vide
                  ? 'Batterie vide : moteurs coupés. Rechargez-la.' : 'Batterie faible : rechargez-la bientôt.',
              style: TextStyle(color: vide ? c.onError : c.onErrorContainer),
            ),
          ),
        ],
      ),
    );
  }

  Widget _connexion(BuildContext context) {
    return Padding(
      padding: const EdgeInsets.only(top: 16),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.stretch,
        children: [
          const Text(
            '1. Allumez le drone.\n'
            '2. Dans les réglages Wi-Fi du téléphone, choisissez « MiniDrone ». '
            'Le mot de passe s’affiche par USB au démarrage du drone.\n'
            '3. Revenez ici et connectez-vous.',
          ),
          const SizedBox(height: 16),
          TextField(
            controller: _adresse,
            keyboardType: const TextInputType.numberWithOptions(decimal: true),
            decoration: const InputDecoration(labelText: 'Adresse du drone', border: OutlineInputBorder()),
          ),
          const SizedBox(height: 12),
          FilledButton(
            onPressed: lien.liaison == Liaison.arretee ? _connecter : null,
            child: const Text('Se connecter'),
          ),
          if (lien.liaison == Liaison.arretee) ...[
            const SizedBox(height: 8),
            OutlinedButton(onPressed: lien.demarrerDemo, child: const Text('Essayer sans drone')),
          ],
        ],
      ),
    );
  }

  Widget _attitude(BuildContext context, Telemetrie t) {
    return Column(
      children: [
        SizedBox(height: 180, child: Horizon(roulis: t.roulis, tangage: t.tangage)),
        const SizedBox(height: 12),
        Wrap(
          alignment: WrapAlignment.center,
          spacing: 24,
          runSpacing: 8,
          children: [
            _Mesure('Roulis', '${t.roulis.toStringAsFixed(1)}°'),
            _Mesure('Tangage', '${t.tangage.toStringAsFixed(1)}°'),
            _Mesure('Lacet', '${t.lacet.toStringAsFixed(1)}°'),
            if (t.altitude != null) _Mesure('Altitude', '${t.altitude!.toStringAsFixed(2)} m'),
            _Mesure('Batterie', t.batterie == Batterie.nonMesuree ? 'Non mesurée' : '${t.tension.toStringAsFixed(2)} V'),
          ],
        ),
        const SizedBox(height: 16),
        for (var i = 0; i < 4; i++)
          Padding(
            padding: const EdgeInsets.symmetric(vertical: 4),
            child: Row(
              children: [
                SizedBox(width: 112, child: Text(_nomsMoteurs[i])),
                Expanded(child: LinearProgressIndicator(value: (t.moteurs[i] / 100).clamp(0, 1), minHeight: 8)),
                SizedBox(
                  width: 56,
                  child: Text('${t.moteurs[i].toStringAsFixed(0)} %', textAlign: TextAlign.end),
                ),
              ],
            ),
          ),
      ],
    );
  }

  Widget _commandes(BuildContext context, Telemetrie t) {
    final titre = Theme.of(context).textTheme.titleMedium;
    final libre = !lien.arretEnAttente;
    if (t.urgence) {
      return FilledButton.tonal(
        onPressed: () => lien.commander('reset'),
        child: const Text('Lever l’arrêt d’urgence'),
      );
    }
    if (t.atterrit) {
      return const Text(
        'Le drone descend seul, puis coupera ses moteurs. Les manettes ne répondent plus. '
        'L’arrêt d’urgence coupe tout immédiatement : le drone tomberait.',
      );
    }
    if (!t.arme) {
      return Column(
        crossAxisAlignment: CrossAxisAlignment.stretch,
        children: [
          FilledButton(
            onPressed: libre && t.imuOk && t.calibre && t.batterie != Batterie.vide ? _armer : null,
            child: const Text('Armer'),
          ),
          const SizedBox(height: 8),
          OutlinedButton(
            onPressed: libre ? () => lien.commander('cal') : null,
            child: const Text('Calibrer (drone immobile, 2 s)'),
          ),
        ],
      );
    }
    return Column(
      crossAxisAlignment: CrossAxisAlignment.stretch,
      children: [
        FilledButton.tonal(
          onPressed: libre ? () => lien.commander('desarm') : null,
          child: const Text('Désarmer'),
        ),
        const SizedBox(height: 4),
        const Text('Désarmement automatique après 10 s sans commande.'),
        const SizedBox(height: 24),
        Text('Pilotage aux manettes (gaz bridés)', style: titre),
        const SizedBox(height: 8),
        OutlinedButton(onPressed: libre ? _piloter : null, child: const Text('Ouvrir les manettes')),
        const SizedBox(height: 24),
        Text('Essai d’un moteur : ${_puissance.round()} % pendant 2 s', style: titre),
        Slider(
          value: _puissance,
          min: 5,
          max: 20,
          divisions: 15,
          label: '${_puissance.round()} %',
          onChanged: (v) => setState(() => _puissance = v),
        ),
        Wrap(
          spacing: 8,
          runSpacing: 8,
          children: [
            for (var i = 0; i < 4; i++)
              OutlinedButton(
                onPressed: libre ? () => lien.commander('m${i + 1} ${_puissance.round()}') : null,
                child: Text(_nomsMoteurs[i]),
              ),
          ],
        ),
        const SizedBox(height: 24),
        Text('Stabilisation : ${_gaz.round()} % de gaz pendant 8 s', style: titre),
        Slider(
          value: _gaz,
          min: 5,
          max: 25,
          divisions: 20,
          label: '${_gaz.round()} %',
          onChanged: (v) => setState(() => _gaz = v),
        ),
        OutlinedButton(
          onPressed: libre ? () => lien.commander('stab ${_gaz.round()}') : null,
          child: const Text('Lancer la stabilisation'),
        ),
      ],
    );
  }
}

class _Mesure extends StatelessWidget {
  const _Mesure(this.nom, this.valeur);

  final String nom;
  final String valeur;

  @override
  Widget build(BuildContext context) {
    final texte = Theme.of(context).textTheme;
    return Column(
      children: [
        Text(nom, style: texte.bodySmall),
        Text(valeur, style: texte.titleLarge?.copyWith(fontFeatures: const [FontFeature.tabularFigures()])),
      ],
    );
  }
}
