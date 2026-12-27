import 'dart:async';
import 'dart:convert';
import 'dart:io';

import 'package:flutter/foundation.dart';

import 'drone_demo.dart';

/// État de la batterie, dans l'ordre des numéros envoyés par le firmware.
enum Batterie { nonMesuree, ok, faible, vide }

/// Mesures envoyées par le drone dix fois par seconde.
class Telemetrie {
  const Telemetrie({
    required this.etat,
    required this.imuOk,
    required this.calibre,
    required this.roulis,
    required this.tangage,
    required this.lacet,
    required this.moteurs,
    required this.tension,
    required this.batterie,
    this.altitude,
    this.tenue = false,
  });

  final String etat; // DESARME, ARME, ATTERRIT ou URGENCE
  final bool imuOk;
  final bool calibre;
  final double roulis;
  final double tangage;
  final double lacet;
  final List<double> moteurs; // %
  final double tension; // V
  final Batterie batterie;
  final double? altitude; // m, null sans capteur ou sans mesure
  final bool tenue; // le drone règle lui-même ses gaz pour garder l'altitude

  bool get arme => etat == 'ARME';
  bool get urgence => etat == 'URGENCE';

  /// Descente automatique : les moteurs tournent, les manettes ne répondent plus.
  bool get atterrit => etat == 'ATTERRIT';

  /// Lit "T etat imu calibre roulis tangage lacet m1 m2 m3 m4 volts batterie altitude tenue".
  /// Les anciens firmwares n'envoient pas les derniers champs : batterie depuis V0.5, altitude (cm) depuis V0.8.
  /// Renvoie null si le message est incomplet ou illisible.
  static Telemetrie? lire(String message) {
    final p = message.split(' ');
    if (!const [12, 13, 15].contains(p.length) || p[0] != 'T') return null;
    final numero = p.length >= 13 ? int.tryParse(p[12]) : 0;
    if (numero == null || numero < 0 || numero >= Batterie.values.length) return null;
    final cm = p.length == 15 ? int.tryParse(p[13]) : -1;
    if (cm == null) return null;
    if (!const ['DESARME', 'ARME', 'ATTERRIT', 'URGENCE'].contains(p[1])) return null;
    final n = <double>[];
    for (final texte in p.sublist(4, 12)) {
      final v = double.tryParse(texte);
      if (v == null || !v.isFinite) return null;
      n.add(v);
    }
    return Telemetrie(
      etat: p[1],
      imuOk: p[2] == '1',
      calibre: p[3] == '1',
      roulis: n[0],
      tangage: n[1],
      lacet: n[2],
      moteurs: n.sublist(3, 7),
      tension: n[7],
      batterie: Batterie.values[numero],
      // -1 = inconnue ; posé, le bruit du capteur peut donner un ou deux centimètres sous zéro.
      altitude: cm == -1 ? null : cm.clamp(0, 10000) / 100,
      tenue: p.length == 15 && p[14] == '1',
    );
  }
}

enum Liaison { arretee, recherche, connectee }

class _Commande {
  _Commande(this.numero, this.texte);
  final int numero;
  final String texte;
  int essais = 0;
}

/// Liaison UDP avec le drone.
///
/// Envoie un signal de présence toutes les 100 ms : s'il s'arrête, le drone se désarme seul.
class DroneLink extends ChangeNotifier {
  static const adresseParDefaut = '192.168.4.1';
  static const portParDefaut = 4210;
  static const _periode = Duration(milliseconds: 100);
  static const _periodeManettes = Duration(milliseconds: 50);
  static const _delaiPerte = Duration(milliseconds: 1500);
  static const _essaisMax = 10;

  RawDatagramSocket? _prise;
  DroneDemo? _demo;
  InternetAddress? _adresse;
  int _port = portParDefaut;
  Timer? _minuterie;
  final _horloge = Stopwatch()..start();
  Duration _derniereReception = Duration.zero;
  int _numero = DateTime.now().millisecondsSinceEpoch % 1000000000;
  final List<_Commande> _file = [];
  bool _arretDemande = false;
  int _session = 0;
  Timer? _minuterieManettes;
  int _numeroManettes = 0;

  /// Positions des manettes. Gaz de 0 à 1, le reste de -1 à 1 : positif = droite, avant, gauche.
  /// [manetteMontee] (haut positif) remplace les gaz quand le drone tient son altitude.
  double gaz = 0, manetteMontee = 0, manetteRoulis = 0, manetteTangage = 0, manetteLacet = 0;

  Liaison liaison = Liaison.arretee;
  Telemetrie? telemetrie;
  final List<String> journal = [];

  bool get connecte => liaison == Liaison.connectee;

  /// Vrai quand l'application parle au drone fictif : rien n'est envoyé sur le réseau.
  bool get demo => _demo != null;

  /// Vrai tant que le drone n'a pas confirmé l'arrêt d'urgence.
  bool get arretEnAttente => _arretDemande;

  Future<void> connecter({String adresse = adresseParDefaut, int port = portParDefaut}) async {
    deconnecter();
    final session = ++_session;
    final ip = InternetAddress.tryParse(adresse.trim());
    if (ip == null || ip.type != InternetAddressType.IPv4) {
      _noter('Adresse invalide : $adresse');
      notifyListeners();
      return;
    }
    try {
      final prise = await RawDatagramSocket.bind(InternetAddress.anyIPv4, 0);
      if (session != _session) {
        prise.close(); // déconnecté entre-temps
        return;
      }
      _prise = prise;
      _adresse = ip;
      _port = port;
      prise.listen((e) {
        if (e == RawSocketEvent.read) _recevoir();
      }, onError: (Object _) {});
      liaison = Liaison.recherche;
      _minuterie = Timer.periodic(_periode, (_) => _battre());
      _battre();
    } on SocketException catch (e) {
      _noter('Réseau indisponible : ${e.message}');
    }
    notifyListeners();
  }

  /// Remplace le drone par un drone fictif.
  void demarrerDemo() {
    deconnecter();
    journal.clear();
    _demo = DroneDemo();
    liaison = Liaison.recherche;
    _minuterie = Timer.periodic(_periode, (_) => _battre());
    _battre();
  }

  /// Coupe la liaison. Le drone est désarmé s'il était armé, ou se pose s'il était en vol.
  void deconnecter() {
    _session++;
    final fin = pilotage ? 'atterrir' : 'desarm';
    _couperManettes();
    if (_prise != null && (telemetrie?.arme ?? false)) {
      final numero = ++_numero;
      for (var i = 0; i < 3; i++) {
        _envoyer('C $numero $fin');
      }
    }
    _minuterie?.cancel();
    _minuterie = null;
    _prise?.close();
    _prise = null;
    if (_demo != null) journal.clear(); // ne pas mélanger avec un vrai drone
    _demo = null;
    _file.clear();
    _arretDemande = false;
    telemetrie = null;
    liaison = Liaison.arretee;
    notifyListeners();
  }

  /// Envoie une commande du firmware ("arm", "m1 10"...). Ignorée hors liaison ou pendant un arrêt.
  bool commander(String texte) {
    if (!connecte || _arretDemande) return false;
    final c = _Commande(++_numero, texte);
    _file.add(c);
    if (_file.length == 1) _essayer(c);
    return true;
  }

  bool get pilotage => _minuterieManettes != null;

  /// Passe le drone en pilotage et envoie les manettes en continu. Le drone doit être armé.
  bool demarrerPilotage() {
    if (pilotage || !commander('pilote')) return false;
    gaz = manetteMontee = manetteRoulis = manetteTangage = manetteLacet = 0;
    _minuterieManettes = Timer.periodic(_periodeManettes, (_) => _envoyerManettes());
    return true;
  }

  /// Quitte le pilotage. En vol, le drone se pose ; au banc, il se désarme aussitôt.
  /// Si la commande se perd, le silence des manettes a le même effet.
  void arreterPilotage() {
    if (!pilotage) return;
    _couperManettes();
    commander('atterrir');
  }

  /// Demande au drone de garder l'altitude actuelle. Il refuse s'il ne la connaît pas.
  bool tenirAltitude() => pilotage && commander('tenir');

  void _couperManettes() {
    _minuterieManettes?.cancel();
    _minuterieManettes = null;
    gaz = manetteMontee = manetteRoulis = manetteTangage = manetteLacet = 0;
  }

  void _envoyerManettes() {
    int pourCent(double v) => (v * 100).round().clamp(-100, 100);
    final tenue = telemetrie?.tenue ?? false;
    final vertical = tenue ? pourCent(manetteMontee) : pourCent(gaz).clamp(0, 100);
    _envoyer(
      '${tenue ? 'V' : 'P'} ${++_numeroManettes} $vertical '
      '${pourCent(manetteRoulis)} ${pourCent(manetteTangage)} ${pourCent(manetteLacet)}',
    );
  }

  /// Arrêt d'urgence : annule les commandes en attente et insiste jusqu'à confirmation du drone.
  void arretUrgence() {
    if (liaison == Liaison.arretee) return;
    _couperManettes();
    _file.clear();
    _arretDemande = true;
    for (var i = 0; i < 3; i++) {
      _envoyer('X');
    }
    notifyListeners();
  }

  void _battre() {
    if (_arretDemande) {
      // Pas de signal de présence : même si X se perd, le drone se désarme.
      _envoyer('X');
    } else {
      _envoyer('H');
      if (_file.isNotEmpty) _essayer(_file.first);
    }
    final demo = _demo;
    if (demo != null) _traiterTout(demo.avancer());
    if (connecte && _horloge.elapsed - _derniereReception > _delaiPerte) {
      _couperManettes();
      liaison = Liaison.recherche;
      telemetrie = null;
      _file.clear();
      _noter('Liaison perdue');
      notifyListeners();
    }
  }

  void _essayer(_Commande c) {
    if (c.essais >= _essaisMax) {
      _file.remove(c);
      _noter('Sans réponse : ${c.texte}');
      notifyListeners();
      return;
    }
    c.essais++;
    _envoyer('C ${c.numero} ${c.texte}');
  }

  void _envoyer(String message) {
    final demo = _demo;
    if (demo != null) {
      _traiterTout(demo.recevoir(message));
      return;
    }
    try {
      _prise?.send(ascii.encode(message), _adresse!, _port);
    } on SocketException {
      // Réseau coupé : la perte de liaison sera signalée par le délai.
    }
  }

  void _recevoir() {
    var change = false;
    for (Datagram? d = _prise?.receive(); d != null; d = _prise?.receive()) {
      if (d.address.address != _adresse?.address || d.port != _port) continue;
      change = _traiter(ascii.decode(d.data, allowInvalid: true)) || change;
    }
    if (change) notifyListeners();
  }

  void _traiterTout(List<String> messages) {
    var change = false;
    for (final m in messages) {
      change = _traiter(m) || change;
    }
    if (change) notifyListeners();
  }

  bool _traiter(String message) {
    if (message.startsWith('T ')) {
      final t = Telemetrie.lire(message);
      if (t == null) return false;
      telemetrie = t;
      _derniereReception = _horloge.elapsed;
      if (t.urgence) _arretDemande = false;
      if (liaison != Liaison.connectee) {
        liaison = Liaison.connectee;
        _noter(demo ? 'Démo démarrée' : 'Drone connecté');
      }
      return true;
    }
    if (message.startsWith('L ')) {
      _noter(message.substring(2));
      return true;
    }
    if (message.startsWith('A ')) {
      final numero = int.tryParse(message.substring(2));
      if (_file.isNotEmpty && _file.first.numero == numero) {
        _file.removeAt(0);
        if (_file.isNotEmpty) _essayer(_file.first);
      }
    }
    return false;
  }

  void _noter(String texte) {
    journal.insert(0, texte);
    if (journal.length > 50) journal.removeLast();
  }

  @override
  void dispose() {
    deconnecter();
    super.dispose();
  }
}
