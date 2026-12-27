import 'dart:math' as math;

/// Drone fictif pour essayer l'application sans matériel.
///
/// Parle le même protocole que le firmware V0.8 et applique les mêmes règles :
/// durées, puissances maximales, refus d'armement, arrêt d'urgence.
/// Seule différence : il se pose comme en vol, alors que le firmware au banc coupe les moteurs.
class DroneDemo {
  static const _pas = 0.1; // s, un appel de [avancer]
  static const _signesX = [1, 1, -1, -1]; // +1 = avant
  static const _signesY = [1, -1, -1, 1]; // +1 = gauche

  double _temps = 0;
  String _etat = 'DESARME';
  double _finCalibration = 0;
  bool _calibre = true;
  double _roulis = 0;
  double _tangage = 0;
  final _moteurs = List<double>.filled(4, 0);
  double _lacet = 0;
  double _gaz = 0;
  bool _pilote = false;
  bool _gazDebloques = false;
  bool _descente = false;
  bool _tenue = false;
  double _altitude = 0; // m
  double _vitesse = 0; // m/s, vers le haut
  double _altitudeVoulue = 0;
  static const _gazEquilibre = 15.0; // %, le drone fictif ne monte ni ne descend
  double _dernieresManettes = 0;
  List<double> _manettes = const [0, 0, 0, 0]; // gaz, roulis, tangage, lacet, en %
  double _tension = 4.1;
  int _batterie = 1; // 1 OK, 2 faible, 3 vide
  double _finEssai = 0;
  double _derniereCommande = 0;
  int? _dernierNumero;

  /// Traite un message de l'application et renvoie les réponses du drone.
  List<String> recevoir(String message) {
    if (message == 'X') return _urgence();
    if (message.startsWith('P ') || message.startsWith('V ')) {
      _lireManettes(message);
      return const [];
    }
    final m = RegExp(r'^C (\d+) (.+)$').firstMatch(message);
    if (m == null) return const [];
    final numero = int.parse(m[1]!);
    if (numero == _dernierNumero) return ['A $numero'];
    _dernierNumero = numero;
    return ['A $numero', ..._executer(m[2]!)];
  }

  /// Fait passer 0,1 s et renvoie les messages, dont la télémétrie.
  List<String> avancer() {
    _temps += _pas;
    final messages = <String>[];
    if (!_pilote) {
      // Le drone oscille doucement, comme tenu à la main.
      _roulis = 6 * math.sin(_temps * 0.8);
      _tangage = 4 * math.sin(_temps * 0.5);
    }

    if (!_calibre && _temps >= _finCalibration) {
      _calibre = true;
      messages.add('L Calibration OK (démo)');
    }
    if (_etat == 'ARME') {
      if (!_descente && _temps - _derniereCommande > 10) {
        _etat = 'DESARME';
        _couper();
        messages.add('L DESARME : aucune commande depuis 10 s');
      } else if (_descente) {
        messages.addAll(_descendre());
      } else if (_pilote) {
        messages.addAll(_piloter());
      } else if (_temps > _finEssai) {
        _couper();
      }
      if (_gaz > 0) _stabiliser();
    }
    _bouger();
    messages.addAll(_decharger());
    messages.add(
      'T ${_descente ? 'ATTERRIT' : _etat} 1 ${_calibre ? 1 : 0} ${_roulis.toStringAsFixed(1)} ${_tangage.toStringAsFixed(1)} ${_lacet.toStringAsFixed(1)} '
      '${_moteurs.map((p) => p.toStringAsFixed(0)).join(' ')} '
      '${_tension.toStringAsFixed(2)} $_batterie ${(_altitude * 100).round()} ${_tenue ? 1 : 0}',
    );
    return messages;
  }

  void _lireManettes(String message) {
    final p = message.split(' ').skip(2).map(double.parse).toList();
    if (_etat != 'ARME' || !_pilote || _descente) return;
    _dernieresManettes = _temps;
    if (_tenue) {
      _derniereCommande = _temps;
      if (message.startsWith('P ')) p[0] = 0;
      _manettes = p;
      return;
    }
    if (p[0] == 0) _gazDebloques = true;
    if (!_gazDebloques) p[0] = 0;
    if (p[0] > 0) _derniereCommande = _temps;
    _manettes = p;
  }

  List<String> _finirVol(String raison) {
    if (_etat != 'ARME' || _descente) return const [];
    if (_pilote && _gaz > 0) {
      _descente = true;
      _tenue = false;
      _manettes = const [0, 0, 0, 0];
      return ['L ATTERRISSAGE AUTOMATIQUE : $raison'];
    }
    _etat = 'DESARME';
    _couper();
    return ['L DESARME : $raison'];
  }

  /// Mouvement vertical simplifié : au-dessus de l'équilibre le drone monte, en dessous il descend.
  void _bouger() {
    final regle = _tenue || _descente;
    if (regle) {
      final voulue = _descente ? -0.5 : (1.5 * (_altitudeVoulue - _altitude)).clamp(-0.5, 0.5);
      _vitesse += 0.5 * (voulue - _vitesse);
      _gaz = _gazEquilibre * (1 + 0.1 * (voulue - _vitesse));
    } else {
      final cible = _gaz > 0 ? (_gaz / _gazEquilibre - 1) * 1.5 : -3.0;
      _vitesse += 0.3 * (cible - _vitesse);
    }
    _altitude = (_altitude + _vitesse * _pas).clamp(0.0, 2.8);
    if (_altitude == 0) _vitesse = 0;
  }

  /// Retour à plat et descente à 0,5 m/s, puis arrêt des moteurs.
  List<String> _descendre() {
    _roulis *= 0.7;
    _tangage *= 0.7;
    if (_altitude > 0) return const [];
    _etat = 'DESARME';
    _couper();
    return const ['L DESARME : atterri'];
  }

  /// Le drone fictif suit les manettes : 10° et 60°/s au maximum, gaz bridés à 25 %.
  List<String> _piloter() {
    if (_temps - _dernieresManettes > 0.5) return _finirVol('manettes muettes');
    if (_tenue) {
      _altitudeVoulue = (_altitudeVoulue + 0.005 * _manettes[0] * _pas).clamp(0.3, 2.5);
    } else {
      _gaz = math.min(_manettes[0] / 4, _gaz + 12.5 * _pas);
    }
    if (_gaz > 0) {
      _roulis += 0.3 * (_manettes[1] / 10 - _roulis);
      _tangage += 0.3 * (_manettes[2] / 10 - _tangage);
      _lacet += 0.6 * _manettes[3] * _pas;
    } else {
      _moteurs.fillRange(0, 4, 0);
    }
    return const [];
  }

  /// La batterie baisse vite quand les moteurs tournent, pour montrer les alertes.
  List<String> _decharger() {
    if (_moteurs.any((p) => p > 0)) _tension -= 0.01 * _pas;
    if (_batterie < 3 && _tension < 3.2) {
      _batterie = 3;
      if (_pilote && _gaz > 0) {
        return ['L BATTERIE VIDE (démo) : quittez puis relancez la démo.', ..._finirVol('batterie vide')];
      }
      final arme = _etat == 'ARME';
      if (arme) _etat = 'DESARME';
      _couper();
      return ['L BATTERIE VIDE (démo) : quittez puis relancez la démo.', if (arme) 'L DESARME : batterie vide'];
    }
    if (_batterie < 2 && _tension < 3.5) {
      _batterie = 2;
      return const ['L Batterie faible (démo)'];
    }
    return const [];
  }

  List<String> _urgence() {
    _couper();
    if (_etat == 'URGENCE') return const [];
    _etat = 'URGENCE';
    return const ["L *** ARRET D'URGENCE : application ***"];
  }

  List<String> _executer(String commande) {
    if (_descente && commande != 'desarm' && commande != 'atterrir') {
      return const ['L Refuse : atterrissage en cours.'];
    }
    _derniereCommande = _temps;
    switch (commande) {
      case 'arm':
        if (_etat == 'URGENCE') return const ["L Armement refuse : arret d'urgence actif."];
        if (_etat == 'ARME') return const ['L Armement refuse : deja arme.'];
        if (!_calibre) return const ['L Armement refuse : non calibre.'];
        if (_tension < 3.6) return const ['L Armement refuse : batterie trop faible. Relancez la démo.'];
        _couper();
        _etat = 'ARME';
        return const ['L ARME (démo)'];
      case 'desarm':
        if (_etat != 'ARME') return const [];
        _etat = 'DESARME';
        _couper();
        return const ['L DESARME : commande'];
      case 'atterrir':
        return _finirVol('commande');
      case 'reset':
        if (_etat != 'URGENCE') return const [];
        _etat = 'DESARME';
        return const ["L Arret d'urgence leve. Drone desarme."];
      case 'cal':
        if (_etat == 'ARME') return const ["L Desarmez d'abord."];
        _calibre = false;
        _finCalibration = _temps + 2;
        return const ['L Calibration : ne touchez pas le drone...'];
    }

    if (commande == 'pilote') {
      if (_etat != 'ARME') return const ['L Refuse : drone non arme.'];
      _couper();
      _pilote = true;
      _dernieresManettes = _temps;
      return const ['L Pilotage : gaz brides a 25 %'];
    }
    if (commande == 'tenir') {
      if (_etat != 'ARME' || !_pilote || _altitude < 0.2) return const ['L Refuse : drone pas en vol.'];
      _tenue = true;
      _altitudeVoulue = _altitude;
      _manettes = const [0, 0, 0, 0];
      return ['L Altitude tenue : ${_altitude.toStringAsFixed(2)} m'];
    }
    final moteur = RegExp(r'^m([1-4]) (\d+)$').firstMatch(commande);
    final stab = RegExp(r'^stab (\d+)$').firstMatch(commande);
    if (moteur == null && stab == null) return const ['L Commande inconnue.'];
    if (_etat != 'ARME') return const ['L Refuse : drone non arme.'];
    final puissance = int.parse(moteur?[2] ?? stab![1]!);
    final maximum = moteur != null ? 20 : 25;
    if (puissance > maximum) return ['L Refuse : maximum $maximum %.'];
    _couper();
    if (moteur != null) {
      _moteurs[int.parse(moteur[1]!) - 1] = puissance.toDouble();
      _finEssai = _temps + 2;
      return ['L Moteur ${moteur[1]} : $puissance %'];
    }
    _gaz = puissance.toDouble();
    _finEssai = _temps + 8;
    return ['L Stabilisation : $puissance % de gaz'];
  }

  void _couper() {
    _gaz = 0;
    _descente = _tenue = false;
    _pilote = _gazDebloques = false;
    _manettes = const [0, 0, 0, 0];
    _moteurs.fillRange(0, 4, 0);
  }

  /// Le côté le plus bas accélère, comme dans le firmware (sans l'amortissement).
  void _stabiliser() {
    final base = math.pow(_gaz / 100, 2).toDouble();
    const haut = 0.35 * 0.35; // 35 % au maximum par moteur
    const gain = 0.22; // part de poussée par radian d'inclinaison
    final corrections = [
      for (var i = 0; i < 4; i++)
        gain *
            math.pi /
            180 *
            ((_manettes[1] / 10 - _roulis) * _signesY[i] - (_manettes[2] / 10 - _tangage) * _signesX[i]),
    ];
    var echelle = 1.0;
    for (final c in corrections) {
      if (base + c > haut) echelle = math.min(echelle, (haut - base) / c);
      if (base + c < 0) echelle = math.min(echelle, base / -c);
    }
    for (var i = 0; i < 4; i++) {
      _moteurs[i] = 100 * math.sqrt(math.max(0, base + echelle * corrections[i]));
    }
  }
}
