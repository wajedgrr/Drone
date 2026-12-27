import 'dart:math' as math;

import 'package:flutter/material.dart';

/// Manette tactile. Le déplacement compte à partir du point touché : poser le doigt ne change rien.
///
/// [onChange] reçoit x (droite positive) et y (haut positif), de -1 à 1.
/// Au relâchement, x revient à 0 ; y aussi, sauf si [garderY], où y va de 0 à 1.
class Manette extends StatefulWidget {
  const Manette({super.key, required this.nom, required this.onChange, this.garderY = false});

  final String nom;
  final bool garderY;
  final void Function(double x, double y) onChange;

  @override
  State<Manette> createState() => _ManetteState();
}

class _ManetteState extends State<Manette> {
  static const _zoneMorte = 0.12;

  int? _doigt;
  Offset _depart = Offset.zero;
  double _yDepart = 0;
  double _x = 0;
  double _y = 0;

  double _sansTremblement(double v) =>
      v.abs() < _zoneMorte ? 0 : v.sign * (v.abs() - _zoneMorte) / (1 - _zoneMorte);

  void _regler(double x, double y) {
    if (!mounted) return; // manette remplacée sous le doigt : il faut le reposer
    setState(() {
      _x = x;
      _y = y;
    });
    widget.onChange(_sansTremblement(x), widget.garderY ? y : _sansTremblement(y));
  }

  void _poser(PointerDownEvent e) {
    if (_doigt != null) return;
    _doigt = e.pointer;
    _depart = e.localPosition;
    _yDepart = _y;
  }

  void _glisser(PointerMoveEvent e, double course) {
    if (e.pointer != _doigt) return;
    final d = (e.localPosition - _depart) / course;
    if (widget.garderY) {
      _regler(d.dx.clamp(-1.0, 1.0), (_yDepart - d.dy / 2).clamp(0.0, 1.0));
    } else {
      final n = math.max(1.0, d.distance);
      _regler(d.dx / n, -d.dy / n);
    }
  }

  void _lacher(PointerEvent e) {
    if (e.pointer != _doigt) return;
    _doigt = null;
    _regler(0, widget.garderY ? _y : 0);
  }

  @override
  Widget build(BuildContext context) {
    final c = Theme.of(context).colorScheme;
    return Semantics(
      label: widget.nom,
      child: AspectRatio(
        aspectRatio: 1,
        child: LayoutBuilder(
          builder: (context, contraintes) {
            final course = contraintes.maxWidth * 0.35;
            final y = widget.garderY ? _y * 2 - 1 : _y;
            return Listener(
              behavior: HitTestBehavior.opaque,
              onPointerDown: _poser,
              onPointerMove: (e) => _glisser(e, course),
              onPointerUp: _lacher,
              onPointerCancel: _lacher,
              child: DecoratedBox(
                decoration: BoxDecoration(
                  color: c.surfaceContainerHighest,
                  shape: BoxShape.circle,
                  border: Border.all(color: c.outline),
                ),
                child: Center(
                  child: Transform.translate(
                    offset: Offset(_x * course, -y * course),
                    child: SizedBox.square(
                      dimension: contraintes.maxWidth * 0.3,
                      child: DecoratedBox(decoration: BoxDecoration(color: c.primary, shape: BoxShape.circle)),
                    ),
                  ),
                ),
              ),
            );
          },
        ),
      ),
    );
  }
}
