import 'dart:math' as math;

import 'package:flutter/material.dart';

/// Horizon artificiel. Roulis positif : côté droit vers le bas. Tangage positif : nez vers le bas.
class Horizon extends StatelessWidget {
  const Horizon({super.key, required this.roulis, required this.tangage});

  final double roulis;
  final double tangage;

  @override
  Widget build(BuildContext context) {
    return Semantics(
      label: 'Horizon : roulis ${roulis.round()} degrés, tangage ${tangage.round()} degrés',
      child: AspectRatio(
        aspectRatio: 1,
        child: CustomPaint(painter: _Peintre(roulis, tangage)),
      ),
    );
  }
}

class _Peintre extends CustomPainter {
  _Peintre(this.roulis, this.tangage);

  final double roulis;
  final double tangage;

  @override
  void paint(Canvas canvas, Size size) {
    final r = size.shortestSide / 2;
    final trait = Paint()
      ..color = Colors.white
      ..strokeWidth = 2;
    canvas.translate(size.width / 2, size.height / 2);
    canvas.clipPath(Path()..addOval(Rect.fromCircle(center: Offset.zero, radius: r)));

    canvas.save();
    canvas.rotate(-roulis * math.pi / 180);
    // Nez vers le bas : l'horizon monte. Le bord du cadran correspond à 45°.
    canvas.translate(0, -tangage.clamp(-45, 45) / 45 * r);
    canvas.drawRect(Rect.fromLTRB(-3 * r, -3 * r, 3 * r, 0), Paint()..color = const Color(0xFF2F7FB5));
    canvas.drawRect(Rect.fromLTRB(-3 * r, 0, 3 * r, 3 * r), Paint()..color = const Color(0xFF7A5A3A));
    canvas.drawLine(Offset(-3 * r, 0), Offset(3 * r, 0), trait);
    for (final d in const [-20, -10, 10, 20]) {
      final y = d / 45 * r;
      canvas.drawLine(Offset(-r * .18, y), Offset(r * .18, y), trait);
    }
    canvas.restore();

    final drone = Paint()
      ..color = const Color(0xFFFFC533)
      ..strokeWidth = 5
      ..strokeCap = StrokeCap.round;
    canvas.drawLine(Offset(-r * .55, 0), Offset(-r * .2, 0), drone);
    canvas.drawLine(Offset(r * .2, 0), Offset(r * .55, 0), drone);
    canvas.drawCircle(Offset.zero, 4, drone);
  }

  @override
  bool shouldRepaint(_Peintre ancien) => ancien.roulis != roulis || ancien.tangage != tangage;
}
