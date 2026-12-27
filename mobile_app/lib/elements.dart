import 'package:flutter/material.dart';

import 'drone_link.dart';

class BarreArret extends StatelessWidget {
  const BarreArret({super.key, required this.lien, this.hauteur = 72});

  final DroneLink lien;
  final double hauteur;

  @override
  Widget build(BuildContext context) {
    final c = Theme.of(context).colorScheme;
    return SafeArea(
      child: Padding(
        padding: const EdgeInsets.fromLTRB(16, 8, 16, 12),
        // Agit dès que le doigt touche l'écran, sans attendre qu'il se relève.
        child: Listener(
          onPointerDown: (_) => lien.arretUrgence(),
          child: FilledButton(
            style: FilledButton.styleFrom(
              backgroundColor: c.error,
              foregroundColor: c.onError,
              minimumSize: Size.fromHeight(hauteur),
              textStyle: Theme.of(context).textTheme.titleLarge,
            ),
            onPressed: lien.arretUrgence, // lecteurs d'écran et clavier
            child: Text(lien.arretEnAttente ? 'Arrêt envoyé…' : 'ARRÊT D’URGENCE'),
          ),
        ),
      ),
    );
  }
}

/// Reste visible pendant toute la démo, pour ne pas la confondre avec le vrai drone.
class BandeauDemo extends StatelessWidget implements PreferredSizeWidget {
  const BandeauDemo({super.key});

  @override
  Size get preferredSize => const Size.fromHeight(36);

  @override
  Widget build(BuildContext context) {
    return Container(
      height: 36,
      width: double.infinity,
      color: const Color(0xFFFFC533),
      alignment: Alignment.center,
      padding: const EdgeInsets.symmetric(horizontal: 16),
      child: const FittedBox(
        fit: BoxFit.scaleDown,
        child: Text(
          'DÉMO : aucun drone réel n’est commandé',
          style: TextStyle(color: Colors.black, fontWeight: FontWeight.w600),
        ),
      ),
    );
  }
}
