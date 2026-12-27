import 'package:flutter/material.dart';

import 'drone_link.dart';
import 'home_page.dart';

void main() => runApp(const MiniDroneApp());

class MiniDroneApp extends StatefulWidget {
  const MiniDroneApp({super.key});

  @override
  State<MiniDroneApp> createState() => _MiniDroneAppState();
}

class _MiniDroneAppState extends State<MiniDroneApp> {
  final _lien = DroneLink();

  @override
  void dispose() {
    _lien.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    ThemeData theme(Brightness b) => ThemeData(
      colorScheme: ColorScheme.fromSeed(seedColor: const Color(0xFF1F6F8B), brightness: b),
    );
    return MaterialApp(
      title: 'Mini Drone Wajed',
      theme: theme(Brightness.light),
      darkTheme: theme(Brightness.dark),
      home: HomePage(lien: _lien),
    );
  }
}
