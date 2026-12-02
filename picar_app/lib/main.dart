import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

import 'screens/cockpit_screen.dart';

void main() {
  WidgetsFlutterBinding.ensureInitialized();
  SystemChrome.setEnabledSystemUIMode(SystemUiMode.immersiveSticky);
  SystemChrome.setPreferredOrientations([
    DeviceOrientation.landscapeLeft,
    DeviceOrientation.landscapeRight,
  ]);
  runApp(const PicarApp());
}

class PicarApp extends StatelessWidget {
  const PicarApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'PiCar Cockpit',
      debugShowCheckedModeBanner: false,
      theme: ThemeData(
        brightness: Brightness.dark,
        colorScheme: ColorScheme.fromSeed(
          seedColor: const Color(0xFF00C2FF),
          brightness: Brightness.dark,
        ),
        useMaterial3: true,
        scaffoldBackgroundColor: const Color(0xFF0A0D12),
      ),
      home: const CockpitScreen(),
    );
  }
}
