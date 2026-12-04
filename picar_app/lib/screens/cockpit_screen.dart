import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:shared_preferences/shared_preferences.dart';

import '../services/picar_client.dart';
import '../widgets/mjpeg_view.dart';
import '../widgets/virtual_joystick.dart';

class CockpitScreen extends StatefulWidget {
  const CockpitScreen({super.key});

  @override
  State<CockpitScreen> createState() => _CockpitScreenState();
}

class _CockpitScreenState extends State<CockpitScreen> {
  static const _kHostKey = 'picar_host';
  static const _kPortKey = 'picar_port';
  static const _kFrontRotKey = 'picar_front_rot';
  static const _kArmRotKey = 'picar_arm_rot';

  late final PicarClient _client;

  String _host = '192.168.178.94';
  int _port = 8080;
  String _activeCam = 'front'; // 'front' | 'arm'
  bool _showPip = false;
  int _frontRot = 1; // Frontkamera ist 90 Grad hochkant montiert (per Button anpassbar)
  int _armRot = 0;

  double _speedScale = 0.75;
  bool _braking = false;
  double _armR = 0.0;
  double _armPhi = 0.0;
  double _armZ = 0.0;

  @override
  void initState() {
    super.initState();
    _client = PicarClient(host: _host, port: _port);
    _loadPrefs();
  }

  Future<void> _loadPrefs() async {
    final prefs = await SharedPreferences.getInstance();
    if (!mounted) return;
    setState(() {
      _host = prefs.getString(_kHostKey) ?? _host;
      _port = prefs.getInt(_kPortKey) ?? _port;
      _frontRot = prefs.getInt(_kFrontRotKey) ?? _frontRot;
      _armRot = prefs.getInt(_kArmRotKey) ?? _armRot;
    });
    _client.updateEndpoint(_host, _port);
  }

  Future<void> _saveEndpoint(String host, int port) async {
    final prefs = await SharedPreferences.getInstance();
    await prefs.setString(_kHostKey, host);
    await prefs.setInt(_kPortKey, port);
    setState(() {
      _host = host;
      _port = port;
    });
    _client.updateEndpoint(host, port);
  }

  void _rotateActiveCamera() {
    final isFront = _activeCam == 'front';
    final nextRot = ((isFront ? _frontRot : _armRot) + 1) % 4;
    setState(() {
      if (isFront) {
        _frontRot = nextRot;
      } else {
        _armRot = nextRot;
      }
    });
    SharedPreferences.getInstance().then((prefs) {
      prefs.setInt(isFront ? _kFrontRotKey : _kArmRotKey, nextRot);
    });
  }

  void _cycleSpeed() {
    setState(() {
      if (_speedScale < 0.6) {
        _speedScale = 0.75;
      } else if (_speedScale < 0.9) {
        _speedScale = 1.0;
      } else {
        _speedScale = 0.5;
      }
    });
  }

  Future<void> _openConnectionDialog() async {
    final hostCtrl = TextEditingController(text: _host);
    final portCtrl = TextEditingController(text: '$_port');

    final saved = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        backgroundColor: const Color(0xFF141B26),
        title: const Text('PiCar Verbindung'),
        content: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            TextField(
              controller: hostCtrl,
              decoration: const InputDecoration(
                labelText: 'Raspberry Pi IP oder Hostname',
                hintText: '192.168.178.94 oder pi-ros.local',
              ),
              keyboardType: TextInputType.url,
            ),
            const SizedBox(height: 12),
            TextField(
              controller: portCtrl,
              decoration: const InputDecoration(labelText: 'Bridge Port'),
              keyboardType: TextInputType.number,
            ),
          ],
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(ctx, false),
            child: const Text('Abbrechen'),
          ),
          FilledButton(
            onPressed: () => Navigator.pop(ctx, true),
            child: const Text('Verbinden'),
          ),
        ],
      ),
    );

    if (saved == true) {
      final h = hostCtrl.text.trim();
      final p = int.tryParse(portCtrl.text.trim()) ?? 8080;
      if (h.isNotEmpty) {
        await _saveEndpoint(h, p);
      }
    }
    hostCtrl.dispose();
    portCtrl.dispose();
  }

  @override
  void dispose() {
    _client.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final secondaryCam = _activeCam == 'front' ? 'arm' : 'front';
    final media = MediaQuery.of(context);
    final joySize = (media.size.width < 600)
        ? 122.0
        : (media.size.shortestSide >= 500 && media.size.width >= 900 ? 168.0 : 148.0);

    return Scaffold(
      body: Stack(
        fit: StackFit.expand,
        children: [
          // 1. Vollbild-Live-Kamera (Front oder Arm)
          MjpegView(
            url: _client.streamUri(_activeCam),
            quarterTurns: _activeCam == 'front' ? _frontRot : _armRot,
            label: _activeCam == 'front' ? 'Frontkamera' : 'Armkamera',
          ),

          // Dezenter oberer/unterer Verlauf fuer gute Lesbarkeit der Overlays
          IgnorePointer(
            child: DecoratedBox(
              decoration: BoxDecoration(
                gradient: LinearGradient(
                  begin: Alignment.topCenter,
                  end: Alignment.bottomCenter,
                  colors: [
                    Colors.black.withAlpha(155),
                    Colors.transparent,
                    Colors.transparent,
                    Colors.black.withAlpha(175),
                  ],
                  stops: const [0.0, 0.22, 0.72, 1.0],
                ),
              ),
            ),
          ),

          // 2. Optionales Bild-in-Bild der 2. Kamera (antippen zum Tauschen)
          if (_showPip)
            Positioned(
              top: media.padding.top + 64,
              right: 14,
              child: GestureDetector(
                onTap: () => setState(() => _activeCam = secondaryCam),
                child: Container(
                  width: 156,
                  height: 108,
                  decoration: BoxDecoration(
                    borderRadius: BorderRadius.circular(12),
                    border: Border.all(color: Colors.white38, width: 1.5),
                    boxShadow: const [BoxShadow(color: Colors.black54, blurRadius: 10)],
                  ),
                  clipBehavior: Clip.antiAlias,
                  child: Stack(
                    fit: StackFit.expand,
                    children: [
                      MjpegView(
                        url: _client.streamUri(secondaryCam),
                        quarterTurns: secondaryCam == 'front' ? _frontRot : _armRot,
                        label: secondaryCam == 'front' ? 'Front' : 'Arm',
                      ),
                      Positioned(
                        left: 6,
                        bottom: 4,
                        child: Container(
                          padding: const EdgeInsets.symmetric(horizontal: 6, vertical: 2),
                          decoration: BoxDecoration(
                            color: Colors.black.withAlpha(160),
                            borderRadius: BorderRadius.circular(6),
                          ),
                          child: Text(
                            secondaryCam == 'front' ? 'FRONT' : 'ARM',
                            style: const TextStyle(fontSize: 10, fontWeight: FontWeight.bold),
                          ),
                        ),
                      ),
                    ],
                  ),
                ),
              ),
            ),

          // 3. HUD-Leiste oben
          SafeArea(
            child: Padding(
              padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
              child: Column(
                children: [
                  _buildTopHud(),
                  const Spacer(),
                  _buildBottomControls(joySize),
                ],
              ),
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildTopHud() {
    return ValueListenableBuilder<bool>(
      valueListenable: _client.connected,
      builder: (_, isConnected, __) {
        return ValueListenableBuilder<PicarTelemetry>(
          valueListenable: _client.telemetry,
          builder: (_, t, __) {
            return SingleChildScrollView(
              scrollDirection: Axis.horizontal,
              child: Row(
                children: [
                  // Verbindungs-Pill (IP/Port bearbeiten)
                  _HudPill(
                    onTap: _openConnectionDialog,
                    borderColor: isConnected ? Colors.greenAccent : Colors.redAccent,
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        Container(
                          width: 9,
                          height: 9,
                          decoration: BoxDecoration(
                            shape: BoxShape.circle,
                            color: isConnected ? Colors.greenAccent : Colors.redAccent,
                          ),
                        ),
                        const SizedBox(width: 7),
                        Text(
                          '$_host:$_port',
                          style: const TextStyle(fontSize: 12, fontWeight: FontWeight.w600),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 8),

                  // Akku
                  _HudPill(
                    borderColor: t.lowBattery ? Colors.redAccent : Colors.white24,
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        Icon(
                          t.lowBattery ? Icons.battery_alert : Icons.battery_std,
                          size: 15,
                          color: t.lowBattery ? Colors.redAccent : Colors.greenAccent,
                        ),
                        const SizedBox(width: 4),
                        Text(
                          t.batteryV != null
                              ? '${t.batteryV!.toStringAsFixed(1)}V • ${t.batteryPct ?? 0}%'
                              : '-- V',
                          style: const TextStyle(fontSize: 12),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 8),

                  // Ultraschall-Abstand
                  _HudPill(
                    borderColor: (t.distanceM != null && t.distanceM! < 0.25)
                        ? Colors.amberAccent
                        : Colors.white24,
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        const Icon(Icons.radar, size: 15, color: Colors.lightBlueAccent),
                        const SizedBox(width: 4),
                        Text(
                          t.distanceM != null
                              ? '${(t.distanceM! * 100).round()} cm'
                              : '-- cm',
                          style: const TextStyle(fontSize: 12),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 8),

                  // ABS Anzeige
                  if (t.absActive)
                    Padding(
                      padding: const EdgeInsets.only(right: 8),
                      child: _HudPill(
                        fillColor: Colors.red.shade900.withAlpha(220),
                        borderColor: Colors.redAccent,
                        child: Text(
                          'ABS: ${t.absState}',
                          style: const TextStyle(
                            fontSize: 12,
                            fontWeight: FontWeight.bold,
                            color: Colors.white,
                          ),
                        ),
                      ),
                    ),

                  // Kamera wechseln (Front <-> Arm)
                  _HudPill(
                    onTap: () => setState(
                      () => _activeCam = _activeCam == 'front' ? 'arm' : 'front',
                    ),
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        const Icon(Icons.cameraswitch_rounded, size: 16),
                        const SizedBox(width: 5),
                        Text(
                          _activeCam == 'front' ? 'Front' : 'Arm',
                          style: const TextStyle(fontSize: 12, fontWeight: FontWeight.w600),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 6),

                  // PiP Toggle + 90-Grad-Drehung (0° / 90° / 180° / 270°)
                  _HudIconBtn(
                    icon: Icons.picture_in_picture_alt_rounded,
                    active: _showPip,
                    tooltip: '2. Kamera einblenden',
                    onTap: () => setState(() => _showPip = !_showPip),
                  ),
                  const SizedBox(width: 6),
                  _HudPill(
                    onTap: _rotateActiveCamera,
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        const Icon(Icons.rotate_90_degrees_cw_rounded, size: 15),
                        const SizedBox(width: 4),
                        Text(
                          '${((_activeCam == 'front' ? _frontRot : _armRot) % 4) * 90}°',
                          style: const TextStyle(fontSize: 11, fontWeight: FontWeight.w600),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 6),

                  // WS2812 Modus durchschalten
                  _HudPill(
                    onTap: () => _client.triggerAction('ws2812_next'),
                    borderColor: _ws2812Color(t.ws2812Mode),
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        Icon(Icons.light_mode_rounded,
                            size: 15, color: _ws2812Color(t.ws2812Mode)),
                        const SizedBox(width: 5),
                        Text(
                          'WS: ${t.ws2812Mode.toUpperCase()}',
                          style: const TextStyle(fontSize: 11, fontWeight: FontWeight.w600),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 6),

                  // Board-LEDs Toggle
                  _HudIconBtn(
                    icon: Icons.highlight_rounded,
                    active: t.ledMask != 0,
                    tooltip: 'Board-LEDs',
                    onTap: () => _client.triggerAction('led_toggle'),
                  ),
                  const SizedBox(width: 6),

                  // NOTSTOPP
                  _HudPill(
                    onTap: () {
                      HapticFeedback.heavyImpact();
                      _client.setEstop(!t.estop);
                    },
                    fillColor: t.estop
                        ? Colors.red.shade700
                        : Colors.red.shade900.withAlpha(150),
                    borderColor: Colors.redAccent,
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        const Icon(Icons.power_settings_new_rounded, size: 15),
                        const SizedBox(width: 4),
                        Text(
                          t.estop ? 'STOPP AKTIV' : 'STOPP',
                          style: const TextStyle(fontSize: 11, fontWeight: FontWeight.bold),
                        ),
                      ],
                    ),
                  ),
                ],
              ),
            );
          },
        );
      },
    );
  }

  Widget _buildBottomControls(double joySize) {
    return Row(
      crossAxisAlignment: CrossAxisAlignment.end,
      children: [
        // LINKS: Dauerhaft alles zum Fahren (Stick, Tempo, Hupe, ABS-Bremse)
        _buildDriveLeftPanel(joySize),

        const Spacer(),

        // RECHTS: Dauerhaft nur die Arm-Steuerung (Home, Greifer, Hoch/Runter, Arm-Stick)
        _buildArmRightPanel(joySize),
      ],
    );
  }

  Widget _buildDriveLeftPanel(double joySize) {
    final brakeSize = joySize * 0.68;
    return Row(
      crossAxisAlignment: CrossAxisAlignment.end,
      children: [
        Column(
          mainAxisSize: MainAxisSize.min,
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            _HudPill(
              onTap: _cycleSpeed,
              child: Text(
                'Tempo: ${(_speedScale * 100).round()}%',
                style: const TextStyle(fontSize: 11, fontWeight: FontWeight.w600),
              ),
            ),
            const SizedBox(height: 8),
            VirtualJoystick(
              size: joySize,
              label: 'FAHREN',
              onChanged: (x, y) {
                // ROS REP-103: linear.x = vorwaerts (+y), angular.z = links (+ = -x)
                _client.setDrive(y * _speedScale, -x);
              },
            ),
          ],
        ),
        const SizedBox(width: 10),
        Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            _CircleActionBtn(
              icon: Icons.notifications_active_rounded,
              label: 'Hupe',
              size: 50,
              onTap: () => _client.triggerAction('buzzer_beep'),
            ),
            const SizedBox(height: 10),
            // ABS-Brems-Haltebutton (reagiert direkt auf PointerDown/Up)
            Listener(
              onPointerDown: (_) {
                HapticFeedback.mediumImpact();
                setState(() => _braking = true);
                _client.setBrake(true);
              },
              onPointerUp: (_) {
                setState(() => _braking = false);
                _client.setBrake(false);
              },
              onPointerCancel: (_) {
                setState(() => _braking = false);
                _client.setBrake(false);
              },
              child: AnimatedContainer(
                duration: const Duration(milliseconds: 90),
                width: brakeSize,
                height: brakeSize,
                decoration: BoxDecoration(
                  shape: BoxShape.circle,
                  color: _braking
                      ? Colors.redAccent
                      : Colors.red.shade900.withAlpha(200),
                  border: Border.all(
                    color: _braking ? Colors.white : Colors.redAccent,
                    width: _braking ? 3.5 : 2,
                  ),
                  boxShadow: [
                    BoxShadow(
                      color: Colors.redAccent.withAlpha(_braking ? 190 : 80),
                      blurRadius: _braking ? 24 : 10,
                    ),
                  ],
                ),
                alignment: Alignment.center,
                child: Column(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    Icon(
                      Icons.pan_tool_rounded,
                      size: 26,
                      color: _braking ? Colors.black : Colors.white,
                    ),
                    const SizedBox(height: 3),
                    Text(
                      'ABS\nBREMSE',
                      textAlign: TextAlign.center,
                      style: TextStyle(
                        fontSize: 11,
                        fontWeight: FontWeight.w800,
                        letterSpacing: 0.6,
                        color: _braking ? Colors.black : Colors.white,
                      ),
                    ),
                  ],
                ),
              ),
            ),
          ],
        ),
      ],
    );
  }

  Widget _buildArmRightPanel(double joySize) {
    return Row(
      crossAxisAlignment: CrossAxisAlignment.end,
      children: [
        // Hoehe (Z) + Greifer + Home
        Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            Row(
              mainAxisSize: MainAxisSize.min,
              children: [
                _CircleActionBtn(
                  icon: Icons.home_rounded,
                  label: 'Home',
                  size: 50,
                  onTap: () => _client.triggerAction('arm_home'),
                ),
                const SizedBox(width: 6),
                _CircleActionBtn(
                  icon: Icons.precision_manufacturing_rounded,
                  label: 'Greifer',
                  size: 50,
                  onTap: () => _client.triggerAction('gripper_toggle'),
                ),
              ],
            ),
            const SizedBox(height: 8),
            _HoldButton(
              icon: Icons.arrow_upward_rounded,
              label: 'Hoch',
              width: 106,
              onHoldChanged: (held) {
                _armZ = held ? 1.0 : 0.0;
                _client.setArm(_armR, _armPhi, _armZ);
              },
            ),
            const SizedBox(height: 8),
            _HoldButton(
              icon: Icons.arrow_downward_rounded,
              label: 'Runter',
              width: 106,
              onHoldChanged: (held) {
                _armZ = held ? -1.0 : 0.0;
                _client.setArm(_armR, _armPhi, _armZ);
              },
            ),
          ],
        ),
        const SizedBox(width: 10),

        // 2D Arm-Stick (r = ausfahren/einziehen, phi = Basis-Rotation)
        VirtualJoystick(
          size: joySize,
          accentColor: const Color(0xFFFFB74D),
          label: 'ARM r / φ',
          onChanged: (x, y) {
            _armR = y;
            _armPhi = -x;
            _client.setArm(_armR, _armPhi, _armZ);
          },
        ),
      ],
    );
  }

  Color _ws2812Color(String mode) {
    switch (mode) {
      case 'normal':
        return Colors.white;
      case 'breathing':
        return Colors.lightBlueAccent;
      case 'police':
        return Colors.blueAccent;
      case 'abs_brake':
        return Colors.redAccent;
      default:
        return Colors.white38;
    }
  }
}

class _HudPill extends StatelessWidget {
  final Widget child;
  final VoidCallback? onTap;
  final Color? fillColor;
  final Color? borderColor;

  const _HudPill({
    required this.child,
    this.onTap,
    this.fillColor,
    this.borderColor,
  });

  @override
  Widget build(BuildContext context) {
    final content = Container(
      padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
      decoration: BoxDecoration(
        color: fillColor ?? const Color(0xFF0E141F).withAlpha(190),
        borderRadius: BorderRadius.circular(18),
        border: Border.all(color: borderColor ?? Colors.white24),
      ),
      child: child,
    );
    return onTap != null ? GestureDetector(onTap: onTap, child: content) : content;
  }
}

class _HudIconBtn extends StatelessWidget {
  final IconData icon;
  final bool active;
  final String tooltip;
  final VoidCallback onTap;

  const _HudIconBtn({
    required this.icon,
    required this.tooltip,
    required this.onTap,
    this.active = false,
  });

  @override
  Widget build(BuildContext context) {
    return Tooltip(
      message: tooltip,
      child: GestureDetector(
        onTap: onTap,
        child: Container(
          padding: const EdgeInsets.all(7),
          decoration: BoxDecoration(
            color: active
                ? const Color(0xFF00C2FF).withAlpha(70)
                : const Color(0xFF0E141F).withAlpha(190),
            shape: BoxShape.circle,
            border: Border.all(
              color: active ? const Color(0xFF00C2FF) : Colors.white24,
            ),
          ),
          child: Icon(icon, size: 17, color: Colors.white),
        ),
      ),
    );
  }
}

class _CircleActionBtn extends StatelessWidget {
  final IconData icon;
  final String label;
  final double size;
  final VoidCallback onTap;

  const _CircleActionBtn({
    required this.icon,
    required this.label,
    required this.onTap,
    this.size = 56,
  });

  @override
  Widget build(BuildContext context) {
    return GestureDetector(
      onTap: () {
        HapticFeedback.selectionClick();
        onTap();
      },
      child: Container(
        width: size,
        height: size,
        decoration: BoxDecoration(
          color: const Color(0xFF0E141F).withAlpha(195),
          shape: BoxShape.circle,
          border: Border.all(color: Colors.white30),
        ),
        child: Column(
          mainAxisAlignment: MainAxisAlignment.center,
          children: [
            Icon(icon, size: 19, color: Colors.white),
            const SizedBox(height: 2),
            Text(label, style: const TextStyle(fontSize: 9, color: Colors.white70)),
          ],
        ),
      ),
    );
  }
}

class _HoldButton extends StatefulWidget {
  final IconData icon;
  final String label;
  final double width;
  final ValueChanged<bool> onHoldChanged;

  const _HoldButton({
    required this.icon,
    required this.label,
    required this.onHoldChanged,
    this.width = 96,
  });

  @override
  State<_HoldButton> createState() => _HoldButtonState();
}

class _HoldButtonState extends State<_HoldButton> {
  bool _held = false;

  void _set(bool v) {
    if (_held == v) return;
    setState(() => _held = v);
    widget.onHoldChanged(v);
  }

  @override
  Widget build(BuildContext context) {
    return Listener(
      onPointerDown: (_) {
        HapticFeedback.selectionClick();
        _set(true);
      },
      onPointerUp: (_) => _set(false),
      onPointerCancel: (_) => _set(false),
      child: Container(
        width: widget.width,
        padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 10),
        decoration: BoxDecoration(
          color: _held
              ? const Color(0xFFFFB74D)
              : const Color(0xFF0E141F).withAlpha(195),
          borderRadius: BorderRadius.circular(14),
          border: Border.all(
            color: _held ? Colors.white : Colors.white30,
          ),
        ),
        child: Row(
          mainAxisAlignment: MainAxisAlignment.center,
          children: [
            Icon(widget.icon, size: 18, color: _held ? Colors.black : Colors.white),
            const SizedBox(width: 4),
            Text(
              widget.label,
              style: TextStyle(
                fontSize: 12,
                fontWeight: FontWeight.w700,
                color: _held ? Colors.black : Colors.white,
              ),
            ),
          ],
        ),
      ),
    );
  }
}
