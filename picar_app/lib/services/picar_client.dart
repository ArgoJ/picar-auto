import 'dart:async';
import 'dart:convert';

import 'package:flutter/foundation.dart';
import 'package:web_socket_channel/web_socket_channel.dart';

class PicarTelemetry {
  final double? batteryV;
  final int? batteryPct;
  final bool lowBattery;
  final double? distanceM;
  final String absState;
  final String ws2812Mode;
  final int ledMask;
  final bool estop;
  final bool frontCamOk;
  final bool armCamOk;

  const PicarTelemetry({
    this.batteryV,
    this.batteryPct,
    this.lowBattery = false,
    this.distanceM,
    this.absState = 'INACTIVE',
    this.ws2812Mode = 'off',
    this.ledMask = 0,
    this.estop = false,
    this.frontCamOk = false,
    this.armCamOk = false,
  });

  bool get absActive => absState != 'INACTIVE';

  factory PicarTelemetry.fromJson(Map<String, dynamic> j) {
    return PicarTelemetry(
      batteryV: (j['battery_v'] as num?)?.toDouble(),
      batteryPct: (j['battery_pct'] as num?)?.toInt(),
      lowBattery: (j['low_battery'] as bool?) ?? false,
      distanceM: (j['distance_m'] as num?)?.toDouble(),
      absState: (j['abs_state'] as String?) ?? 'INACTIVE',
      ws2812Mode: (j['ws2812'] as String?) ?? 'off',
      ledMask: (j['led_mask'] as num?)?.toInt() ?? 0,
      estop: (j['estop'] as bool?) ?? false,
      frontCamOk: (j['front_cam_ok'] as bool?) ?? false,
      armCamOk: (j['arm_cam_ok'] as bool?) ?? false,
    );
  }
}

class ActionFeedback {
  final String name;
  final bool ok;
  final String message;

  const ActionFeedback({
    required this.name,
    required this.ok,
    required this.message,
  });
}

class PicarClient {
  String host;
  int port;

  final ValueNotifier<bool> connected = ValueNotifier<bool>(false);
  final ValueNotifier<PicarTelemetry> telemetry =
      ValueNotifier<PicarTelemetry>(const PicarTelemetry());
  final StreamController<ActionFeedback> _feedbackCtrl =
      StreamController<ActionFeedback>.broadcast();

  Stream<ActionFeedback> get feedback => _feedbackCtrl.stream;

  WebSocketChannel? _channel;
  StreamSubscription? _sub;
  Timer? _reconnectTimer;
  Timer? _cmdTimer;
  bool _disposed = false;

  double _driveLinear = 0.0;
  double _driveAngular = 0.0;
  bool _driveActive = false;

  double _armR = 0.0;
  double _armPhi = 0.0;
  double _armZ = 0.0;
  bool _armActive = false;

  PicarClient({required this.host, required this.port});

  Uri streamUri(String camera) => Uri.parse('http://$host:$port/stream/$camera');

  void connect() {
    _reconnectTimer?.cancel();
    _closeSocket();

    final uri = Uri.parse('ws://$host:$port/ws');
    try {
      final ch = WebSocketChannel.connect(uri);
      _channel = ch;
      _sub = ch.stream.listen(
        (raw) {
          if (!connected.value) {
            connected.value = true;
          }
          _handleMessage(raw);
        },
        onError: (_) => _onDisconnected(),
        onDone: _onDisconnected,
        cancelOnError: true,
      );
      _startCommandLoop();
    } catch (_) {
      _onDisconnected();
    }
  }

  void updateEndpoint(String newHost, int newPort) {
    host = newHost.trim();
    port = newPort;
    connect();
  }

  void setDrive(double linear, double angular) {
    _driveLinear = linear.clamp(-1.0, 1.0);
    _driveAngular = angular.clamp(-1.0, 1.0);
    final active = _driveLinear.abs() > 0.01 || _driveAngular.abs() > 0.01;
    if (active || _driveActive) {
      _driveActive = active;
      _send({'type': 'drive', 'linear': _driveLinear, 'angular': _driveAngular});
    }
  }

  void setBrake(bool active) {
    if (active) {
      _driveLinear = 0.0;
      _driveAngular = 0.0;
      _driveActive = false;
    }
    _send({'type': 'brake', 'active': active});
  }

  void setArm(double r, double phi, double z) {
    _armR = r.clamp(-1.0, 1.0);
    _armPhi = phi.clamp(-1.0, 1.0);
    _armZ = z.clamp(-1.0, 1.0);
    final active =
        _armR.abs() > 0.01 || _armPhi.abs() > 0.01 || _armZ.abs() > 0.01;
    if (active || _armActive) {
      _armActive = active;
      _send({'type': 'arm', 'r': _armR, 'phi': _armPhi, 'z': _armZ});
    }
  }

  void triggerAction(String name) {
    _send({'type': 'action', 'name': name});
  }

  void setEstop(bool active) {
    if (active) {
      _driveLinear = 0.0;
      _driveAngular = 0.0;
      _driveActive = false;
      _armR = _armPhi = _armZ = 0.0;
      _armActive = false;
    }
    _send({'type': 'estop', 'active': active});
  }

  void _startCommandLoop() {
    _cmdTimer?.cancel();
    // 20 Hz Keepalive waehrend Stick/Arm bewegt wird (haelt motor_node Watchdog frisch)
    _cmdTimer = Timer.periodic(const Duration(milliseconds: 50), (_) {
      if (!connected.value) return;
      if (_driveActive) {
        _send({'type': 'drive', 'linear': _driveLinear, 'angular': _driveAngular});
      }
      if (_armActive) {
        _send({'type': 'arm', 'r': _armR, 'phi': _armPhi, 'z': _armZ});
      }
    });
  }

  void _handleMessage(dynamic raw) {
    if (raw is! String) return;
    try {
      final map = jsonDecode(raw);
      if (map is! Map<String, dynamic>) return;
      final type = map['type'];
      if (type == 'telemetry') {
        telemetry.value = PicarTelemetry.fromJson(map);
      } else if (type == 'action_result') {
        _feedbackCtrl.add(ActionFeedback(
          name: (map['name'] as String?) ?? '',
          ok: (map['ok'] as bool?) ?? false,
          message: (map['message'] as String?) ?? '',
        ));
      }
    } catch (_) {}
  }

  void _send(Map<String, dynamic> payload) {
    final ch = _channel;
    if (ch == null) return;
    try {
      ch.sink.add(jsonEncode(payload));
    } catch (_) {
      _onDisconnected();
    }
  }

  void _onDisconnected() {
    if (_disposed) return;
    connected.value = false;
    _closeSocket();
    _reconnectTimer?.cancel();
    _reconnectTimer = Timer(const Duration(seconds: 2), () {
      if (!_disposed) connect();
    });
  }

  void _closeSocket() {
    _sub?.cancel();
    _sub = null;
    try {
      _channel?.sink.close();
    } catch (_) {}
    _channel = null;
  }

  void dispose() {
    _disposed = true;
    _reconnectTimer?.cancel();
    _cmdTimer?.cancel();
    setDrive(0.0, 0.0);
    setBrake(false);
    _closeSocket();
    connected.dispose();
    telemetry.dispose();
    _feedbackCtrl.close();
  }
}
