import 'dart:math' as math;

import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

/// Multi-Touch-faehiger virtueller 2D-Joystick.
/// x in [-1, 1] (links = -1, rechts = +1), y in [-1, 1] (vorne/oben = +1, hinten/unten = -1).
class VirtualJoystick extends StatefulWidget {
  final double size;
  final Color accentColor;
  final String label;
  final void Function(double x, double y) onChanged;

  const VirtualJoystick({
    super.key,
    this.size = 164,
    this.accentColor = const Color(0xFF00C2FF),
    this.label = '',
    required this.onChanged,
  });

  @override
  State<VirtualJoystick> createState() => _VirtualJoystickState();
}

class _VirtualJoystickState extends State<VirtualJoystick> {
  Offset _knob = Offset.zero;
  int? _activePointer;

  double get _maxRadius => widget.size * 0.36;

  void _updateFromLocal(Offset localPos) {
    final center = Offset(widget.size / 2, widget.size / 2);
    var delta = localPos - center;
    final dist = delta.distance;
    if (dist > _maxRadius) {
      delta = Offset.fromDirection(delta.direction, _maxRadius);
    }
    setState(() => _knob = delta);

    final nx = (delta.dx / _maxRadius).clamp(-1.0, 1.0);
    final ny = (-delta.dy / _maxRadius).clamp(-1.0, 1.0);
    // Kleine Totzone gegen leichtes Zittern
    final deadX = nx.abs() < 0.06 ? 0.0 : nx;
    final deadY = ny.abs() < 0.06 ? 0.0 : ny;
    widget.onChanged(deadX, deadY);
  }

  void _reset() {
    if (_knob != Offset.zero || _activePointer != null) {
      setState(() {
        _knob = Offset.zero;
        _activePointer = null;
      });
      widget.onChanged(0.0, 0.0);
    }
  }

  @override
  Widget build(BuildContext context) {
    final knobSize = widget.size * 0.36;
    final active = _activePointer != null;

    return Listener(
      behavior: HitTestBehavior.opaque,
      onPointerDown: (e) {
        if (_activePointer != null) return;
        _activePointer = e.pointer;
        HapticFeedback.selectionClick();
        _updateFromLocal(e.localPosition);
      },
      onPointerMove: (e) {
        if (e.pointer != _activePointer) return;
        _updateFromLocal(e.localPosition);
      },
      onPointerUp: (e) {
        if (e.pointer != _activePointer) return;
        _reset();
      },
      onPointerCancel: (e) {
        if (e.pointer != _activePointer) return;
        _reset();
      },
      child: SizedBox(
        width: widget.size,
        height: widget.size,
        child: CustomPaint(
          painter: _JoystickBasePainter(
            accent: widget.accentColor,
            active: active,
            knobOffset: _knob,
          ),
          child: Stack(
            alignment: Alignment.center,
            children: [
              if (widget.label.isNotEmpty)
                Positioned(
                  bottom: 10,
                  child: Text(
                    widget.label,
                    style: const TextStyle(
                      color: Colors.white54,
                      fontSize: 10,
                      fontWeight: FontWeight.w600,
                      letterSpacing: 1.0,
                    ),
                  ),
                ),
              Transform.translate(
                offset: _knob,
                child: Container(
                  width: knobSize,
                  height: knobSize,
                  decoration: BoxDecoration(
                    shape: BoxShape.circle,
                    gradient: RadialGradient(
                      colors: [
                        active ? widget.accentColor : Colors.white70,
                        active
                            ? widget.accentColor.withAlpha(180)
                            : const Color(0xFF394456),
                      ],
                    ),
                    border: Border.all(
                      color: active ? Colors.white : Colors.white38,
                      width: 2,
                    ),
                    boxShadow: [
                      BoxShadow(
                        color: (active ? widget.accentColor : Colors.black)
                            .withAlpha(130),
                        blurRadius: active ? 16 : 8,
                      ),
                    ],
                  ),
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }
}

class _JoystickBasePainter extends CustomPainter {
  final Color accent;
  final bool active;
  final Offset knobOffset;

  _JoystickBasePainter({
    required this.accent,
    required this.active,
    required this.knobOffset,
  });

  @override
  void paint(Canvas canvas, Size size) {
    final center = Offset(size.width / 2, size.height / 2);
    final radius = math.min(size.width, size.height) / 2 - 2;

    canvas.drawCircle(
      center,
      radius,
      Paint()..color = const Color(0xFF0E141F).withAlpha(165),
    );
    canvas.drawCircle(
      center,
      radius,
      Paint()
        ..color = active ? accent.withAlpha(220) : Colors.white24
        ..style = PaintingStyle.stroke
        ..strokeWidth = 2,
    );
    canvas.drawCircle(
      center,
      radius * 0.52,
      Paint()
        ..color = Colors.white12
        ..style = PaintingStyle.stroke
        ..strokeWidth = 1,
    );

    final crossPaint = Paint()
      ..color = Colors.white12
      ..strokeWidth = 1;
    canvas.drawLine(
      Offset(center.dx - radius * 0.75, center.dy),
      Offset(center.dx + radius * 0.75, center.dy),
      crossPaint,
    );
    canvas.drawLine(
      Offset(center.dx, center.dy - radius * 0.75),
      Offset(center.dx, center.dy + radius * 0.75),
      crossPaint,
    );

    if (knobOffset.distance > 4) {
      canvas.drawLine(
        center,
        center + knobOffset,
        Paint()
          ..color = accent.withAlpha(140)
          ..strokeWidth = 3
          ..strokeCap = StrokeCap.round,
      );
    }
  }

  @override
  bool shouldRepaint(covariant _JoystickBasePainter old) =>
      old.active != active || old.knobOffset != knobOffset;
}
