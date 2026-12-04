import 'dart:async';
import 'dart:typed_data';

import 'package:flutter/material.dart';
import 'package:http/http.dart' as http;

/// Reines Dart-MJPEG-Streaming-Widget fuer Android/iOS/Desktop.
/// Sucht direkt nach JPEG SOI (0xFF 0xD8) / EOI (0xFF 0xD9) im HTTP-Bytestrom.
class MjpegView extends StatefulWidget {
  final Uri url;
  final int quarterTurns;
  final BoxFit fit;
  final String label;

  const MjpegView({
    super.key,
    required this.url,
    this.quarterTurns = 0,
    this.fit = BoxFit.cover,
    this.label = 'Kamera',
  });

  @override
  State<MjpegView> createState() => _MjpegViewState();
}

class _MjpegViewState extends State<MjpegView> {
  http.Client? _httpClient;
  StreamSubscription<List<int>>? _sub;
  Timer? _retryTimer;
  Uint8List? _frame;
  String? _statusText;
  bool _disposed = false;

  @override
  void initState() {
    super.initState();
    _connect();
  }

  @override
  void didUpdateWidget(covariant MjpegView oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (oldWidget.url != widget.url) {
      _frame = null;
      _connect();
    }
  }

  Future<void> _connect() async {
    _cleanupStream();
    if (_disposed) return;

    if (mounted) {
      setState(() => _statusText = 'Verbinde ${widget.label}...');
    }

    final client = http.Client();
    _httpClient = client;

    try {
      final req = http.Request('GET', widget.url);
      final res = await client.send(req).timeout(const Duration(seconds: 4));
      if (res.statusCode != 200) {
        _scheduleRetry('HTTP ${res.statusCode}');
        return;
      }

      final buffer = BytesBuilder(copy: false);
      int startIdx = -1;

      _sub = res.stream.listen(
        (chunk) {
          buffer.add(chunk);
          final bytes = buffer.toBytes();
          int offset = 0;

          while (offset < bytes.length - 1) {
            if (startIdx == -1) {
              final soi = _findMarker(bytes, offset, 0xFF, 0xD8);
              if (soi == -1) {
                buffer.clear();
                if (bytes.isNotEmpty && bytes.last == 0xFF) {
                  buffer.add([0xFF]);
                }
                return;
              }
              startIdx = soi;
              offset = soi + 2;
            } else {
              final eoi = _findMarker(bytes, offset, 0xFF, 0xD9);
              if (eoi == -1) {
                if (startIdx > 0) {
                  final tail = Uint8List.sublistView(bytes, startIdx);
                  buffer.clear();
                  buffer.add(tail);
                  startIdx = 0;
                }
                if (buffer.length > 2 * 1024 * 1024) {
                  buffer.clear();
                  startIdx = -1;
                }
                return;
              }

              final jpg = Uint8List.fromList(bytes.sublist(startIdx, eoi + 2));
              if (mounted) {
                setState(() {
                  _frame = jpg;
                  _statusText = null;
                });
              }

              final nextStart = eoi + 2;
              startIdx = -1;
              offset = nextStart;
            }
          }

          if (offset >= bytes.length) {
            buffer.clear();
          } else {
            final rest = Uint8List.sublistView(bytes, offset);
            buffer.clear();
            buffer.add(rest);
          }
        },
        onError: (_) => _scheduleRetry('Stream unterbrochen'),
        onDone: () => _scheduleRetry('Kein Videosignal'),
        cancelOnError: true,
      );
    } catch (_) {
      _scheduleRetry('Warte auf ${widget.label}...');
    }
  }

  int _findMarker(Uint8List data, int from, int b0, int b1) {
    for (int i = from; i < data.length - 1; i++) {
      if (data[i] == b0 && data[i + 1] == b1) {
        return i;
      }
    }
    return -1;
  }

  void _scheduleRetry(String msg) {
    _cleanupStream();
    if (_disposed) return;
    if (mounted) {
      setState(() => _statusText = msg);
    }
    _retryTimer?.cancel();
    _retryTimer = Timer(const Duration(seconds: 2), () {
      if (!_disposed) _connect();
    });
  }

  void _cleanupStream() {
    _retryTimer?.cancel();
    _sub?.cancel();
    _sub = null;
    _httpClient?.close();
    _httpClient = null;
  }

  @override
  void dispose() {
    _disposed = true;
    _cleanupStream();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    if (_frame == null) {
      return Container(
        color: const Color(0xFF0E131B),
        alignment: Alignment.center,
        child: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            const Icon(Icons.videocam_off_rounded, size: 42, color: Colors.white38),
            const SizedBox(height: 10),
            Text(
              _statusText ?? 'Warte auf Stream...',
              style: const TextStyle(color: Colors.white60, fontSize: 13),
            ),
          ],
        ),
      );
    }

    final turns = ((widget.quarterTurns % 4) + 4) % 4;
    return Container(
      color: const Color(0xFF0E131B),
      width: double.infinity,
      height: double.infinity,
      child: RotatedBox(
        quarterTurns: turns,
        child: Image.memory(
          _frame!,
          fit: turns.isOdd ? BoxFit.contain : widget.fit,
          gaplessPlayback: true,
          width: double.infinity,
          height: double.infinity,
        ),
      ),
    );
  }
}
