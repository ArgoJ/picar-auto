import 'package:flutter/material.dart';
import 'package:web/web.dart' as web;

/// Web-Implementierung (Chrome/Edge): nutzt ein natives HTML <img>-Element,
/// das endlose multipart/x-mixed-replace MJPEG-Streams direkt ohne Pufferung darstellt.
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
  web.HTMLImageElement? _img;

  @override
  void didUpdateWidget(covariant MjpegView oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (oldWidget.url != widget.url && _img != null) {
      _img!.src = '';
      _img!.src = widget.url.toString();
    }
    if (oldWidget.fit != widget.fit && _img != null) {
      _img!.style.objectFit = widget.fit == BoxFit.contain ? 'contain' : 'cover';
    }
  }

  @override
  void dispose() {
    // Beendet den offenen HTTP-MJPEG-Stream sofort beim Kamerawechsel / Schliessen
    _img?.src = '';
    _img = null;
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final cssFit = widget.fit == BoxFit.contain ? 'contain' : 'cover';
    return Container(
      color: const Color(0xFF0E131B),
      child: RotatedBox(
        quarterTurns: widget.quarterTurns % 4,
        child: IgnorePointer(
          child: HtmlElementView.fromTagName(
            tagName: 'img',
            onElementCreated: (Object element) {
              final img = element as web.HTMLImageElement;
              _img = img;
              img.src = widget.url.toString();
              img.alt = widget.label;
              img.style.width = '100%';
              img.style.height = '100%';
              img.style.objectFit = cssFit;
              img.style.backgroundColor = '#0E131B';
              img.style.border = 'none';
              img.style.display = 'block';
              img.style.pointerEvents = 'none';
            },
          ),
        ),
      ),
    );
  }
}
