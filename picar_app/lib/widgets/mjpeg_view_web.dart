import 'package:flutter/material.dart';
import 'package:web/web.dart' as web;

/// Web-Implementierung (Chrome/Edge): nutzt ein natives HTML <img>-Element
/// mit direkter CSS-Rotation (0° / 90° / 180° / 270°) fuer zuverlaessige
/// 90-Grad-Schritte bei endlosen multipart/x-mixed-replace MJPEG-Streams.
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
  double _boxW = 0;
  double _boxH = 0;

  int get _turns => ((widget.quarterTurns % 4) + 4) % 4;

  void _applyStyle() {
    final img = _img;
    if (img == null) return;
    final turns = _turns;
    final odd = turns.isOdd;
    final imgW = odd ? _boxH : _boxW;
    final imgH = odd ? _boxW : _boxH;
    final cssFit = (odd || widget.fit == BoxFit.contain) ? 'contain' : 'cover';

    img.style.position = 'absolute';
    img.style.left = '50%';
    img.style.top = '50%';
    img.style.width = imgW > 0 ? '${imgW.toStringAsFixed(1)}px' : '100%';
    img.style.height = imgH > 0 ? '${imgH.toStringAsFixed(1)}px' : '100%';
    img.style.transform = 'translate(-50%, -50%) rotate(${turns * 90}deg)';
    img.style.objectFit = cssFit;
  }

  @override
  void didUpdateWidget(covariant MjpegView oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (oldWidget.url != widget.url && _img != null) {
      _img!.src = '';
      _img!.src = widget.url.toString();
    }
    if (oldWidget.quarterTurns != widget.quarterTurns ||
        oldWidget.fit != widget.fit) {
      _applyStyle();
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
    return LayoutBuilder(
      builder: (_, constraints) {
        _boxW = constraints.maxWidth.isFinite ? constraints.maxWidth : 0;
        _boxH = constraints.maxHeight.isFinite ? constraints.maxHeight : 0;
        _applyStyle();
        return Container(
          color: const Color(0xFF0E131B),
          child: IgnorePointer(
            child: HtmlElementView.fromTagName(
              tagName: 'div',
              onElementCreated: (Object element) {
                final div = element as web.HTMLDivElement;
                div.style.width = '100%';
                div.style.height = '100%';
                div.style.position = 'relative';
                div.style.overflow = 'hidden';
                div.style.backgroundColor = '#0E131B';
                div.style.pointerEvents = 'none';

                final img = web.document.createElement('img') as web.HTMLImageElement;
                _img = img;
                img.src = widget.url.toString();
                img.alt = widget.label;
                img.style.backgroundColor = '#0E131B';
                img.style.border = 'none';
                img.style.display = 'block';
                img.style.pointerEvents = 'none';
                _applyStyle();
                div.appendChild(img);
              },
            ),
          ),
        );
      },
    );
  }
}
