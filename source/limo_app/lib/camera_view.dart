// The robot's camera with the detector's boxes on top (snapshot + detections, about 2 per second).
import 'dart:async';
import 'dart:convert';
import 'dart:ui' as ui;

import 'package:flutter/material.dart';

import 'api.dart';
import 'map_view.dart' show classColor;

/// One detection, in camera image pixels.
class DetBox {
  DetBox(this.cls, this.score, this.cx, this.cy, this.w, this.h);
  final String cls;
  final double score, cx, cy, w, h;

  static DetBox fromJson(Map j) => DetBox('${j['class_id']}', (j['score'] as num).toDouble(), (j['cx'] as num).toDouble(),
      (j['cy'] as num).toDouble(), (j['w'] as num).toDouble(), (j['h'] as num).toDouble());
}

class CameraView extends StatefulWidget {
  const CameraView({super.key, required this.api, this.target, this.period = const Duration(milliseconds: 500)});
  final LimoApi api;
  final String? target; // the class a mission looks for: drawn thicker
  final Duration period;

  @override
  State<CameraView> createState() => _CameraViewState();
}

class _CameraViewState extends State<CameraView> {
  ui.Image? _image;
  List<DetBox> _boxes = [];
  String? _note = 'waiting for the camera…';
  DateTime? _boxesAt;
  Timer? _timer;
  bool _busy = false;

  @override
  void initState() {
    super.initState();
    _poll();
    _timer = Timer.periodic(widget.period, (_) => _poll());
  }

  @override
  void dispose() {
    _timer?.cancel();
    _image?.dispose();
    super.dispose();
  }

  Future<void> _poll() async {
    if (_busy) return; // a slow link: never pile requests up
    _busy = true;
    try {
      final results = await Future.wait([
        widget.api.call('snapshot').then<dynamic>((v) => v, onError: (Object e) => e),
        widget.api.call('detections').then<dynamic>((v) => v, onError: (Object e) => e),
      ]);
      final snap = results[0], det = results[1];
      ui.Image? img;
      if (snap is Map) {
        final codec = await ui.instantiateImageCodec(base64Decode(snap['data'] as String));
        img = (await codec.getNextFrame()).image;
      }
      if (!mounted) {
        img?.dispose();
        return;
      }
      setState(() {
        if (img != null) {
          _image?.dispose();
          _image = img;
          _note = null;
        } else {
          _note = snap is ApiError && snap.notRunning ? 'no camera images (camera not running)' : 'camera: $snap';
        }
        if (det is Map) {
          _boxes = [for (final b in (det['boxes'] as List? ?? const [])) DetBox.fromJson(b as Map)];
          _boxesAt = DateTime.now();
        } else {
          _boxes = [];
        }
      });
    } catch (e) {
      if (mounted) setState(() => _note = 'camera: $e');
    } finally {
      _busy = false;
    }
  }

  @override
  Widget build(BuildContext context) {
    final img = _image;
    final classes = <String, int>{};
    for (final b in _boxes) {
      classes[b.cls] = (classes[b.cls] ?? 0) + 1;
    }
    return Column(mainAxisSize: MainAxisSize.min, crossAxisAlignment: CrossAxisAlignment.stretch, children: [
      ClipRRect(
        borderRadius: BorderRadius.circular(8),
        child: AspectRatio(
          aspectRatio: img == null ? 4 / 3 : img.width / img.height,
          child: Container(
            color: const Color(0xFF222222),
            child: img == null
                ? Center(child: Text(_note ?? '', style: const TextStyle(color: Colors.white70)))
                : CustomPaint(painter: _CameraPainter(img, _boxes, widget.target)),
          ),
        ),
      ),
      Padding(
        padding: const EdgeInsets.only(top: 4),
        child: Text(
          classes.isEmpty
              ? (_boxesAt == null ? 'detector not running' : 'nothing detected')
              : 'sees: ${classes.entries.map((e) => e.value > 1 ? '${e.value} ${e.key}' : e.key).join(', ')}',
          style: Theme.of(context).textTheme.bodySmall,
          overflow: TextOverflow.ellipsis,
        ),
      ),
    ]);
  }
}

class _CameraPainter extends CustomPainter {
  _CameraPainter(this.image, this.boxes, this.target);
  final ui.Image image;
  final List<DetBox> boxes;
  final String? target;

  @override
  void paint(Canvas canvas, Size size) {
    final src = Rect.fromLTWH(0, 0, image.width.toDouble(), image.height.toDouble());
    canvas.drawImageRect(image, src, Offset.zero & size, Paint()..filterQuality = FilterQuality.medium);
    final sx = size.width / image.width, sy = size.height / image.height;
    for (final b in boxes) {
      final isTarget = b.cls == target;
      final colour = isTarget ? const Color(0xFFFFC400) : classColor(b.cls);
      final r = Rect.fromCenter(center: Offset(b.cx * sx, b.cy * sy), width: b.w * sx, height: b.h * sy);
      canvas.drawRect(r, Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = isTarget ? 3.5 : 2
        ..color = colour);
      final tp = TextPainter(
        text: TextSpan(
          text: ' ${b.cls} ${(b.score * 100).round()}% ',
          style: TextStyle(fontSize: 12, color: Colors.white, backgroundColor: colour, fontWeight: FontWeight.w600),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      final y = r.top - tp.height < 0 ? r.top : r.top - tp.height;
      tp.paint(canvas, Offset(r.left.clamp(0, size.width - tp.width), y));
    }
  }

  @override
  bool shouldRepaint(_CameraPainter old) => old.image != image || old.boxes != boxes || old.target != target;
}
