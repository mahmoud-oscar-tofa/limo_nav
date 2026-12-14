// The map: free space, straight walls as lines, objects to tap, the robot.
import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:flutter/material.dart';

import 'model.dart';

const double pxPerM = 60; // drawing scale before zooming

/// Map metres <-> canvas pixels: x to the right, y up (north up), origin at the grid's corner.
class MapFrame {
  MapFrame(this.minX, this.minY, this.maxX, this.maxY);
  final double minX, minY, maxX, maxY;

  Size get size => Size((maxX - minX) * pxPerM, (maxY - minY) * pxPerM);
  Offset toCanvas(double x, double y) => Offset((x - minX) * pxPerM, (maxY - y) * pxPerM);
  (double, double) toMap(Offset p) => (minX + p.dx / pxPerM, maxY - p.dy / pxPerM);

  static MapFrame of(MapGrid? grid, List<Wall> walls, RobotPose? pose) {
    if (grid != null) return MapFrame(grid.originX, grid.originY, grid.maxX, grid.maxY);
    final xs = [for (final w in walls) ...[w.x1, w.x2], if (pose != null) pose.x];
    final ys = [for (final w in walls) ...[w.y1, w.y2], if (pose != null) pose.y];
    if (xs.isEmpty) return MapFrame(-5, -5, 5, 5);
    return MapFrame(xs.reduce(math.min) - 1, ys.reduce(math.min) - 1, xs.reduce(math.max) + 1, ys.reduce(math.max) + 1);
  }
}

/// A colour per object class, always the same for the same class.
Color classColor(String cls) {
  const palette = [
    Color(0xFF2A6FDB), Color(0xFFD9822B), Color(0xFF2E9E6A), Color(0xFFB54AC4),
    Color(0xFFC94A4A), Color(0xFF1C9AAA), Color(0xFF8A6D3B), Color(0xFF5C6BC0),
  ];
  return palette[cls.codeUnits.fold<int>(0, (a, c) => (a * 31 + c) & 0x7fffffff) % palette.length];
}

class MapPainter extends CustomPainter {
  MapPainter({
    required this.frame,
    required this.image,
    required this.walls,
    required this.objects,
    required this.pose,
    required this.selected,
    required this.goal,
    required this.scale,
  });

  final MapFrame frame;
  final ui.Image? image;
  final List<Wall> walls;
  final List<MapObject> objects;
  final RobotPose? pose;
  final String? selected;
  final (double, double)? goal;
  final double scale; // current zoom, so lines and labels keep their size on screen

  @override
  void paint(Canvas canvas, Size size) {
    canvas.drawRect(Offset.zero & size, Paint()..color = const Color(0xFFE4E2DC));
    if (image != null) {
      paintImage(canvas: canvas, rect: Offset.zero & size, image: image!, filterQuality: FilterQuality.none);
    }
    final wallPaint = Paint()
      ..color = const Color(0xFF2B2B2B)
      ..strokeWidth = 0.1 * pxPerM
      ..strokeCap = StrokeCap.square;
    for (final w in walls) {
      canvas.drawLine(frame.toCanvas(w.x1, w.y1), frame.toCanvas(w.x2, w.y2), wallPaint);
    }
    for (final o in objects) {
      final c = frame.toCanvas(o.x, o.y);
      final r = math.max(o.size / 2 * pxPerM, 9 / scale);
      final colour = classColor(o.cls);
      canvas.drawCircle(c, r, Paint()..color = colour.withValues(alpha: 0.85));
      if (o.id == selected) {
        canvas.drawCircle(c, r + 5 / scale, Paint()
          ..style = PaintingStyle.stroke
          ..strokeWidth = 3 / scale
          ..color = const Color(0xFF111111));
      }
      _label(canvas, o.cls, c + Offset(0, r + 3 / scale), colour);
    }
    if (goal != null) {
      final g = frame.toCanvas(goal!.$1, goal!.$2);
      final p = Paint()
        ..color = const Color(0xFF111111)
        ..strokeWidth = 2.5 / scale;
      canvas.drawLine(g - Offset(8 / scale, 8 / scale), g + Offset(8 / scale, 8 / scale), p);
      canvas.drawLine(g - Offset(8 / scale, -8 / scale), g + Offset(8 / scale, -8 / scale), p);
    }
    if (pose != null) {
      final c = frame.toCanvas(pose!.x, pose!.y);
      canvas.save();
      canvas.translate(c.dx, c.dy);
      canvas.rotate(-pose!.yaw); // canvas y points down
      final body = Rect.fromCenter(center: Offset.zero, width: 0.322 * pxPerM, height: 0.22 * pxPerM);
      canvas.drawRRect(RRect.fromRectAndRadius(body, Radius.circular(0.03 * pxPerM)),
          Paint()..color = const Color(0xFFE8A317));
      final nose = Path()
        ..moveTo(0.2 * pxPerM, 0)
        ..lineTo(0.05 * pxPerM, -0.08 * pxPerM)
        ..lineTo(0.05 * pxPerM, 0.08 * pxPerM)
        ..close();
      canvas.drawPath(nose, Paint()..color = const Color(0xFF111111));
      canvas.restore();
    }
  }

  void _label(Canvas canvas, String text, Offset at, Color colour) {
    final tp = TextPainter(
      text: TextSpan(
        text: text,
        style: TextStyle(fontSize: 12 / scale, color: const Color(0xFF1A1A1A), fontWeight: FontWeight.w600),
      ),
      textDirection: TextDirection.ltr,
    )..layout();
    tp.paint(canvas, at - Offset(tp.width / 2, 0));
  }

  @override
  bool shouldRepaint(MapPainter old) => true;
}

/// The map with pan and zoom. Tap an object to select it; long-press free space to pick a point.
class MapView extends StatefulWidget {
  const MapView({
    super.key,
    required this.grid,
    required this.walls,
    required this.objects,
    required this.pose,
    required this.selected,
    required this.goal,
    required this.onObject,
    required this.onPoint,
    this.bottomInset = 0,
  });

  final MapGrid? grid;
  final List<Wall> walls;
  final List<MapObject> objects;
  final RobotPose? pose;
  final String? selected;
  final (double, double)? goal;
  final ValueChanged<MapObject?> onObject;
  final void Function(double x, double y) onPoint;
  final double bottomInset; // px at the bottom covered by other widgets (the panel)

  @override
  State<MapView> createState() => _MapViewState();
}

class _MapViewState extends State<MapView> {
  final _zoom = TransformationController();
  ui.Image? _image;
  int? _imageVersion;
  int _wallsHash = 0;

  @override
  void initState() {
    super.initState();
    _zoom.addListener(() => setState(() {}));
  }

  @override
  void didUpdateWidget(MapView old) {
    super.didUpdateWidget(old);
    _render();
  }

  @override
  void didChangeDependencies() {
    super.didChangeDependencies();
    _render();
  }

  /// The grid as an image, made again only when the map or the walls change.
  void _render() {
    final g = widget.grid;
    final wallsHash = Object.hashAll(widget.walls.map((w) => Object.hash(w.x1, w.y1, w.x2, w.y2)));
    if (g == null || (g.version == _imageVersion && wallsHash == _wallsHash)) return;
    _imageVersion = g.version;
    _wallsHash = wallsHash;
    ui.decodeImageFromPixels(g.pixels(widget.walls), g.width, g.height, ui.PixelFormat.rgba8888, (img) {
      if (mounted) setState(() => _image = img);
    });
  }

  Size? _fittedTo; // map size the view was last fitted to

  /// Zoom and centre so the whole map fills the view, when the map first comes or grows a lot.
  void _fit(Size map, Size view) {
    final last = _fittedTo;
    if (last != null && map.width <= last.width * 1.3 && map.height <= last.height * 1.3) return;
    _fittedTo = map;
    final h = math.max(view.height - widget.bottomInset, view.height * 0.4);
    final s = 0.92 * math.min(view.width / map.width, h / map.height);
    final dx = (view.width - map.width * s) / 2, dy = (h - map.height * s) / 2;
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (mounted) _zoom.value = Matrix4.identity()..translateByDouble(dx, dy, 0, 1)..scaleByDouble(s, s, 1, 1);
    });
  }

  @override
  Widget build(BuildContext context) {
    final frame = MapFrame.of(widget.grid, widget.walls, widget.pose);
    final scale = _zoom.value.getMaxScaleOnAxis();
    return LayoutBuilder(builder: (context, box) {
      if (widget.grid != null || widget.walls.isNotEmpty) _fit(frame.size, box.biggest);
      return _viewer(frame, scale);
    });
  }

  Widget _viewer(MapFrame frame, double scale) {
    return InteractiveViewer(
      transformationController: _zoom,
      constrained: false,
      minScale: 0.1,
      maxScale: 8,
      boundaryMargin: const EdgeInsets.all(400),
      child: GestureDetector(
        onTapUp: (d) => widget.onObject(_objectAt(frame, d.localPosition, scale)),
        onLongPressStart: (d) {
          final (x, y) = frame.toMap(d.localPosition);
          widget.onPoint(x, y);
        },
        child: CustomPaint(
          size: frame.size,
          painter: MapPainter(
            frame: frame,
            image: _image,
            walls: widget.walls,
            objects: widget.objects,
            pose: widget.pose,
            selected: widget.selected,
            goal: widget.goal,
            scale: scale,
          ),
        ),
      ),
    );
  }

  MapObject? _objectAt(MapFrame frame, Offset p, double scale) {
    MapObject? best;
    var bestD = 24 / scale; // finger-sized
    for (final o in widget.objects) {
      final d = (frame.toCanvas(o.x, o.y) - p).distance - o.size / 2 * pxPerM;
      if (d < bestD) {
        best = o;
        bestD = d;
      }
    }
    return best;
  }
}
