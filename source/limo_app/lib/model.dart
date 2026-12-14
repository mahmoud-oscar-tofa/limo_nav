// What the app shows, parsed from the server's JSON. Coordinates are metres in the map frame.
import 'dart:convert';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:archive/archive.dart';

class RobotPose {
  RobotPose(this.x, this.y, this.yaw);
  final double x, y, yaw;

  static RobotPose? fromJson(dynamic j) => j is Map
      ? RobotPose((j['x'] as num).toDouble(), (j['y'] as num).toDouble(), (j['yaw'] as num).toDouble())
      : null;
}

class MapObject {
  MapObject(this.id, this.cls, this.x, this.y, this.size, this.score);
  final String id, cls;
  final double x, y, size, score;

  static MapObject fromJson(Map j) => MapObject('${j['id']}', '${j['class_id']}', (j['x'] as num).toDouble(),
      (j['y'] as num).toDouble(), ((j['size'] ?? 0.3) as num).toDouble(), ((j['score'] ?? 0) as num).toDouble());
}

/// One straight wall: limo_nav2 replaces slam_toolbox's scattered wall pixels with these.
class Wall {
  Wall(this.x1, this.y1, this.x2, this.y2);
  final double x1, y1, x2, y2;

  double distanceTo(double x, double y) {
    final dx = x2 - x1, dy = y2 - y1;
    final len2 = dx * dx + dy * dy;
    final t = len2 == 0 ? 0.0 : (((x - x1) * dx + (y - y1) * dy) / len2).clamp(0.0, 1.0);
    final px = x1 + t * dx, py = y1 + t * dy;
    return math.sqrt((x - px) * (x - px) + (y - py) * (y - py));
  }
}

/// The occupancy grid: one byte per cell, row 0 at origin_y (0-100 occupied %, 255 unknown).
class MapGrid {
  MapGrid(this.version, this.width, this.height, this.resolution, this.originX, this.originY, this.cells);
  final int version, width, height;
  final double resolution, originX, originY;
  final Uint8List cells;

  double get maxX => originX + width * resolution;
  double get maxY => originY + height * resolution;

  static MapGrid fromJson(Map j) {
    final raw = ZLibDecoder().decodeBytes(base64Decode(j['cells'] as String));
    return MapGrid(j['version'] as int, j['width'] as int, j['height'] as int, (j['resolution'] as num).toDouble(),
        (j['origin_x'] as num).toDouble(), (j['origin_y'] as num).toDouble(), Uint8List.fromList(raw));
  }

  int at(double x, double y) {
    final i = ((x - originX) / resolution).floor(), j = ((y - originY) / resolution).floor();
    if (i < 0 || j < 0 || i >= width || j >= height) return 255;
    return cells[j * width + i];
  }

  /// RGBA pixels, top row first (north up): free light, unknown clear, occupied cells only where no
  /// straight wall explains them (furniture, boxes), so the walls are drawn as lines on top.
  Uint8List pixels(List<Wall> walls, {double wallBand = 0.08}) {
    final out = Uint8List(width * height * 4);
    for (var j = 0; j < height; j++) {
      final row = height - 1 - j;
      for (var i = 0; i < width; i++) {
        final v = cells[j * width + i];
        final k = (row * width + i) * 4;
        if (v == 255) continue;
        if (v < 50) {
          out[k] = 255;
          out[k + 1] = 255;
          out[k + 2] = 255;
          out[k + 3] = 255;
          continue;
        }
        final x = originX + (i + 0.5) * resolution, y = originY + (j + 0.5) * resolution;
        final onWall = walls.any((w) => w.distanceTo(x, y) <= wallBand);
        out[k] = onWall ? 255 : 90;
        out[k + 1] = onWall ? 255 : 86;
        out[k + 2] = onWall ? 255 : 80;
        out[k + 3] = 255;
      }
    }
    return out;
  }
}

class Status {
  String name = '';
  bool estop = false;
  String? localization; // searching, turning, localized, lost, ambiguous; null: not running
  String locText = '';
  String? mission; // IDLE, COMMAND, SEARCH, ..., ARRIVED, FAILED; null: not running
  Map? result;
  String? heard;
}

/// The LiDAR returns of a live() scan as (x, y) in the map, from where the LiDAR was (pose_map).
List<(double, double)> scanInMap(Map? scan) {
  final pose = scan?['pose_map'];
  if (scan == null || pose is! Map) return const [];
  final px = (pose['x'] as num).toDouble(), py = (pose['y'] as num).toDouble(), pyaw = (pose['yaw'] as num).toDouble();
  final a0 = (scan['angle_min'] as num).toDouble(), inc = (scan['angle_increment'] as num).toDouble();
  final rmax = ((scan['range_max'] ?? 12) as num).toDouble();
  final out = <(double, double)>[];
  final ranges = scan['ranges'] as List;
  for (var i = 0; i < ranges.length; i++) {
    final r = ranges[i];
    if (r == null || (r as num) >= rmax) continue;
    final a = pyaw + a0 + i * inc;
    out.add((px + r * math.cos(a), py + r * math.sin(a)));
  }
  return out;
}
