import 'dart:convert';
import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:limo_app/map_view.dart';
import 'package:limo_app/model.dart';

void main() {
  test('map cells decode and walls hide their scattered pixels', () {
    // 4 x 3 grid: row 0 free, row 1 occupied (a wall along y = 0.15), row 2 unknown
    final cells = [0, 0, 0, 0, 100, 100, 100, 100, 255, 255, 255, 255];
    final grid = MapGrid.fromJson({
      'version': 1, 'width': 4, 'height': 3, 'resolution': 0.1, 'origin_x': 0.0, 'origin_y': 0.0,
      'cells': base64Encode(ZLibCodec().encode(cells)),
    });
    expect(grid.at(0.05, 0.15), 100);
    expect(grid.at(5, 5), 255);
    final px = grid.pixels([Wall(0, 0.15, 0.4, 0.15)]);
    // top image row is the unknown row: transparent
    expect(px[3], 0);
    // middle row is drawn as free (the wall line is painted on top instead of the pixels)
    expect(px[(1 * 4) * 4], 250);
    final noWall = grid.pixels([]);
    expect(noWall[(1 * 4) * 4], 120); // occupied, not explained by a wall: drawn dark
  });

  test('map frame puts north up', () {
    final f = MapFrame(-1, -2, 3, 2);
    expect(f.toCanvas(-1, 2), Offset.zero);
    final (x, y) = f.toMap(f.toCanvas(1.5, -0.5));
    expect(x, closeTo(1.5, 1e-9));
    expect(y, closeTo(-0.5, 1e-9));
  });

  test('distance to a wall segment', () {
    final w = Wall(0, 0, 2, 0);
    expect(w.distanceTo(1, 0.3), closeTo(0.3, 1e-9));
    expect(w.distanceTo(3, 0), closeTo(1, 1e-9));
  });
}
