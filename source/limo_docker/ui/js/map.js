// The map on a canvas: floor, walls, objects, LiDAR and robot, in metres. Drag to move, wheel to zoom,
// click an object, or any spot, to pick it.

import { getMap } from "./api.js";

const PATH_CLEAR = 0.4;     // m from the middle of the robot to anything: an open pathway (green)

export const COLORS = {
  red: "#d33", orange: "#f08020", yellow: "#e8c020", green: "#2e9b4f", blue: "#2f6fd0", purple: "#7d4bc0",
  pink: "#ec7fb0", brown: "#8a5a35", black: "#222", grey: "#999", white: "#fff",
};

export class MapView {
  constructor(canvas, onPick) {
    this.canvas = canvas;
    this.g = canvas.getContext("2d");
    this.onPick = onPick;
    this.view = { x: 0, y: 0, scale: 60 };      // middle of the canvas (m), pixels per metre
    this.map = null;                            // {version, width, ..., picture}
    this.obstacles = null;                      // the same, of what it drives around
    this.showObstacles = false;
    this.showPaths = false;                     // "Keep to open space": the open pathways in green
    this.paths = null;                          // their picture {picture, origin_x, ...}
    this.padding = 0.05;                        // m Nav2 keeps from everything ("Distance to walls")
    this.objects = [];
    this.sureness = 1;                          // unsure objects (sure: false) are drawn from this score up
    this.scan = null;
    this.robot = null;
    this.start = null;
    this.picked = null;                         // id of an object
    this.spot = null;                           // or a point {x, y}
    this.route = null;                          // {live, points}: the way it drives, or would drive
    this.sure = true;                           // the robot knows where it is
    this.showLidar = true;
    this.follow = false;
    this.dirty = true;
    new ResizeObserver(() => this.resize()).observe(canvas);
    matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => this.paint());
    this.controls();
    const frame = () => { if (this.dirty) this.draw(); requestAnimationFrame(frame); };
    requestAnimationFrame(frame);
  }

  shown() {        // the sure objects, and the unsure ones from the slider's sureness up
    return this.objects.filter((o) => o.sure !== false || (this.sureness < 1 && o.score >= this.sureness));
  }

  set(values) {
    const repad = "padding" in values && values.padding !== this.padding;
    const repath = "showPaths" in values && values.showPaths !== this.showPaths;
    Object.assign(this, values);
    if (repad) this.paintHalo();
    if (repad || repath) this.paintPaths();
    if (repath) this.loadObstacles();
    if (!this.sure && values.robot) this.robot = this.lastSure || this.robot;
    if (this.sure) this.lastSure = this.robot;
    if (this.follow && this.robot) Object.assign(this.view, { x: this.robot.x, y: this.robot.y });
    this.dirty = true;
  }

  async load() {
    if (this.loading) { this.again = true; return; }
    this.loading = true;
    try {
      const map = await getMap(this.map?.version || 0);
      if (map) {
        // another map, or another piece of it (parts that are not joined yet lie far away)
        const jumped = !this.map || Math.abs(map.origin_x - this.map.origin_x) > 30;
        this.map = map;
        this.paint();
        if (jumped) this.fit();
      }
    } catch { /* the next change tries again */ } finally {
      this.loading = false;
    }
    if (this.again) { this.again = false; this.load(); }
  }

  async loadObstacles() {
    if (!this.showObstacles && !this.showPaths) return;
    if (this.loadingObstacles) { this.obstaclesAgain = true; return; }
    this.loadingObstacles = true;
    try {
      const map = await getMap(this.obstacles?.version || 0, "obstacles");
      if (map) { this.obstacles = map; this.paint(); }
    } catch { /* the next change tries again */ } finally {
      this.loadingObstacles = false;
    }
    if (this.obstaclesAgain) { this.obstaclesAgain = false; this.loadObstacles(); }
  }

  paint() {
    this.dirty = true;
    if (this.map) {
      this.paintLayer(this.map, "--floor", "--floor");
      const { width, cells, resolution: res, origin_x: x0, origin_y: y0 } = this.map;
      this.map.points = [];                                   // what the LiDAR measured, drawn as dots
      cells.forEach((v, i) => {
        if (v < 65 || v === 255) return;
        this.map.points.push([x0 + (i % width + 0.5) * res, y0 + (Math.floor(i / width) + 0.5) * res]);
      });
    }
    if (this.obstacles) {
      this.paintLayer(this.obstacles, null, "--danger");
      this.paintHalo();
    }
    this.paintPaths();
  }

  // The open pathways: known floor at least PATH_CLEAR m (plus the padding) from anything, where Nav2 with
  // "Keep to open space" likes to drive. From the map Nav2 plans on (chair legs and closed gaps in it).
  paintPaths() {
    this.dirty = true;
    const m = this.obstacles || this.map;
    if (!this.showPaths || !m) { this.paths = null; return; }
    const { width: w, height: h, cells, resolution: res } = m;
    // distance to the nearest obstacle cell, in cells: two passes, each looks at the neighbours already done
    const d = new Float32Array(w * h);
    for (let i = 0; i < w * h; i++) d[i] = cells[i] >= 65 && cells[i] !== 255 ? 0 : 1e9;
    const D = Math.SQRT2;
    for (let r = 0; r < h; r++) {
      for (let c = 0; c < w; c++) {
        const i = r * w + c;
        if (c > 0) d[i] = Math.min(d[i], d[i - 1] + 1);
        if (r > 0) {
          d[i] = Math.min(d[i], d[i - w] + 1);
          if (c > 0) d[i] = Math.min(d[i], d[i - w - 1] + D);
          if (c < w - 1) d[i] = Math.min(d[i], d[i - w + 1] + D);
        }
      }
    }
    for (let r = h - 1; r >= 0; r--) {
      for (let c = w - 1; c >= 0; c--) {
        const i = r * w + c;
        if (c < w - 1) d[i] = Math.min(d[i], d[i + 1] + 1);
        if (r < h - 1) {
          d[i] = Math.min(d[i], d[i + w] + 1);
          if (c < w - 1) d[i] = Math.min(d[i], d[i + w + 1] + D);
          if (c > 0) d[i] = Math.min(d[i], d[i + w - 1] + D);
        }
      }
    }
    const k = (PATH_CLEAR + this.padding) / res;
    const hex = getComputedStyle(this.canvas).getPropertyValue("--main").trim();
    const rgb = [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
    const image = new ImageData(w, h);
    for (let r = 0; r < h; r++) {
      for (let c = 0; c < w; c++) {
        const i = r * w + c;
        if (cells[i] >= 65 || d[i] < k) continue;           // obstacle, unknown (255) or too close
        const p = ((h - 1 - r) * w + c) * 4;
        image.data.set(rgb, p);
        image.data[p + 3] = 255;
      }
    }
    const picture = document.createElement("canvas");
    picture.width = w;
    picture.height = h;
    picture.getContext("2d").putImageData(image, 0, 0);
    this.paths = { picture, width: w, height: h, resolution: res, origin_x: m.origin_x, origin_y: m.origin_y };
  }

  // The padding around everything it drives around: the obstacle cells grown by this.padding. Gaps the
  // "Narrowest gap" closes are already obstacles in this layer (live_map), so both sliders show here.
  paintHalo() {
    this.dirty = true;
    const m = this.obstacles;
    if (!m) return;
    const { width: w, height: h, cells, resolution: res } = m;
    const k = this.padding > 0 ? Math.max(1, Math.round(this.padding / res)) : 0;
    if (!k) { m.halo = null; return; }
    const hex = getComputedStyle(this.canvas).getPropertyValue("--warn").trim();
    const rgb = [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
    const image = new ImageData(w, h), disc = [];
    for (let dr = -k; dr <= k; dr++) for (let dc = -k; dc <= k; dc++) if (dr * dr + dc * dc <= k * k) disc.push([dr, dc]);
    for (let row = 0; row < h; row++) {
      for (let col = 0; col < w; col++) {
        const v = cells[row * w + col];
        if (v < 65 || v === 255) continue;
        for (const [dr, dc] of disc) {
          const r = row + dr, c = col + dc;
          if (r < 0 || r >= h || c < 0 || c >= w) continue;
          const i = ((h - 1 - r) * w + c) * 4;
          image.data.set(rgb, i);
          image.data[i + 3] = 255;
        }
      }
    }
    const picture = document.createElement("canvas");
    picture.width = w;
    picture.height = h;
    picture.getContext("2d").putImageData(image, 0, 0);
    m.halo = picture;
  }

  // the cells as a picture, one pixel per cell, north up. No floor colour: see-through
  paintLayer(map, floorColor, wallColor) {
    const { width: w, height: h, cells } = map;
    const rgb = (name) => {
      const hex = getComputedStyle(this.canvas).getPropertyValue(name).trim();
      return [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
    };
    const floor = floorColor && rgb(floorColor), wall = rgb(wallColor);
    const image = new ImageData(w, h);
    for (let row = 0; row < h; row++) {
      for (let col = 0; col < w; col++) {
        const v = cells[row * w + col];
        if (v === 255 || (v < 65 && !floor)) continue;        // unknown: see-through
        const i = ((h - 1 - row) * w + col) * 4;
        image.data.set(v >= 65 ? wall : floor, i);
        image.data[i + 3] = 255;
      }
    }
    const picture = document.createElement("canvas");
    picture.width = w;
    picture.height = h;
    picture.getContext("2d").putImageData(image, 0, 0);
    map.picture = picture;
  }

  fit() {
    if (!this.map) return;
    const m = this.map, box = this.canvas.getBoundingClientRect();
    let c0 = m.width, c1 = 0, r0 = m.height, r1 = 0;          // only the known part
    for (let i = 0; i < m.cells.length; i++) {
      if (m.cells[i] === 255) continue;
      const c = i % m.width, r = (i / m.width) | 0;
      c0 = Math.min(c0, c); c1 = Math.max(c1, c); r0 = Math.min(r0, r); r1 = Math.max(r1, r);
    }
    if (c1 < c0) return;
    const w = (c1 - c0 + 1) * m.resolution, h = (r1 - r0 + 1) * m.resolution;
    this.view = {
      x: m.origin_x + c0 * m.resolution + w / 2,
      y: m.origin_y + r0 * m.resolution + h / 2,
      scale: Math.max(8, Math.min(200, 0.9 * Math.min(box.width / w, box.height / h))),
    };
    this.dirty = true;
  }

  resize() {
    const box = this.canvas.getBoundingClientRect(), ratio = devicePixelRatio || 1;
    this.canvas.width = box.width * ratio;
    this.canvas.height = box.height * ratio;
    this.dirty = true;
  }

  // canvas pixels (CSS) -> metres
  toMap(px, py) {
    const box = this.canvas.getBoundingClientRect(), v = this.view;
    return { x: v.x + (px - box.width / 2) / v.scale, y: v.y - (py - box.height / 2) / v.scale };
  }

  controls() {
    let from = null, moved = 0;
    this.canvas.addEventListener("pointerdown", (e) => {
      this.canvas.setPointerCapture(e.pointerId);
      from = { x: e.offsetX, y: e.offsetY };
      moved = 0;
    });
    this.canvas.addEventListener("pointermove", (e) => {
      if (!from) return;
      const dx = e.offsetX - from.x, dy = e.offsetY - from.y;
      moved += Math.abs(dx) + Math.abs(dy);
      this.view.x -= dx / this.view.scale;
      this.view.y += dy / this.view.scale;
      from = { x: e.offsetX, y: e.offsetY };
      this.dirty = true;
    });
    this.canvas.addEventListener("pointerup", (e) => {
      from = null;
      if (moved > 5) return;
      const p = this.toMap(e.offsetX, e.offsetY);
      const reach = 18 / this.view.scale;
      let best = null, nearest = Infinity;
      for (const o of this.shown()) {
        const d = Math.hypot(o.x - p.x, o.y - p.y);
        if (d <= Math.max(reach, o.size / 2) && d < nearest) { best = o; nearest = d; }
      }
      this.onPick(best ? { object: best } : { point: p });
    });
    this.canvas.addEventListener("pointercancel", () => { from = null; });
    this.canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      const before = this.toMap(e.offsetX, e.offsetY);
      this.view.scale = Math.max(5, Math.min(400, this.view.scale * Math.exp(-e.deltaY / 500)));
      const after = this.toMap(e.offsetX, e.offsetY);
      this.view.x += before.x - after.x;
      this.view.y += before.y - after.y;
      this.dirty = true;
    }, { passive: false });
  }

  // What is left of the route, from the robot on: dashed while it is only a proposal
  drawRoute(X, Y, color) {
    const { g, robot } = this;
    let { points } = this.route;
    if (robot) {
      let next = 0, nearest = Infinity;
      points.forEach(([x, y], i) => {
        const d = Math.hypot(x - robot.x, y - robot.y);
        if (d < nearest) { next = i; nearest = d; }
      });
      points = [[robot.x, robot.y], ...points.slice(next)];
    }
    g.strokeStyle = g.fillStyle = color;
    g.lineWidth = 4;
    g.lineJoin = "round";
    g.setLineDash(this.route.live ? [] : [10, 8]);
    g.beginPath();
    for (const [x, y] of points) g.lineTo(X(x), Y(y));
    g.stroke();
    g.setLineDash([]);
    const [x, y] = points.at(-1);
    g.beginPath();
    g.arc(X(x), Y(y), 6, 0, 2 * Math.PI);
    g.fill();
  }

  draw() {
    this.dirty = false;
    const { g, canvas, view } = this, ratio = devicePixelRatio || 1;
    const css = getComputedStyle(canvas), color = (name) => css.getPropertyValue(name).trim();
    const s = view.scale, w = canvas.width / ratio, h = canvas.height / ratio;
    const X = (x) => w / 2 + (x - view.x) * s, Y = (y) => h / 2 - (y - view.y) * s;
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.clearRect(0, 0, w, h);

    for (const m of [this.map, this.showPaths && this.paths, this.showObstacles && this.obstacles]) {
      if (!m?.picture) continue;
      g.imageSmoothingEnabled = false;
      const size = [m.width * m.resolution, m.height * m.resolution];
      if (m !== this.map && m.halo) {           // the padding first, under the obstacles
        g.globalAlpha = 0.25;
        g.drawImage(m.halo, X(m.origin_x), Y(m.origin_y + size[1]), size[0] * s, size[1] * s);
      }
      g.globalAlpha = m === this.map ? 1 : m === this.paths ? 0.3 : 0.45;
      g.drawImage(m.picture, X(m.origin_x), Y(m.origin_y + size[1]), size[0] * s, size[1] * s);
      g.globalAlpha = 1;
    }

    if (this.map) {
      const dot = Math.max(2, 0.6 * this.map.resolution * s);
      g.fillStyle = color("--wall");
      for (const [x, y] of this.map.points) g.fillRect(X(x) - dot / 2, Y(y) - dot / 2, dot, dot);
    }

    if (this.showLidar && this.sure && this.scan?.laser) {     // not sure: it would be drawn anywhere
      g.fillStyle = color("--lidar");
      const p = this.scan.points;
      for (let i = 0; i < p.length; i += 2) g.fillRect(X(p[i]) - 1.5, Y(p[i + 1]) - 1.5, 3, 3);
    }

    if (this.route?.points?.length && this.sure) this.drawRoute(X, Y, color("--route"));
    if (this.spot) {
      const x = X(this.spot.x), y = Y(this.spot.y);
      g.strokeStyle = color("--main");
      g.lineWidth = 4;
      g.beginPath();
      g.moveTo(x - 7, y - 7); g.lineTo(x + 7, y + 7);
      g.moveTo(x + 7, y - 7); g.lineTo(x - 7, y + 7);
      g.stroke();
    }

    g.font = "12px system-ui, sans-serif";
    g.textAlign = "center";
    for (const o of this.shown()) {
      const r = Math.max(7, (o.size / 2) * s);
      const unsure = o.sure === false;
      g.beginPath();
      g.arc(X(o.x), Y(o.y), r, 0, 2 * Math.PI);
      g.setLineDash(unsure ? [4, 3] : []);
      g.globalAlpha = unsure ? 0.35 : 0.85;
      g.fillStyle = COLORS[o.color] || color("--soft");
      g.fill();
      g.globalAlpha = 1;
      g.lineWidth = this.picked === o.id ? 4 : 1.5;
      g.strokeStyle = color(this.picked === o.id ? "--main" : "--text");
      g.stroke();
      g.setLineDash([]);
      g.fillStyle = color("--text");
      const label = `${o.color || ""} ${o.class_id}`.trim();
      g.fillText(unsure ? `${label}? ${Math.round(100 * o.score)} %` : label, X(o.x), Y(o.y) - r - 5);
    }

    if (this.start) {
      g.fillStyle = color("--start");
      g.fillText("start", X(this.start.x), Y(this.start.y) + 20);
      g.beginPath();
      g.arc(X(this.start.x), Y(this.start.y), 5, 0, 2 * Math.PI);
      g.fill();
    }

    if (this.robot) {                           // 0.32 x 0.22 m (never tiny), the arrow is its front
      const { x, y, yaw } = this.robot, k = Math.max(s, 90);
      g.save();
      g.translate(X(x), Y(y));
      // true to scale: the robot (0.32 x 0.22 m, 0.19 m to a corner) and the distance it keeps from everything
      g.lineWidth = 1.5;
      g.strokeStyle = color("--warn");
      g.setLineDash([4, 4]);
      g.beginPath();
      g.arc(0, 0, (0.195 + this.padding) * s, 0, 2 * Math.PI);
      g.stroke();
      g.setLineDash([]);
      g.lineWidth = 3;
      g.strokeStyle = color(this.sure ? "--robot" : "--lidar");
      g.setLineDash(this.sure ? [] : [6, 5]);
      g.beginPath();
      g.arc(0, 0, 0.28 * k, 0, 2 * Math.PI);
      g.stroke();
      g.setLineDash([]);
      g.fillStyle = color("--text");
      g.fillText(this.sure ? "robot" : "robot was last here", 0, 0.28 * k + 16);
      g.globalAlpha = this.sure ? 1 : 0.4;
      g.rotate(-yaw);
      g.fillStyle = color("--robot");
      g.fillRect(-0.16 * k, -0.11 * k, 0.32 * k, 0.22 * k);
      g.fillStyle = color("--on-main");
      g.beginPath();
      g.moveTo(0.12 * k, 0);
      g.lineTo(-0.02 * k, -0.07 * k);
      g.lineTo(-0.02 * k, 0.07 * k);
      g.fill();
      g.restore();
    }
  }
}
