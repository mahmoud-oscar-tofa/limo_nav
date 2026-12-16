// The Results page: the three tests (mapping a room, finding an object, leading a person to it), from the
// runs the robot recorded (limo_mapping/runlog.py), as numbers and graphs for a presentation.

import { call } from "./api.js";

const SVG = "http://www.w3.org/2000/svg";
const W = 560, H = 220, PAD = { l: 46, r: 12, t: 12, b: 34 };
const GOOD = new Set(["COMPLETE", "FOUND", "ARRIVED"]);
const LINES = ["--main", "--route", "--start", "--lidar", "--warn"];      // one colour per run, newest first

const color = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const el = (tag, attrs = {}, text) => {
  const e = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  if (text !== undefined) e.textContent = text;
  return e;
};
const fmt = (s) => (s >= 90 ? `${(s / 60).toFixed(1)} min` : `${Math.round(s)} s`);
const mean = (xs) => (xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : NaN);
const when = (start) => start.replace("T", " ").slice(5, 16);

// "Nice" steps for an axis from 0 to max
function ticks(max, n = 4) {
  const raw = max / n, p = 10 ** Math.floor(Math.log10(raw || 1));
  const step = [1, 2, 5, 10].map((m) => m * p).find((s) => s >= raw) || raw;
  const out = [];
  for (let v = 0; v <= max + 1e-9; v += step) out.push(v);
  return out;
}

// Axes with ticks and labels; returns the scale functions
function axes(svg, xMax, yMax, xLabel, yLabel) {
  const x = (v) => PAD.l + (v / (xMax || 1)) * (W - PAD.l - PAD.r);
  const y = (v) => H - PAD.b - (v / (yMax || 1)) * (H - PAD.t - PAD.b);
  const soft = color("--soft"), line = color("--line");
  for (const v of ticks(yMax)) {
    svg.append(el("line", { x1: PAD.l, x2: W - PAD.r, y1: y(v), y2: y(v), stroke: line }));
    svg.append(el("text", { x: PAD.l - 6, y: y(v) + 4, "text-anchor": "end", fill: soft, "font-size": 11 }, +v.toFixed(2)));
  }
  for (const v of xLabel ? ticks(xMax, 5) : []) {       // bars have their own labels
    svg.append(el("text", { x: x(v), y: H - PAD.b + 16, "text-anchor": "middle", fill: soft, "font-size": 11 }, +v.toFixed(1)));
  }
  svg.append(el("text", { x: (PAD.l + W - PAD.r) / 2, y: H - 4, "text-anchor": "middle", fill: soft, "font-size": 12 }, xLabel));
  svg.append(el("text", { x: 12, y: PAD.t + (H - PAD.t - PAD.b) / 2, "text-anchor": "middle", fill: soft, "font-size": 12,
                          transform: `rotate(-90 12 ${PAD.t + (H - PAD.t - PAD.b) / 2})` }, yLabel));
  return { x, y };
}

// series: [{ points: [[x, y], ...], color, label }]; marks: [{ y, label }] horizontal lines
function lineChart(series, xLabel, yLabel, marks = []) {
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": yLabel });
  const all = series.flatMap((s) => s.points.filter((p) => p[1] !== null));
  if (!all.length) return empty(svg);
  const xMax = Math.max(...all.map((p) => p[0])), yMax = Math.max(...all.map((p) => p[1]), ...marks.map((m) => m.y)) * 1.1;
  const { x, y } = axes(svg, xMax, yMax, xLabel, yLabel);
  for (const m of marks) {
    svg.append(el("line", { x1: PAD.l, x2: W - PAD.r, y1: y(m.y), y2: y(m.y), stroke: color("--warn"), "stroke-dasharray": "5 4" }));
    svg.append(el("text", { x: W - PAD.r - 4, y: y(m.y) - 4, "text-anchor": "end", fill: color("--warn"), "font-size": 11 }, m.label));
  }
  for (const s of series) {
    let d = "", pen = false;
    for (const [px, py] of s.points) {                 // a gap where the value is missing (person not seen)
      if (py === null) { pen = false; continue; }
      d += `${pen ? "L" : "M"}${x(px).toFixed(1)},${y(py).toFixed(1)}`;
      pen = true;
    }
    svg.append(el("path", { d, fill: "none", stroke: s.color, "stroke-width": 2, "stroke-linejoin": "round" }));
  }
  return svg;
}

// bars: [{ value, label, good }]
function barChart(bars, yLabel) {
  const svg = el("svg", { viewBox: `0 0 ${W} ${H}`, role: "img", "aria-label": yLabel });
  if (!bars.length) return empty(svg);
  const yMax = Math.max(...bars.map((b) => b.value)) * 1.15;
  const { y } = axes(svg, 1, yMax, "", yLabel);
  const slot = (W - PAD.l - PAD.r) / bars.length, bw = Math.min(46, slot * 0.6);
  bars.forEach((b, i) => {
    const cx = PAD.l + slot * (i + 0.5);
    svg.append(el("rect", { x: cx - bw / 2, y: y(b.value), width: bw, height: y(0) - y(b.value), rx: 3,
                            fill: color(b.good ? "--main" : "--danger") }));
    svg.append(el("text", { x: cx, y: y(b.value) - 4, "text-anchor": "middle", fill: color("--text"), "font-size": 11 }, fmt(b.value)));
    svg.append(el("text", { x: cx, y: H - PAD.b + 16, "text-anchor": "middle", fill: color("--soft"), "font-size": 11 }, b.label));
  });
  return svg;
}

function empty(svg) {
  svg.append(el("text", { x: W / 2, y: H / 2, "text-anchor": "middle", fill: color("--soft"), "font-size": 13 }, "No runs yet"));
  return svg;
}

function legend(items) {
  const div = document.createElement("div");
  div.className = "legend";
  for (const { color: c, label } of items) {
    const span = document.createElement("span");
    span.innerHTML = '<i></i>';
    span.firstChild.style.background = c;
    span.append(label);
    div.append(span);
  }
  return div;
}

// The numbers above each graph
function stats(box, items) {
  box.replaceChildren(...items.map(([value, label]) => {
    const div = document.createElement("div");
    div.innerHTML = "<b></b><span></span>";
    div.children[0].textContent = value;
    div.children[1].textContent = label;
    return div;
  }));
}

function table(box, runs, columns) {
  const t = document.createElement("table");
  t.innerHTML = `<thead><tr>${columns.map(([h]) => `<th>${h}</th>`).join("")}</tr></thead>`;
  const body = document.createElement("tbody");
  for (const r of runs) {
    const tr = document.createElement("tr");
    for (const [, get] of columns) {
      const td = document.createElement("td");
      td.textContent = get(r);
      tr.append(td);
    }
    body.append(tr);
  }
  t.append(body);
  box.replaceChildren(t);
}

export class ResultsPage {
  constructor($, tell) {
    this.$ = $;
    this.tell = tell;
  }

  async load() {
    const runs = await call("runs").catch(() => []);       // an older server has no such function
    const of = (...kinds) => runs.filter((r) => kinds.includes(r.kind));
    await Promise.all([this.mapping(of("mapping")), this.finding(of("find", "goto")), this.leading(of("lead"))]);
  }

  // samples of the newest n runs, [t, x, y, value] each
  async details(runs, n) {
    return Promise.all(runs.slice(0, n).map((r) => call("run", { name: r.name }).catch(() => ({ ...r, samples: [] }))));
  }

  async mapping(runs) {
    const $ = this.$;
    const done = runs.filter((r) => r.result === "COMPLETE");
    stats($("res-map-stats"), [
      [runs.length, "runs"],
      [runs.length ? `${Math.round((100 * done.length) / runs.length)} %` : "–", "rooms closed"],
      [done.length ? fmt(mean(done.map((r) => r.duration_s))) : "–", "time to map a room"],
      [runs.length ? `${mean(runs.map((r) => r.extra.area_m2 || 0)).toFixed(1)} m²` : "–", "area mapped"],
    ]);
    const shown = await this.details(runs, LINES.length);
    const series = shown.map((r, i) => ({ color: color(LINES[i]), label: when(r.start),
                                          points: r.samples.map((s) => [s[0] / 60, s[3]]) }));
    $("res-map-chart").replaceChildren(lineChart(series, "minutes", "known area (m²)"), legend(series));
    table($("res-map-table"), runs, [
      ["When", (r) => when(r.start)], ["Result", (r) => r.result], ["Time", (r) => fmt(r.duration_s)],
      ["Area", (r) => `${(r.extra.area_m2 ?? 0).toFixed(1)} m²`], ["Driven", (r) => `${r.distance_m.toFixed(1)} m`],
      ["Goals", (r) => (r.extra.goals ?? "–")],
    ]);
  }

  async finding(runs) {
    const $ = this.$;
    const good = runs.filter((r) => GOOD.has(r.result));
    stats($("res-find-stats"), [
      [runs.length, "runs"],
      [runs.length ? `${Math.round((100 * good.length) / runs.length)} %` : "–", "found"],
      [good.length ? fmt(mean(good.map((r) => r.duration_s))) : "–", "time to find and come back"],
      [good.length ? `${mean(good.map((r) => r.distance_m)).toFixed(1)} m` : "–", "driven"],
    ]);
    const bars = runs.slice(0, 12).reverse().map((r) => ({ value: r.duration_s, good: GOOD.has(r.result),
                                                           label: r.target || r.kind }));
    $("res-find-chart").replaceChildren(barChart(bars, "time (s)"),
                                        legend([{ color: color("--main"), label: "found" }, { color: color("--danger"), label: "not found" }]));
    table($("res-find-table"), runs, [
      ["When", (r) => when(r.start)], ["Looked for", (r) => r.target], ["Result", (r) => r.result + (r.reason ? `: ${r.reason}` : "")],
      ["Time", (r) => fmt(r.duration_s)], ["Driven", (r) => `${r.distance_m.toFixed(1)} m`],
      ["Where", (r) => (r.extra.found?.x !== undefined ? `(${r.extra.found.x}, ${r.extra.found.y})` : "–")],
    ]);
  }

  async leading(runs) {
    const $ = this.$;
    const good = runs.filter((r) => GOOD.has(r.result));
    const [last] = await this.details(runs, 1);
    const near = last ? last.samples.filter((s) => s[3] !== null) : [];
    stats($("res-lead-stats"), [
      [runs.length, "runs"],
      [runs.length ? `${Math.round((100 * good.length) / runs.length)} %` : "–", "arrived together"],
      [good.length ? fmt(mean(good.map((r) => r.duration_s))) : "–", "time per run"],
      [runs.length ? mean(runs.map((r) => r.extra.waits || 0)).toFixed(1) : "–", "waits for the person"],
      [near.length ? `${mean(near.map((s) => s[3])).toFixed(2)} m` : "–", "distance to the person (last run)"],
    ]);
    const series = last ? [{ color: color("--main"), label: `${last.target}, ${when(last.start)}`,
                             points: last.samples.map((s) => [s[0], s[3]]) }] : [];
    $("res-lead-chart").replaceChildren(
      lineChart(series, "seconds", "distance to the person (m)",
                [{ y: 1.5, label: "waits from here" }, { y: 1.0, label: "goes on below" }]),
      legend(series));
    table($("res-lead-table"), runs, [
      ["When", (r) => when(r.start)], ["To", (r) => r.target], ["Result", (r) => r.result + (r.reason ? `: ${r.reason}` : "")],
      ["Time", (r) => fmt(r.duration_s)], ["Waits", (r) => (r.extra.waits ?? 0)], ["Driven", (r) => `${r.distance_m.toFixed(1)} m`],
    ]);
  }
}
