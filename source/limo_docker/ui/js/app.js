// The page: connects the streams to the map, the video and the controls.

import { call, getPhoto, logIn } from "./api.js";
import { JobsPage } from "./jobs.js";
import { ResultsPage } from "./results.js";
import { COLORS, MapView } from "./map.js";
import { lidarStream, stateStream, videoStream } from "./streams.js";

const $ = (id) => document.getElementById(id);
const RESTING = [null, undefined, "STARTING", "IDLE", "ARRIVED", "FAILED"];
const DOING = {
  COMMAND: "Getting ready for", SEARCH: "Exploring, looking for", VLA_SEARCH: "The VLA is looking for", VLA_DRIVE: "The VLA drives to", LOCALIZE: "Found, measuring where it is:",
  TAG: "Putting it on the map:", HOME: "Found, on the way back to the start:", DRIVE: "Driving to", CHECK: "Checking whether it is there:",
  APPROACH: "The last metres to", RETURN: "Going back for you:", ALERT: "Found:", GUIDE: "Showing you the way to",
};
const PLACE = {
  localized: ["Knows where it is", "good"], separate: ["Mapping a separate part", "warn"], lost: ["Was moved, looking where it is", "warn"],
  searching: ["Looking where it is", "warn"], turning: ["Looking where it is", "warn"], ambiguous: ["Not sure where it is", "warn"],
};

let state = {};
let chosen = null;         // {object} or {point}: picked on the map or in the list, with key, from and problem of its path
let vla = false;

// -------------------------------------------------- messages

let toastTimer;
function toast(text) {
  $("toast").textContent = text;
  $("toast").hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { $("toast").hidden = true; }, 6000);
}

// Run something that talks to the robot; what goes wrong is shown
async function tell(action) {
  try {
    return await action();
  } catch (e) {
    toast(e.status ? e.message : "The robot does not answer");
  }
}

// -------------------------------------------------- what is shown

const map = new MapView($("map"), pick);
const jobs = new JobsPage($("job-list"), $("log"), tell);
const results = new ResultsPage($, tell);
const reloadResults = () => { if (!$("page-results").hidden) tell(() => results.load()); };

const nameOf = (o) => `${o.color || ""} ${o.class_id}`.trim();
const isBusy = () => !RESTING.includes(state.mission?.state);

// What was clicked: an object, or a point {x, y}. The path to it is worked out and shown; "Go there" drives it
function pick({ object, point }) {
  if (!map.map) return;
  chosen = { object, point };
  map.set({ picked: object?.id ?? null, spot: point ?? null });
  $("collect-name").value = object?.class_id ?? "";
  showObjects(state.objects);
  plan();
}

function unpick() {
  chosen = null;
  map.set({ picked: null, spot: null });
  showObjects(state.objects);
  showChosen();
}

async function plan() {
  const mine = chosen;
  if (!mine) return;
  Object.assign(mine, { from: state.pose, key: null, problem: "" });
  showChosen();
  if (isBusy()) return;                             // asked again when it is done (onState)
  try {
    const { object, point } = mine;
    const { key } = await (object ? call("plan", { object_id: object.id }) : call("plan_point", point));
    mine.key = key;
  } catch (e) {
    mine.problem = e.status ? e.message : "The robot does not answer";
  }
  showChosen();
}

// The picture of the picked object; a better one replaces it as soon as there is one
const shown = { id: "", key: "", url: "" };
async function showPhoto(object) {
  const img = $("picked-photo"), id = object?.id ?? "", key = object?.photo || "";
  $("picked-no-photo").hidden = !object || Boolean(key);
  if (id !== shown.id || !key) img.hidden = true;
  if (id === shown.id && key === shown.key) return;
  Object.assign(shown, { id, key });
  if (!key) return;
  try {
    const url = await getPhoto(key);
    if (shown.id !== id || shown.key !== key) { URL.revokeObjectURL(url); return; }    // another one was picked meanwhile
    URL.revokeObjectURL(shown.url);
    shown.url = img.src = url;
    img.alt = `The ${nameOf(object)}, seen by the robot`;
    img.hidden = false;
  } catch {
    if (shown.id === id && shown.key === key) shown.key = "";      // the next click tries again
  }
}

// The picked object with the path to it, and the path on the map (the one it drives comes first)
function showChosen() {
  const route = state.route, mine = !route?.live && chosen?.key && route?.key === chosen.key ? route : null;
  map.set({ route: route?.live ? route : mine });
  $("picked").hidden = !chosen;
  showPhoto(chosen?.object);
  if (!chosen) return;
  const { object, point } = chosen;
  $("picked-name").textContent = object ? nameOf(object) : `(${point.x.toFixed(1)}, ${point.y.toFixed(1)})`;
  const mapping = state.jobs?.explore === "running";        // its own path is on the map meanwhile
  const collecting = state.jobs?.collect_point === "running";
  $("collect-name").hidden = Boolean(object);
  $("collect-go").disabled = isBusy() || mapping || collecting || state.jobs?.robot !== "running";
  $("picked-path").textContent = isBusy() ? "Busy: cancel that first, or wait" : collecting ? "Collecting data: cancel that first"
    : chosen.problem || (mapping ? "Going there stops the mapping" : mine?.error)
    || (mine?.points ? `${mine.length.toFixed(1)} m to drive` : "Looking for a way…");
  $("go-picked").disabled = isBusy() || collecting || !(mine?.points || mapping);
  // only while the laptop's VLA answers ("plugged in"): ready or driving
  $("vla-picked").hidden = !["IDLE", "RUNNING"].includes(state.vla?.status) || !state.vla?.url;
  $("vla-picked").disabled = isBusy() || collecting;
}
$("collect").onsubmit = (e) => {
  e.preventDefault();
  const { x, y } = chosen.object || chosen.point;
  const name = $("collect-name").value.trim().toLowerCase().replace(/ +/g, "_");
  const params = `x=${x.toFixed(2)} y=${y.toFixed(2)} target=${name} angles=${$("collect-angles").value} rounds=${$("collect-rounds").value}`;
  tell(async () => {
    await call("run", { name: "collect_point", params });
    toast("Collecting data. Keep this page open: the robot stops when nobody watches");
    unpick();
  });
};
$("unpick").onclick = unpick;
function goPicked(vla) {
  return () => tell(async () => {
    const { object, point } = chosen;
    await (object ? call("goto", { object_id: object.id, vla }) : call("goto_point", { ...point, vla }));
    unpick();
  });
}
$("go-picked").onclick = goPicked(false);
$("vla-picked").onclick = goPicked(true);

// What the robot is doing, in words: "Driving to the red chair". "" when it has no mission
function doing(m) {
  if (!m?.state || RESTING.includes(m.state)) return "";
  if (m.objective?.kind === "home") return "Driving back to the start";
  const o = m.objective, name = o?.target ? `the ${o.color || ""} ${o.target}`.replace(/ +/g, " ") : "the chosen spot";
  return `${DOING[m.state] || m.state} ${name}`;
}

function showObjective() {
  const unsure = state.localization && !["localized", "separate"].includes(state.localization.state);
  const starting = state.mission?.starting;
  const task = doing(state.mission) || (starting ? `Waiting to ${starting}` : "")
    || (state.jobs?.explore === "running" ? "Mapping the room" : "")
    || (state.jobs?.collect_point === "running" ? "Collecting data for the VLA" : "");
  const text = unsure ? `Finding its place on the map${task ? `, then: ${task}` : ""}` : task || "Waiting for a command";
  $("objective").textContent = `${state.estop ? "STOPPED. " : state.paused ? "Paused. " : ""}${text}`;
}

function showMission(m) {
  const what = doing(m), busy = Boolean(what);
  const r = m?.result, name = `${r?.color || ""} ${r?.target || ""}`.trim();
  const ended = {
    FOUND: `Found the ${name}: on the map at (${r?.x}, ${r?.y}), and back at the start. Say “go to the ${name}” to drive there.`,
    ARRIVED: `Arrived at the ${name}.`, CANCELLED: "Cancelled.", FAILED: `Did not work: ${r?.reason || "see the log"}.`,
  }[r?.result];
  const ready = m?.state && m.state !== "STARTING";
  $("mission").textContent = m?.starting ? `The robot is still starting up. Then: ${m.starting}`
    : m?.problem ? `Not started: ${m.problem}` : what ? `${what}…`
    : !ready ? "The robot is starting up. You can already send a command, it waits." : ended || "Ready.";
  $("cancel").hidden = !(busy || m?.starting || state.jobs?.collect_point === "running");
}

function showObjects(objects) {
  const items = (objects || []).filter((o) => o.sure !== false).map((o) => {
    const li = document.createElement("li");
    li.className = chosen?.object?.id === o.id ? "picked" : "";
    li.innerHTML = '<span class="dot"></span><button class="name" title="Show the path to it"></button><button>Go</button>';
    li.children[0].style.background = COLORS[o.color] || "transparent";
    li.children[1].textContent = nameOf(o);
    li.children[1].onclick = () => pick({ object: o });
    li.children[2].onclick = () => tell(() => call("goto", { object_id: o.id }));
    return li;
  });
  if (!items.length) {
    items.push(Object.assign(document.createElement("li"), { className: "none", textContent: "Nothing found yet" }));
  }
  $("objects").replaceChildren(...items);
}

function chip(element, text, kind) {
  element.hidden = !text;
  element.textContent = text || "";
  element.className = `chip ${kind || ""}`;
}

function onState(now, changed) {
  state = now;
  const has = (key) => key in changed;
  if (has("log")) { jobs.add(changed.log); delete state.log; }
  if (has("jobs")) {
    jobs.states(state.jobs);
    if (["done", "stopped"].includes(state.jobs?.explore) && onState.explore === "running") reloadResults();
    onState.explore = state.jobs?.explore;
    $("explore").textContent = state.jobs?.explore === "running" ? "Stop mapping" : "Map the room";
    if (["save_map", "join_maps"].some((j) => state.jobs?.[j] === "done")) loadMaps();
  }
  if (has("estop")) {
    $("estop").textContent = state.estop ? "Release STOP" : "STOP";
    document.title = state.estop ? "STOPPED – LIMO" : "LIMO";
  }
  if (has("paused")) {
    $("pause").textContent = state.paused ? "Go on" : "Pause";
    $("pause").classList.toggle("on", state.paused);
  }
  if (has("map_version") && state.map_version) { $("map-empty").hidden = true; map.load(); }
  if (has("objects")) {
    map.set({ objects: state.objects || [] });
    if (chosen?.object) {
      const now = state.objects?.find((o) => o.id === chosen.object.id);
      if (now) { chosen.object = now; showPhoto(now); }
      else { toast(`The ${nameOf(chosen.object)} is not on the map any more`); unpick(); }
    }
    showObjects(state.objects);
  }
  let again = false;                                // the path to what is picked has to be worked out again
  if (has("mission")) {
    const ended = JSON.stringify(state.mission?.result ?? null);
    if (onState.ended !== undefined && ended !== onState.ended) reloadResults();     // a run was just saved
    onState.ended = ended;
    const busy = isBusy();
    map.set({ start: state.mission?.home ?? null });
    $("go-home").disabled = busy || !state.mission?.home;
    $("set-home").disabled = busy;
    if (!busy && onState.busy) again = true;
    onState.busy = busy;
    showMission(state.mission);
  }
  if (has("obstacles_version")) map.loadObstacles();
  if (has("pose") && state.pose) map.set({ robot: state.pose });
  if (has("localization")) {
    const l = state.localization, [text, kind] = PLACE[l?.state] || [l?.state];
    const known = ["localized", "separate"].includes(l?.state);
    map.set({ sure: !l || known });
    chip($("place"), text && known ? `${text} (${Math.round(100 * l.score)} % fits)` : text, kind);
    $("place").title = l?.text || "";
    if (known && !onState.known) again = true;
    onState.known = known;
  }
  if (has("jobs")) {
    const mapping = state.jobs?.explore === "running" || state.jobs?.collect_point === "running";
    if (!mapping && onState.mapping) again = true;
    showMission(state.mission);
    if (chosen) showChosen();
    onState.mapping = mapping;
  }
  if (["mission", "localization", "jobs", "estop", "paused"].some(has)) showObjective();
  if (chosen && !isBusy() && state.pose && chosen.from
      && Math.hypot(state.pose.x - chosen.from.x, state.pose.y - chosen.from.y) > 0.5) again = true;
  if (chosen && again) plan();
  else if (["route", "mission", "jobs"].some(has)) showChosen();

  if (has("padding") && document.activeElement !== $("padding")) showPadding(Math.round(state.padding * 100));
  if (has("min_gap") && document.activeElement !== $("min-gap")) showMinGap(Math.round(state.min_gap * 100));
  if (has("explore_style")) {
    for (const box of $("explore-style").querySelectorAll("input")) box.checked = Boolean(state.explore_style[box.dataset.key]);
    map.set({ showPaths: Boolean(state.explore_style.wide) });
  }
  if (has("vla")) {
    const { url, status } = state.vla;
    if (document.activeElement !== $("vla-url")) $("vla-url").value = url;
    const words = { OFF: ["not set"], IDLE: ["ready"], RUNNING: ["driving", "good"], ERROR: ["not reachable", "bad"] };
    chip($("vla-status"), ...(words[status] || ["starts with the robot"]));
    showVlaMetrics(state.vla.metrics);
    if (chosen) showChosen();             // "VLA drives" shows only while the VLA answers
  }
}

// LightNav-0 on the laptop: what it was told, how fast it answers, its last answers (vln_client's vln/metrics)
function showVlaMetrics(m) {
  $("vla-stats").hidden = !m;
  if (!m) return;
  const ms = (v) => (v == null ? "–" : `${v} ms`);
  $("vla-doing").textContent = m.instruction
    ? `${m.state === "RUNNING" ? "Doing" : "Last told"}: “${m.instruction}”${m.episode_s != null ? ` for ${m.episode_s} s` : ""}`
    : "Not told anything yet.";
  const numbers = [
    [m.answers, "answers"], [m.answers_per_s, "answers / s now"], [ms(m.latency_ms), "time per answer now"],
    [ms(m.latency_p50_ms), "median time"], [ms(m.latency_p90_ms), "90 % within"], [m.stops, "said stop"],
    [m.answers ? `${Math.round((100 * m.visible) / m.answers)} %` : "–", "saw the target"], [m.episodes, "tasks"],
  ];
  $("vla-numbers").replaceChildren(...numbers.map(([value, label]) => {
    const div = document.createElement("div");
    div.innerHTML = "<b></b><span></span>";
    div.children[0].textContent = value;
    div.children[1].textContent = label;
    return div;
  }));
  const rows = (m.recent || []).map((a) => {
    const where = a.stop ? "stop" : `${a.forward} m ahead, ${Math.abs(a.left)} m ${a.left >= 0 ? "left" : "right"}, `
      + `turn ${Math.abs(a.turn_deg)}° ${a.turn_deg >= 0 ? "left" : "right"}`;
    return [new Date(a.t * 1000).toLocaleTimeString(), where, a.visible ? "yes" : "no", `${a.latency_ms} ms`];
  });
  const t = document.createElement("table");
  t.innerHTML = "<thead><tr><th>when</th><th>its path ends</th><th>sees it</th><th>took</th></tr></thead>";
  const body = t.createTBody();
  for (const r of rows) {
    const tr = body.insertRow();
    for (const v of r) tr.insertCell().textContent = v;
  }
  $("vla-answers").replaceChildren(t);
}

// What the detector sees now, on the camera image, and how free the way is along the bottom (depth camera)
function drawBoxes(g) {
  drawFreeness(g);
  g.lineWidth = 2;
  g.font = `${Math.max(10, g.canvas.width / 40)}px system-ui, sans-serif`;
  g.textAlign = "left";
  for (const b of state.detections || []) {
    const x = b.cx - b.w / 2, y = b.cy - b.h / 2;
    g.strokeStyle = g.fillStyle = "#ffd23f";
    g.strokeRect(x, y, b.w, b.h);
    g.fillText(`${b.class_id} ${Math.round(100 * (b.score || 0))}%`, x + 3, Math.max(y - 4, 12));
  }
}

// A strip along the bottom of the image: per slice green (free for 1.5 m) to red (blocked right in front)
function drawFreeness(g) {
  const bins = state.freeness;
  if (!bins?.length) return;
  const w = g.canvas.width / bins.length, h = Math.max(6, g.canvas.height / 30), y = g.canvas.height - h;
  bins.forEach((v, i) => {
    if (v === null) return;
    g.fillStyle = `hsla(${Math.round(120 * v)}, 85%, 45%, 0.8)`;     // 0 red .. 120 green
    g.fillRect(i * w, y, Math.ceil(w), h);
  });
}

// -------------------------------------------------- controls


function showPadding(cm) {
  $("padding").value = cm;
  map.set({ padding: cm / 100 });
  $("padding-value").textContent = Number(cm) ? `${cm} cm` : "0 cm, pushes";
}

function showMinGap(cm) {
  $("min-gap").value = cm;
  $("min-gap-value").textContent = `${cm} cm`;
}

async function loadMaps() {
  const { maps } = (await tell(() => call("maps"))) || { maps: [] };
  const options = () => maps.map((m) => new Option(m.objects ? `${m.name} (${m.objects} objects)` : m.name, m.name));
  const chosen = $("maps").value;
  $("maps").replaceChildren(new Option("New map", "new"), ...options());
  if (chosen) $("maps").value = chosen;
  $("join-a").replaceChildren(...options());
  $("join-b").replaceChildren(...options());
  if (maps.length > 1) $("join-b").selectedIndex = 1;
}

$("command").onsubmit = (e) => {
  e.preventDefault();
  const text = $("words").value.trim();
  if (!text) return;
  tell(async () => {
    await call("command", { text, vla });
    $("words").value = "";
  });
};
for (const b of $("looker").children) {
  b.onclick = () => {
    vla = Boolean(b.dataset.vla);
    for (const other of $("looker").children) other.classList.toggle("on", other === b);
    if (vla && state.vla && !state.vla.url) toast("Set the VLA’s address first (under Driving). Until then the explorer looks.");
  };
}
$("cancel").onclick = () => tell(() => state.jobs?.collect_point === "running" ? call("halt", { name: "collect_point" }) : call("cancel"));
$("estop").onclick = () => {
  if (state.estop && !confirm("Release the stop? The robot can move again.")) return;
  tell(() => call("estop", { on: !state.estop }));
};
$("pause").onclick = () => tell(() => call("pause", { on: !state.paused }));

$("start-map").onclick = () => tell(async () => {
  const name = $("maps").value;
  if (state.map_version && !confirm("What is on the map now and is not saved will be lost. Go on?")) return;
  try {
    await call("open_map", { name });                         // at once, nothing restarts
  } catch (e) {
    if (e.status !== 503) throw e;
    await call("run", { name: "robot", params: `map=${name}` });   // not up, or a stack that cannot change maps
  }
  toast(name === "new" ? "Empty map: ready to map" : `Opened ${name}, looking where the robot is on it`);
});
$("reset-map").onclick = () => {
  $("maps").value = "new";
  $("start-map").click();                                     // the same as New map + Open
};
$("set-home").onclick = () => tell(async () => {
  await call("set_home");
  toast("The start is here now");
});
$("clear-marks").onclick = () => tell(async () => {
  await call("clear_marks");
  toast("Trouble zones and marked walls removed");
});
$("res-map-run").onclick = () => $("explore").click();
$("res-find-form").onsubmit = (e) => {
  e.preventDefault();
  tell(async () => {
    await call("find", { target: $("res-find-words").value.trim(), vla });
    toast("Finding it: it comes back here when it has");
  });
};
$("res-revisit").onclick = () => {
  const target = $("res-find-words").value.trim();
  if (!target) return $("res-find-words").reportValidity();
  tell(async () => {
    await call("find", { target, vla, revisit: true });
    toast("Finding it: it comes back here, then drives to it again and parks next to it");
  });
};
$("res-lead-form").onsubmit = (e) => {
  e.preventDefault();
  tell(async () => {
    await call("find", { target: $("res-lead-words").value.trim(), vla, home: false, lead: true });
    toast("Finding it; stay here, it comes back for you and leads you there");
  });
};
$("explore").onclick = () => tell(async () => {
  if (state.jobs?.explore === "running") return call("halt", { name: "explore" });
  if (state.jobs?.collect_point === "running") throw Object.assign(new Error("It is collecting data: cancel that first"), { status: 409 });
  // robot and mapping have a map already: explore goes on with it
  if (state.jobs?.robot !== "running" && state.jobs?.mapping !== "running") {
    await call("run", { name: "robot" });
    toast("Starting the robot’s software, then it drives off");
  } else if (!RESTING.includes(state.mission?.state)) {
    throw Object.assign(new Error("It is busy with a search: cancel that first"), { status: 409 });
  }
  return call("run", { name: "explore", params: "mode=full" });
});
$("save").onsubmit = (e) => {
  e.preventDefault();
  tell(() => call("run", { name: "save_map", params: `map=${$("save-name").value.trim()}` }).then(() => toast("Saving the map")));
};
$("join").onsubmit = (e) => {
  e.preventDefault();
  tell(async () => {
    await call("run", { name: "join_maps", params: `a=${$("join-a").value} b=${$("join-b").value} out=${$("join-out").value.trim()}` });
    toast("Joining: see Jobs for how well they fit");
  });
};
$("moved").onclick = () => tell(async () => toast((await call("moved")).text));

$("padding").oninput = () => showPadding($("padding").value);
$("padding").onchange = () => tell(() => call("padding", { distance: $("padding").value / 100 }));
for (const box of $("explore-style").querySelectorAll("input")) {
  box.onchange = () => tell(() => call("explore_style", { [box.dataset.key]: box.checked ? 1 : 0 }));
}
$("min-gap").oninput = () => showMinGap($("min-gap").value);
$("min-gap").onchange = () => tell(() => call("min_gap", { width: $("min-gap").value / 100 }));
$("vla").onsubmit = (e) => {
  e.preventDefault();
  tell(() => call("vla", { url: $("vla-url").value.trim() || "off" }));
};

$("fit").onclick = () => map.fit();
$("follow").onchange = (e) => map.set({ follow: e.target.checked });
$("show-lidar").onchange = (e) => map.set({ showLidar: e.target.checked });
$("sureness").oninput = (e) => { map.set({ sureness: Number(e.target.value) }); map.dirty = true; };
$("show-obstacles").onchange = (e) => { map.set({ showObstacles: e.target.checked }); map.loadObstacles(); };
$("go-home").onclick = () => tell(() => call("go_home"));


// Driving by hand: while a button or a key is held, a short command again and again. The robot stops by
// itself when they stop coming.
let driving = null;
function drive(v, w) {
  clearInterval(driving);                           // no stop in between: from W to W + A without a jerk
  const send = () => call("drive", { linear: 0.3 * v, angular: 0.8 * w, duration: 0.5 }).catch((e) => {
    stopDriving();
    toast(e.status ? e.message : "The robot does not answer");
  });
  driving = setInterval(send, 200);
  send();
}
function stopDriving() {
  if (driving === null) return;
  clearInterval(driving);
  driving = null;
  call("stop").catch(() => {});
}
for (const b of $("pad").children) {
  b.onpointerdown = (e) => { b.setPointerCapture(e.pointerId); drive(+b.dataset.v, +b.dataset.w); };
  b.onpointerup = b.onpointercancel = stopDriving;
}

// WASD anywhere on the page, the arrow keys with the map selected (elsewhere they scroll and move sliders).
// The codes are places on the keyboard, not letters: they work with any keyboard language and Caps Lock.
const KEYS = { KeyW: [1, 0], KeyS: [-1, 0], KeyA: [0, 1], KeyD: [0, -1],
               ArrowUp: [1, 0], ArrowDown: [-1, 0], ArrowLeft: [0, 1], ArrowRight: [0, -1] };
const TYPING = "input:not([type=checkbox]):not([type=range]), select, textarea";
const held = new Set();

function driveByKeys() {
  let v = 0, w = 0;
  for (const code of held) { v += KEYS[code][0]; w += KEYS[code][1]; }
  v = Math.sign(v);
  w = Math.sign(w);
  if (!v && !w) stopDriving();
  else drive(v || 0.5, w);                          // only left or right: in a curve, it barely turns on the spot
}
window.addEventListener("keydown", (e) => {
  if (!KEYS[e.code] || e.ctrlKey || e.altKey || e.metaKey) return;        // Ctrl + S and the like
  if ($("page-drive").hidden || e.target.closest?.(TYPING)) return;
  if (e.code.startsWith("Arrow") && e.target !== $("map")) return;
  e.preventDefault();
  if (e.repeat || held.has(e.code)) return;
  held.add(e.code);
  driveByKeys();
});
window.addEventListener("keyup", (e) => { if (held.delete(e.code)) driveByKeys(); });
window.onblur = () => { held.clear(); stopDriving(); };       // the key is let go where the page cannot see it

for (const b of document.querySelectorAll("nav button")) {
  b.onclick = () => {
    for (const other of document.querySelectorAll("nav button")) {
      other.classList.toggle("on", other === b);
      $(`page-${other.dataset.page}`).hidden = other !== b;
    }
    if (b.dataset.page === "jobs") jobs.show();
    if (b.dataset.page === "results") reloadResults();
  };
}

// -------------------------------------------------- start

async function begin() {
  fetch("/health").then((r) => r.json()).then((h) => { $("name").textContent = h.name || "LIMO"; }).catch(() => {});
  try {
    await logIn();
  } catch (e) {
    chip($("link"), e.status === 401 ? "wrong token" : "not reachable", "bad");
    setTimeout(begin, 3000);
    return;
  }
  await jobs.load();
  loadMaps();
  stateStream(onState, (up) => {
    chip($("link"), up ? "connected" : "connection lost", up ? "good" : "bad");
    if (!up) return;
    jobs.clear();                                   // the log is sent again from the start
    if (map.map) map.map.version = 0;               // a restarted server counts from 1 again
    if (map.obstacles) map.obstacles.version = 0;
  });
  videoStream($("video"), (n) => { $("fps").textContent = n ? `${n} fps` : ""; $("video-empty").hidden = n > 0; }, drawBoxes);
  lidarStream((scan) => map.set(scan.robot ? { scan, robot: scan.robot } : { scan }));
}
begin();
