// The page: connects the streams to the map, the video and the controls.

import { call, logIn } from "./api.js";
import { JobsPage } from "./jobs.js";
import { COLORS, MapView } from "./map.js";
import { lidarStream, stateStream, videoStream } from "./streams.js";

const $ = (id) => document.getElementById(id);
const RESTING = [null, undefined, "IDLE", "ARRIVED", "FAILED"];
const DOING = {
  COMMAND: "Getting ready for", SEARCH: "Exploring, looking for", VLA_SEARCH: "The VLA is looking for", LOCALIZE: "Found, measuring where it is:",
  TAG: "Putting it on the map:", HOME: "Found, on the way back to the start:", DRIVE: "Driving to", CHECK: "Checking whether it is there:",
  APPROACH: "The last metres to", RETURN: "Going back for you:", ALERT: "Found:", GUIDE: "Showing you the way to",
};
const PLACE = {
  localized: ["Knows where it is", "good"], separate: ["Mapping a separate part", "warn"], lost: ["Was moved, looking where it is", "warn"],
  searching: ["Looking where it is", "warn"], turning: ["Looking where it is", "warn"], ambiguous: ["Not sure where it is", "warn"],
};

let state = {};
let wanted = "";           // the words of the last command, for the status line
let vla = false;
let startNow = false;      // a mission has just begun: where the robot is, is its start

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

function pick({ object, point }) {
  map.set({ picked: object?.id ?? null });
  $("picked").hidden = !map.map;
  $("picked").firstElementChild.textContent = object
    ? `${object.color || ""} ${object.class_id}`.trim() : `(${point.x.toFixed(1)}, ${point.y.toFixed(1)})`;
  $("go-picked").onclick = () => {
    $("picked").hidden = true;
    map.set({ picked: null });
    wanted = object ? object.class_id : "that spot";
    tell(() => (object ? call("goto", { object_id: object.id }) : call("goto_point", point)));
  };
}

function showMission(m) {
  const busy = !RESTING.includes(m?.state);
  const what = m?.state && busy ? `${DOING[m.state] || m.state} ${wanted}`.trim() : "";
  const r = m?.result, name = `${r?.color || ""} ${r?.target || ""}`.trim();
  const ended = {
    FOUND: `Found the ${name}: on the map at (${r?.x}, ${r?.y}), and back at the start. Say “go to the ${name}” to drive there.`,
    ARRIVED: `Arrived at the ${name}.`, CANCELLED: "Cancelled.", FAILED: `Did not work: ${r?.reason || "see the log"}.`,
  }[r?.result];
  $("mission").textContent = m?.starting ? `Starting the robot’s software, then: ${m.starting}`
    : m?.problem ? `Not started: ${m.problem}` : what ? `${what}…` : ended || "Ready.";
  $("cancel").hidden = !(busy || m?.starting);
}

function showObjects(objects) {
  const items = (objects || []).map((o) => {
    const li = document.createElement("li");
    li.innerHTML = '<span class="dot"></span><span></span><button>Go</button>';
    li.children[0].style.background = COLORS[o.color] || "transparent";
    li.children[1].textContent = `${o.color || ""} ${o.class_id}`.trim();
    li.children[2].onclick = () => { wanted = o.class_id; tell(() => call("goto", { object_id: o.id })); };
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
  if (has("walls")) map.set({ walls: state.walls?.walls || [] });
  if (has("objects")) { map.set({ objects: state.objects || [] }); showObjects(state.objects); }
  if (has("mission")) {
    const busy = !RESTING.includes(state.mission?.state);
    if (busy && !onState.busy) startNow = true;
    onState.busy = busy;
    showMission(state.mission);
  }
  if (startNow && state.pose) { map.set({ start: state.pose }); startNow = false; }
  if (has("pose") && state.pose) map.set({ robot: state.pose });
  if (has("localization")) chip($("place"), ...(PLACE[state.localization?.state] || [state.localization?.state]));
  if (has("localization")) $("place").title = state.localization?.text || "";

  if (has("padding") && document.activeElement !== $("padding")) showPadding(Math.round(state.padding * 100));
  if (has("vla")) {
    const { url, status } = state.vla;
    if (document.activeElement !== $("vla-url")) $("vla-url").value = url;
    const words = { OFF: ["not set"], IDLE: ["ready"], RUNNING: ["driving", "good"], ERROR: ["not reachable", "bad"] };
    chip($("vla-status"), ...(words[status] || ["starts with the robot"]));
  }
}

// What the detector sees now, on the camera image
function drawBoxes(g) {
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

// -------------------------------------------------- controls

// Stop what keeps a map, after asking. False: the person said no
async function letGoOfMap(question) {
  const running = ["robot", "mapping", "localization"].filter((j) => state.jobs?.[j] === "running");
  if (!running.length) return true;
  if (!confirm(question)) return false;
  for (const name of running) await call("halt", { name });
  await until(() => running.every((j) => !["running", "stopping"].includes(state.jobs?.[j])));
  map.set({ start: null, scan: null });
  return true;
}

function showPadding(cm) {
  $("padding").value = cm;
  $("padding-value").textContent = `${cm} cm`;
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
    const sent = await call("command", { text, vla });
    wanted = `the ${[sent.color, sent.class].filter(Boolean).join(" ") || text.replace(/^(go|drive) to (the )?/i, "")}`;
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
$("cancel").onclick = () => tell(() => call("cancel"));
$("estop").onclick = () => {
  if (state.estop && !confirm("Release the stop? The robot can move again.")) return;
  tell(() => call("estop", { on: !state.estop }));
};
$("pause").onclick = () => tell(() => call("pause", { on: !state.paused }));

$("start-map").onclick = () => tell(async () => {
  const name = $("maps").value;
  if (!await letGoOfMap("This restarts the robot’s software. A map that is not saved is lost. Go on?")) return;
  await call("run", { name: "robot", params: `map=${name}` });
  toast(name === "new" ? "Starting with an empty map" : `Starting on ${name}`);
});
$("explore").onclick = () => tell(async () => {
  if (state.jobs?.explore === "running") return call("halt", { name: "explore" });
  // robot and mapping have a map already: explore goes on with it
  if (state.jobs?.robot !== "running" && state.jobs?.mapping !== "running") {
    if (!await letGoOfMap("Mapping starts with a new, empty map. Go on?")) return;
    await call("run", { name: "mapping" });
    toast("Starting the mapping, then it drives off");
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
$("vla").onsubmit = (e) => {
  e.preventDefault();
  tell(() => call("vla", { url: $("vla-url").value.trim() || "off" }));
};

$("fit").onclick = () => map.fit();
$("follow").onchange = (e) => map.set({ follow: e.target.checked });
$("show-lidar").onchange = (e) => map.set({ showLidar: e.target.checked });

// Wait (at most 60 s) until check() is true
function until(check) {
  return new Promise((resolve, reject) => {
    const end = Date.now() + 60000;
    const timer = setInterval(() => {
      if (check()) { clearInterval(timer); resolve(); }
      else if (Date.now() > end) {
        clearInterval(timer);
        reject(Object.assign(new Error("That takes too long: see the log under Jobs"), { status: 408 }));
      }
    }, 300);
  });
}

// Driving by hand: while a button or an arrow key is held, a short command again and again. The robot
// stops by itself when they stop coming.
let driving = null;
function drive(v, w) {
  stopDriving();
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
const KEYS = { ArrowUp: [1, 0], ArrowDown: [-1, 0], ArrowLeft: [0.5, 1], ArrowRight: [0.5, -1] };
$("map").onkeydown = (e) => {
  if (!KEYS[e.key]) return;
  e.preventDefault();
  if (!e.repeat) drive(...KEYS[e.key]);
};
$("map").onkeyup = (e) => { if (KEYS[e.key]) stopDriving(); };
$("map").onblur = stopDriving;
window.onblur = stopDriving;

for (const b of document.querySelectorAll("nav button")) {
  b.onclick = () => {
    for (const other of document.querySelectorAll("nav button")) {
      other.classList.toggle("on", other === b);
      $(`page-${other.dataset.page}`).hidden = other !== b;
    }
    if (b.dataset.page === "jobs") jobs.show();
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
  });
  videoStream($("video"), (n) => { $("fps").textContent = n ? `${n} fps` : ""; $("video-empty").hidden = n > 0; }, drawBoxes);
  lidarStream((scan) => map.set(scan.robot ? { scan, robot: scan.robot } : { scan }));
}
begin();
