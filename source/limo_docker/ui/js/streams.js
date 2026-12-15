// The pushed streams (limo_server/api/streams.py). Each one reconnects by itself.

import { getToken } from "./api.js";

function connect(path, { onOpen, onMessage, onClose }) {
  let wait = 500;
  const open = () => {
    const scheme = location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${scheme}://${location.host}${path}?token=${encodeURIComponent(getToken())}`);
    ws.binaryType = "arraybuffer";
    ws.onopen = () => { wait = 500; onOpen?.(ws); };
    ws.onmessage = (e) => onMessage(e.data, ws);
    ws.onclose = () => {
      onClose?.();
      setTimeout(open, wait);
      wait = Math.min(wait * 2, 5000);
    };
  };
  open();
}

// Everything that changes slowly. onChange(state, changed): state is complete, changed only what is new.
export function stateStream(onChange, onLink) {
  let state = {};
  let timer;
  connect("/ws/state", {
    onOpen: (ws) => {
      state = {};
      onLink(true);
      // "someone is watching": without it the robot stops its running tests (the watchdog)
      timer = setInterval(() => ws.readyState === WebSocket.OPEN && ws.send("k"), 1000);
    },
    onMessage: (text) => {
      const changed = JSON.parse(text);
      Object.assign(state, changed);
      onChange(state, changed);
    },
    onClose: () => { clearInterval(timer); onLink(false); },
  });
}

// Camera images on a canvas. The answer to a frame asks for the next one, so it is sent once the
// frame is on the screen: a slow laptop gets fewer frames, never late ones.
// draw(g) may add to the picture.
export function videoStream(canvas, onFps, draw) {
  const g = canvas.getContext("2d");
  let frames = 0;
  setInterval(() => { onFps(frames); frames = 0; }, 1000);
  connect("/ws/video", {
    onMessage: async (data, ws) => {
      if (data.byteLength < 5) return;                    // only a sign of life
      const bytes = new Uint8Array(data, 4);
      try {
        const type = bytes[0] === 0x89 ? "image/png" : "image/jpeg";
        const image = await createImageBitmap(new Blob([bytes], { type }));
        if (canvas.width !== image.width || canvas.height !== image.height) {
          canvas.width = image.width;
          canvas.height = image.height;
        }
        g.drawImage(image, 0, 0);
        image.close();
        draw(g);
        frames++;
      } catch { /* a broken image: the next one will do */ }
      if (ws.readyState === WebSocket.OPEN) ws.send("k");
    },
  });
}

// LiDAR scans: {laser, robot (x, y, yaw on the map; null without a map), points: [x, y, x, y, ...] on the map}
export function lidarStream(onScan) {
  connect("/ws/lidar", {
    onMessage: (data, ws) => {
      if (data.byteLength < 44) return;
      const v = new DataView(data);
      const f = (i) => v.getFloat32(8 + 4 * i, true);
      const pose = (i) => (Number.isNaN(f(i)) ? null : { x: f(i), y: f(i + 1), yaw: f(i + 2) });
      const laser = pose(0), robot = pose(3);
      const at = laser || { x: 0, y: 0, yaw: 0 };
      const n = v.getUint32(40, true);
      const points = [];
      for (let i = 0; i < n; i++) {
        const r = v.getUint16(44 + 2 * i, true) / 1000;
        if (r === 0) continue;
        const a = at.yaw + f(6) + i * f(7);
        points.push(at.x + r * Math.cos(a), at.y + r * Math.sin(a));
      }
      onScan({ laser, robot, points });
      ws.send("k");
    },
  });
}
