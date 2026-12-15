// Calls to the robot's server. The token is asked once and kept in this browser (the STOP page uses the same one).

let token = localStorage.getItem("limo_token") || "";

export const getToken = () => token;

export function askToken(text) {
  const given = prompt(text, "");
  if (given === null) return false;
  token = given.trim();
  localStorage.setItem("limo_token", token);
  return true;
}

const headers = () => (token ? { Authorization: `Bearer ${token}` } : {});

// POST /call/<name>: the result, or an Error with the robot's own explanation
export async function call(name, args = {}) {
  const r = await fetch(`/call/${name}`, {
    method: "POST",
    headers: { "Content-Type": "application/json", ...headers() },
    body: JSON.stringify(args),
  });
  const body = await r.json().catch(() => ({}));
  if (r.ok) return body.result;
  const error = new Error(typeof body.detail === "string" ? body.detail : `${name} failed (${r.status})`);
  error.status = r.status;
  throw error;
}

// Ask for the token until the robot accepts it
export async function logIn() {
  for (;;) {
    try {
      return await call("info");
    } catch (e) {
      if (e.status !== 401) throw e;
      if (!askToken("Token of this robot (LIMO_TOKEN in its .env)")) throw e;
    }
  }
}

// The picture of an object (its photo) as an address for an <img>, which cannot send the token itself
export async function getPhoto(key) {
  const r = await fetch(`/photo/${key}`, { headers: headers() });
  if (!r.ok) throw new Error(`no picture (${r.status})`);
  return URL.createObjectURL(await r.blob());
}

// The map when it is newer than version `since`, else null. layer "obstacles": the one it plans on
export async function getMap(since, layer = "map") {
  const r = await fetch(`/map?since=${since}&layer=${layer}`, { headers: headers() });
  if (r.status !== 200) return null;
  const info = JSON.parse(r.headers.get("X-Map"));
  const unpacked = r.body.pipeThrough(new DecompressionStream("deflate"));
  return { ...info, cells: new Uint8Array(await new Response(unpacked).arrayBuffer()) };
}
