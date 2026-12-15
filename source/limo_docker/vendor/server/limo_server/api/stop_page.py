"""The STOP page: one big button, for any phone or laptop browser."""
# The token is asked once and kept in the browser (localStorage); the page polls /health for the state.
STOP_PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>LIMO STOP</title>
<style>
body { margin: 0; font-family: sans-serif; background: #111; color: #eee; text-align: center; }
#stop { width: 90vw; height: 60vh; margin: 4vh auto 2vh; display: block; border: 0; border-radius: 3vh;
        background: #d00; color: #fff; font-size: 14vmin; font-weight: bold; }
#stop:active { background: #900; }
#release { font-size: 5vmin; padding: 1vh 4vw; border-radius: 1vh; }
#state { font-size: 5vmin; margin: 2vh; }
</style></head><body>
<button id="stop">STOP</button>
<div id="state">...</div>
<button id="release">release e-stop</button>
<script>
function token() {
  let t = localStorage.getItem("limo_token");
  if (t === null) { t = prompt("LIMO token (empty if the server has none)") || ""; localStorage.setItem("limo_token", t); }
  return t;
}
async function estop(on) {
  const t = token();
  const r = await fetch("/call/estop", {method: "POST", body: JSON.stringify({on: on}),
    headers: Object.assign({"Content-Type": "application/json"}, t ? {"Authorization": "Bearer " + t} : {})});
  if (r.status === 401) { localStorage.removeItem("limo_token"); alert("wrong token, try again"); }
  else if (!r.ok) alert("failed: " + r.status + " " + await r.text());
  poll();
}
async function poll() {
  const el = document.getElementById("state");
  try {
    const h = await (await fetch("/health", {cache: "no-store"})).json();
    el.textContent = (h.name || "LIMO") + ": " + (h.estop ? "E-STOP ON" : "e-stop off");
    el.style.color = h.estop ? "#f55" : "#5d5";
  } catch (e) { el.textContent = "robot not reachable"; el.style.color = "#fa0"; }
}
document.getElementById("stop").onclick = () => estop(true);
document.getElementById("release").onclick = () => { if (confirm("Release the e-stop? The robot can move again.")) estop(false); };
setInterval(poll, 1000); poll();
</script></body></html>
"""
