// The jobs page: everything the robot can run (jobs.yaml), with its output.

import { call } from "./api.js";

const LINES = 2000;

export class JobsPage {
  constructor(list, log, tell) {
    this.list = list;
    this.log = log;
    this.tell = tell;
    this.lines = [];
    this.cards = {};
  }

  async load() {
    const jobs = await call("jobs").catch(() => []);      // a server without jobs has no such function
    this.list.replaceChildren();
    this.cards = {};
    for (const job of jobs) {
      const card = document.createElement("div");
      card.className = "job";
      card.innerHTML = '<header><b></b><span class="chip"></span><button></button></header><p></p><div></div>';
      card.querySelector("b").textContent = job.name;
      card.querySelector("p").textContent = job.doc;
      const inputs = {};
      for (const [key, value] of Object.entries(job.params)) {
        const label = document.createElement("label");
        const input = inputs[key] = document.createElement("input");
        input.value = value;
        label.append(key, input);
        card.lastElementChild.append(label);
      }
      const button = card.querySelector("button");
      button.onclick = () => this.tell(async () => {
        if (button.textContent === "Stop") return call("halt", { name: job.name });
        const params = Object.entries(inputs).map(([k, i]) => `${k}=${i.value.trim()}`).join(" ");
        return call("run", { name: job.name, params });
      });
      this.cards[job.name] = { chip: card.querySelector(".chip"), button };
      this.list.append(card);
    }
  }

  states(states) {
    for (const [name, state] of Object.entries(states || {})) {
      const card = this.cards[name];
      if (!card) continue;
      card.chip.textContent = state;
      card.chip.className = "chip" + (state === "running" ? " good" : state.startsWith("failed") ? " bad" : "");
      card.button.textContent = state === "running" || state === "stopping" ? "Stop" : "Start";
      card.button.disabled = state === "stopping";
    }
  }

  clear() {
    this.lines = [];
  }

  add(lines) {
    this.lines = this.lines.concat(lines).slice(-LINES);
    if (!this.log.offsetParent) return;                   // not on screen: drawn when it is opened
    this.show();
  }

  show() {
    const atEnd = this.log.scrollTop + this.log.clientHeight >= this.log.scrollHeight - 30;
    this.log.textContent = this.lines.join("\n");
    if (atEnd) this.log.scrollTop = this.log.scrollHeight;
  }
}
