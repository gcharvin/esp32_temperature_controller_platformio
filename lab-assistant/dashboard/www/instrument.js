import { wifiForm, wifiPath } from "./wifi.js?v=1";
import { showBenchFirmware } from "./firmware.js?v=1";

const LIVE_METRICS = {
  temperature_c: "NTC temperature",
  setpoint_c: "Active setpoint",
  output_percent: "Requested heater output",
  ambient_c: "Ambient temperature",
  ntc_mv: "NTC voltage",
};
const TABS = ["Live", "Control", "Operation", "Display", "Network", "Firmware"];

function element(tag, text, className) {
  const node = document.createElement(tag);
  if (text) node.textContent = text;
  if (className) node.className = className;
  return node;
}

class NoirbleuLabInstrument extends HTMLElement {
  #hass;
  #entry;
  #entities = [];
  #groups = new Map();
  #cards = [];
  #tab = "Live";
  #loading;
  #ready = false;
  #firmwarePath;
  #root;

  constructor() {
    super();
    this.#root = this.attachShadow({ mode: "open" });
    const sheet = element("link");
    sheet.rel = "stylesheet";
    sheet.href = new URL("./home.css?v=6", import.meta.url).href;
    this.#root.append(sheet);
    const shell = element("main", null, "workspace instrument-workspace");
    shell.innerHTML = `
      <header class="masthead">
        <a href="/lab-assistant/home">Lab Assistant</a>
        <h1>Instrument</h1>
      </header>
      <nav class="instrument-tabs" aria-label="Instrument views"></nav>
      <section id="instrument-panel" aria-live="polite"></section>`;
    this.#root.append(shell);
  }

  setConfig(_config) {}

  set hass(value) {
    this.#hass = value;
    const entry = new URLSearchParams(location.search).get("entry");
    if (entry !== this.#entry) {
      this.#entry = entry;
      this.#ready = false;
      this.#loading = null;
      this.#groups.clear();
      this.#firmwarePath = null;
      this.#tab = "Live";
    }
    if (!this.#ready && !this.#loading) this.#loading = this.#load();
    for (const card of this.#cards) card.hass = value;
    this.#updateLive();
  }

  async #load() {
    const entry = this.#entry;
    const panel = this.#root.querySelector("#instrument-panel");
    panel.textContent = entry ? "Loading instrument…" : "Select an instrument from Lab Assistant.";
    try {
      if (!entry) return;
      const registry = await this.#hass.callWS({ type: "config/entity_registry/list" });
      if (this.#entry !== entry) return;
      this.#entities = registry.filter((item) =>
        item.platform === "lab_assistant" && item.config_entry_id === entry && !item.disabled_by
      );
      if (!this.#entities.length) {
        panel.textContent = "This instrument has no enabled entities.";
        return;
      }
      if (this.#hass.user?.is_admin) {
        const path = `lab_assistant/instruments/${encodeURIComponent(entry)}/firmware`;
        const firmware = await this.#hass.callApi("GET", path).catch(() => null);
        if (this.#entry !== entry) return;
        if (firmware) this.#firmwarePath = path;
      }
      const temperature = this.#hass.states[this.#find("temperature_c")];
      this.#root.querySelector("h1").textContent =
        temperature?.attributes.friendly_name?.replace(/ Temperature$/, "") || "Temperature instrument";
      for (const item of this.#entities) {
        const group = this.#hass.states[item.entity_id]?.attributes.lab_settings_group;
        if (group) this.#groups.set(item.entity_id, group);
      }
      this.#ready = true;
      await this.#render();
    } catch (error) {
      if (this.#entry === entry) panel.textContent = error.message || "Could not load the instrument.";
    }
  }

  #find(key) {
    return this.#entities.find((item) => item.unique_id.endsWith(`:${key}`))?.entity_id;
  }

  #updateLive() {
    for (const value of this.#root.querySelectorAll("[data-entity]")) {
      const state = this.#hass.states[value.dataset.entity];
      const raw = state?.state;
      if (raw == null || raw === "unknown" || raw === "unavailable") {
        value.textContent = "Unavailable";
        continue;
      }
      const numeric = raw !== "" && Number.isFinite(Number(raw));
      const formatted = numeric ? Number(raw).toLocaleString(undefined, { maximumFractionDigits: 2 }) : raw;
      value.textContent = `${formatted} ${state.attributes.unit_of_measurement ?? ""}`.trim();
    }
    const sample = this.#root.querySelector("#sample-age");
    if (!sample) return;
    const state = this.#hass.states[this.#find("temperature_c")];
    const age = state?.attributes.sample_age_at_receipt;
    const observed = Date.parse(state?.last_reported ?? state?.last_updated);
    sample.textContent = state?.state === "unavailable" ? "Measurement unavailable"
      : Number.isFinite(age) && Number.isFinite(observed)
        ? `Estimated sample age ≤ ${(age + Math.max(0, Date.now() - observed) / 1000).toFixed(2)} s`
        : "Host receipt time";
  }

  async #addCard(parent, config) {
    const helpers = await window.loadCardHelpers();
    if (!parent.isConnected) return;
    const card = helpers.createCardElement(config);
    card.hass = this.#hass;
    this.#cards.push(card);
    parent.append(card);
  }

  async #render() {
    this.#cards = [];
    const nav = this.#root.querySelector("nav");
    nav.replaceChildren();
    for (const tab of TABS) {
      if (tab === "Firmware" ? !this.#firmwarePath
        : tab !== "Live" && ![...this.#groups.values()].includes(tab)) continue;
      const button = element("button", tab, "quiet");
      button.type = "button";
      button.setAttribute("aria-pressed", String(this.#tab === tab));
      button.onclick = () => {
        if (this.#tab === tab) return;
        this.#tab = tab;
        this.#render().catch((error) => {
          this.#root.querySelector("#instrument-panel").textContent = error.message;
        });
      };
      nav.append(button);
    }
    const stack = element("div", null, "instrument-stack");
    this.#root.querySelector("#instrument-panel").replaceChildren(stack);
    if (this.#tab === "Firmware") {
      await showBenchFirmware(this.#hass, stack, this.#firmwarePath);
      return;
    }
    if (this.#tab === "Live") {
      const metrics = element("div", null, "instrument-metrics");
      for (const [key, title] of Object.entries(LIVE_METRICS)) {
        const entity = this.#find(key);
        if (!entity) continue;
        const block = element("div", null, "surface");
        const value = element("strong", null, "value");
        value.dataset.entity = entity;
        block.append(element("p", title, "muted"), value);
        metrics.append(block);
      }
      const foot = element("p", null, "muted live-status");
      const status = this.#find("message");
      if (status) {
        const reading = element("span");
        reading.dataset.entity = status;
        foot.append(reading);
      }
      const age = element("span");
      age.id = "sample-age";
      foot.append(age);
      stack.append(metrics, foot);
      this.#updateLive();
      const series = [
        { entity: this.#find("temperature_c"), name: "Measured" },
        { entity: this.#find("setpoint_c"), name: "Setpoint" },
      ].filter(({ entity }) => entity);
      if (series.length) {
        await this.#addCard(stack, { type: "history-graph", title: "Temperature history", hours_to_show: 1, entities: series });
      }
      return;
    }
    if (this.#tab === "Control" && this.#find("pid_stop")) {
      stack.append(element("p", "Use Stop PID before editing the gains, probe resistance or upper limit.", "muted"));
    }
    if (this.#tab === "Network" && this.#find("setting:baud")) {
      stack.append(element("p", "Network and serial settings apply after a controller restart. If you change the baud rate or framing, use Reconfigure in the Home Assistant integration after restarting.", "muted"));
    }
    const rows = this.#entities
      .filter(({ entity_id }) => this.#groups.get(entity_id) === this.#tab)
      .map(({ entity_id, name, original_name }) => ({ entity: entity_id, name: name ?? original_name ?? undefined }));
    if (this.#tab === "Control") {
      for (const key of ["pid_start", "pid_stop"]) {
        const entity = this.#find(key);
        if (entity) rows.push({ entity, name: key === "pid_start" ? "Start PID" : "Stop PID" });
      }
    }
    await this.#addCard(stack, { type: "entities", title: this.#tab, entities: rows, show_header_toggle: false });
    if (stack.isConnected && this.#tab === "Network" && this.#hass.user?.is_admin
        && this.#hass.states[this.#find("temperature_c")]?.attributes.usb_wifi_configuration) {
      await this.#addPasswords(stack);
    }
  }

  async #addPasswords(stack) {
    const path = wifiPath(this.#entry);
    const surface = element("section", null, "surface");
    surface.append(element("h2", "Wi-Fi credentials"), element("p", "Settings are sent to the controller over USB.", "muted"));
    stack.append(surface);
    let status;
    try {
      status = await this.#hass.callApi("GET", path);
    } catch (error) {
      surface.append(element("p", error.body?.message || "Connect the controller to edit Wi-Fi credentials.", "muted"));
      return;
    }
    if (!surface.isConnected) return;
    surface.append(wifiForm(this.#hass, path, status));
    if (status.ap_password_supported) {
      surface.append(wifiForm(this.#hass, path, status, { accessPoint: true }));
    }
  }
}

if (!customElements.get("noirbleu-lab-instrument")) {
  customElements.define("noirbleu-lab-instrument", NoirbleuLabInstrument);
}
