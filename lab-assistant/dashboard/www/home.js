import { wifiForm, wifiPath } from "./wifi.js?v=1";

const FLOW = "config/config_entries/flow";
const METRICS = {
  temperature_c: "Temperature",
  setpoint_c: "Active setpoint",
  output_percent: "Requested heat output",
};
const SOURCES = {
  serial: ["usb-port", "USB / RS-232", "Connect a bench temperature controller."],
  esphome: ["wifi", "Wi-Fi · ESPHome", "Use a temperature sensor paired with Home Assistant."],
  simulator: ["flask-outline", "Simulator", "Try the setup with a virtual controller."],
};
const ERRORS = {
  cannot_connect: "The controller did not respond. Check the mapped port, baud rate and framing. Close any other program using the port.",
  cannot_connect_windows: "The controller did not respond. Open Lab Assistant from the Windows shortcut and disconnect any Qt console or serial monitor using the port. Check the baud rate and framing.",
  invalid_port: "Enter a Windows port such as COM4 or a Linux device path such as /dev/lab-assistant.",
  no_temperature: "This ESPHome sensor has no usable temperature reading. Check that the device is online.",
  already_configured: "This instrument is already in your inventory.",
};
const pause = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

function node(tag, name, value) {
  const element = document.createElement(tag);
  if (name) element.className = name;
  if (value) element.textContent = value;
  return element;
}

class NoirbleuLabHome extends HTMLElement {
  #hass;
  #registry = [];
  #loaded = false;
  #root;
  #phase = "choose";
  #source;
  #flow;
  #entry;
  #firstReading;
  #busy = false;
  #wifiEntry;

  constructor() {
    super();
    this.#root = this.attachShadow({ mode: "open" });
    const stylesheet = node("link");
    stylesheet.rel = "stylesheet";
    stylesheet.href = new URL("./home.css?v=6", import.meta.url).href;
    this.#root.append(stylesheet);
    const main = node("main", "workspace");
    main.innerHTML = `
      <header class="masthead">
        <div class="wordmark"><span class="mark" aria-hidden="true">N</span> NOIRBLEU</div>
        <div class="masthead-row">
          <h1>Lab Assistant</h1>
          <a id="device-builder" class="tool-link" target="_blank" rel="noopener" hidden>ESPHome Device Builder ↗</a>
        </div>
      </header>
      <div class="columns">
        <section class="surface" aria-labelledby="setup-title">
          <h2 id="setup-title">Add an instrument</h2>
          <ol class="steps" aria-label="Setup progress">
            <li data-phase="choose">Connection</li>
            <li data-phase="check">Test</li>
            <li data-phase="done">First reading</li>
          </ol>
          <div id="wizard"></div>
          <p id="feedback" aria-live="polite"></p>
        </section>
        <section class="surface" aria-labelledby="inventory-title">
          <div class="section-title">
            <h2 id="inventory-title">Instruments</h2>
            <button type="button" class="quiet" data-action="refresh">Refresh</button>
          </div>
          <div id="instruments"></div>
        </section>
      </div>
      <dialog id="wifi-dialog" aria-labelledby="wifi-title">
        <div class="section-title">
          <h2 id="wifi-title">Configure Wi-Fi over USB</h2>
          <button type="button" class="quiet" data-action="close-wifi">Close</button>
        </div>
        <div id="wifi-content"></div>
      </dialog>`;
    this.#root.append(main);
    main.addEventListener("click", (event) => {
      const { action, source, entry } = event.target.closest("button")?.dataset ?? {};
      if (source) this.#choose(source);
      if (action === "back" || action === "another") this.#reset();
      if (action === "refresh") this.#refreshRegistry().catch(() => this.#inventoryError());
      if (action === "detect-ports") this.#detectPorts(event.target.closest("form"));
      if (action === "configure-wifi") this.#openWifi(entry);
      if (action === "close-wifi") this.#root.querySelector("#wifi-dialog").close();
      if (action === "refresh-esphome") {
        this.#refreshRegistry().then(() => this.#showForm()).catch(() => {
          this.#feedback("Could not reload the ESPHome sensors.", true);
        });
      }
    });
    main.addEventListener("submit", (event) => {
      if (!event.target.closest("#wizard")) return;
      event.preventDefault();
      this.#test(new FormData(event.target));
    });
    const dialog = main.querySelector("#wifi-dialog");
    dialog.addEventListener("cancel", (event) => {
      if (dialog.querySelector("[data-action=close-wifi]").disabled) event.preventDefault();
    });
    dialog.addEventListener("close", () => {
      this.#wifiEntry = null;
      dialog.querySelector("#wifi-content").replaceChildren();
    });
  }

  setConfig(_config) {}

  set hass(value) {
    const first = !this.#hass;
    this.#hass = value;
    if (first) {
      this.#showChoices();
      this.#refreshRegistry().catch(() => this.#inventoryError());
      if (value.user?.is_admin) this.#linkDeviceBuilder();
    }
    this.#showInstruments();
    this.#updateReading();
  }

  async #linkDeviceBuilder() {
    try {
      const { port, url } = await this.#hass.callApi("GET", "lab_assistant/device_builder");
      const target = url ? new URL(url) : new URL(`http://${window.location.hostname}:${port}/`);
      if (!["http:", "https:"].includes(target.protocol)) return;
      const link = this.#root.querySelector("#device-builder");
      link.href = target.href;
      link.hidden = false;
    } catch (_error) {
      // The launcher is available only when this dashboard is backed by Lab Assistant.
    }
  }

  #state() {
    this.#root.querySelectorAll(".steps li").forEach((item) => {
      if (item.dataset.phase === this.#phase) item.setAttribute("aria-current", "step");
      else item.removeAttribute("aria-current");
    });
  }

  #feedback(message, error = false) {
    const output = this.#root.querySelector("#feedback");
    output.textContent = message;
    output.classList.toggle("error", error);
  }

  #showChoices() {
    this.#phase = "choose";
    this.#state();
    const wizard = this.#root.querySelector("#wizard");
    wizard.replaceChildren();
    if (!this.#hass.user?.is_admin) {
      wizard.append(node("p", "muted", "Ask a Home Assistant administrator to add an instrument."));
      return;
    }
    for (const [source, [icon, title, detail]] of Object.entries(SOURCES)) {
      const button = node("button", "source");
      button.type = "button";
      button.dataset.source = source;
      const symbol = node("ha-icon", "source-icon");
      symbol.setAttribute("icon", `mdi:${icon}`);
      symbol.setAttribute("aria-hidden", "true");
      const copy = node("span", "source-copy");
      copy.append(node("strong", "", title), node("span", "muted", detail));
      button.append(symbol, copy, node("span", "source-arrow", "›"));
      wizard.append(button);
    }
  }

  async #choose(source) {
    if (this.#busy || !this.#hass.user?.is_admin) return;
    this.#source = source;
    this.#busy = true;
    this.#feedback("Preparing setup…");
    try {
      const menu = await this.#hass.callApi("POST", FLOW, { handler: "lab_assistant" });
      this.#flow = menu.flow_id;
      this.#phase = "check";
      if (source === "simulator") {
        this.#showForm();
      } else {
        const step = await this.#submit({ next_step_id: source });
        if (step.type !== "form") throw new Error("The setup form could not be opened.");
        if (source === "esphome") await this.#refreshRegistry();
        this.#showForm();
      }
      this.#feedback("");
    } catch (error) {
      this.#feedback(error.message || "Could not start instrument setup.", true);
      await this.#abortFlow();
      this.#showChoices();
    } finally {
      this.#busy = false;
    }
  }

  #showForm() {
    this.#state();
    const wizard = this.#root.querySelector("#wizard");
    const form = node("form");
    form.append(node("h3", "", SOURCES[this.#source][1]));
    let disabled = false;
    if (this.#source === "serial") {
      form.innerHTML += `
        <div class="port-field">
          <label>Serial port <input name="port" list="detected-ports"
            placeholder="COM4 or /dev/ttyUSB0" aria-describedby="port-hint" required></label>
          <button type="button" class="quiet" data-action="detect-ports">Detect ports</button>
        </div>
        <datalist id="detected-ports"></datalist>
        <p class="muted hint" id="port-hint" aria-live="polite"></p>
        <div class="fields">
          <label>Baud rate <select name="baud">
            ${[9600, 19200, 38400, 57600, 115200, 230400].map((rate) =>
              `<option value="${rate}"${rate === 115200 ? " selected" : ""}>${rate}</option>`).join("")}
          </select></label>
          <label>Serial framing <select name="framing">
            <option>8N1</option><option>8E1</option><option>8O1</option><option>8N2</option>
          </select></label>
        </div>`;
    } else if (this.#source === "esphome") {
      const candidates = this.#registry.filter(({ platform, entity_id }) =>
        platform === "esphome" && entity_id.startsWith("sensor.") &&
        this.#hass.states[entity_id]?.attributes.device_class === "temperature"
      );
      if (candidates.length) {
        const control = node("label", "", "Temperature sensor");
        const choices = node("select");
        choices.name = "entity_id";
        for (const { entity_id } of candidates) {
          choices.add(new Option(this.#hass.states[entity_id].attributes.friendly_name ?? entity_id, entity_id));
        }
        control.append(choices);
        form.append(control);
      } else {
        disabled = true;
        form.innerHTML += `<p class="muted">Pair the device in <a href="/config/integrations/dashboard" target="_blank" rel="noopener">Devices &amp; services</a> using ESPHome, then refresh the list.</p>
          <button class="quiet" type="button" data-action="refresh-esphome">Refresh sensors</button>`;
      }
    } else {
      form.append(node("p", "muted", "The virtual controller supplies a live temperature and an adjustable setpoint."));
    }
    const actions = node("div", "actions");
    const back = node("button", "quiet", "Back");
    back.type = "button";
    back.dataset.action = "back";
    const test = node("button", "primary", "Test connection");
    test.type = "submit";
    test.disabled = disabled;
    actions.append(back, test);
    form.append(actions);
    wizard.replaceChildren(form);
    form.querySelector("input, select, button[type=submit]:enabled")?.focus();
    if (this.#source === "serial") this.#detectPorts(form);
  }

  async #detectPorts(form) {
    const port = form.elements.port;
    const list = form.querySelector("#detected-ports");
    const button = form.querySelector("[data-action=detect-ports]");
    const hint = form.querySelector("#port-hint");
    button.disabled = true;
    hint.textContent = "Looking for serial ports…";
    try {
      const { ports, windows_online: windowsOnline } = await this.#hass.callWS({
        type: "lab_assistant/serial_ports",
      });
      if (!form.isConnected) return;
      const label = ({ port, description, host }) => `${port} · ${description} · ${host}`;
      list.replaceChildren(...ports.map((device) => {
        const option = node("option");
        option.value = device.port;
        option.label = label(device);
        return option;
      }));
      const usb = ports.filter((device) => device.usb);
      if (!port.value.trim() && usb.length === 1) port.value = usb[0].port;
      const selected = ports.find((device) => device.port === port.value);
      if (selected) {
        hint.textContent = label(selected);
      } else if (ports.length) {
        hint.textContent = "Choose a detected port from the field or enter its name.";
      } else {
        hint.textContent = windowsOnline ? "No serial ports detected. Plug in the instrument and try again."
          : "No serial ports detected. On Windows, open Lab Assistant from the desktop shortcut.";
      }
    } catch (_error) {
      hint.textContent = "Could not detect ports. Try again or enter the port manually.";
    } finally {
      button.disabled = false;
    }
  }

  #submit(data) {
    return this.#hass.callApi("POST", `${FLOW}/${this.#flow}`, data);
  }

  async #test(fields) {
    if (this.#busy || !this.#flow || this.#phase !== "check") return;
    this.#busy = true;
    const form = this.#root.querySelector("form");
    const submit = form.querySelector("[type=submit]");
    submit.disabled = true;
    this.#feedback("Testing connection…");
    try {
      const payload = Object.fromEntries(fields);
      if (this.#source === "serial") payload.baud = Number(payload.baud);
      if (this.#source === "simulator") payload.next_step_id = "simulator";
      const result = await this.#submit(payload);
      if (result.type === "form") {
        const code = Object.values(result.errors ?? {})[0];
        this.#feedback(ERRORS[code] ?? "The connection test failed.", true);
        return;
      }
      if (result.type === "abort") {
        this.#flow = null;
        this.#showChoices();
        this.#feedback(ERRORS[result.reason] ?? "Instrument setup ended before the connection was verified.", true);
        await this.#refreshRegistry();
        return;
      }
      if (result.type !== "create_entry") throw new Error("The connection was not confirmed.");
      this.#flow = null;
      this.#entry = result.result.entry_id;
      this.#phase = "done";
      this.#firstReading = null;
      this.#state();
      this.#feedback("");
      const wizard = this.#root.querySelector("#wizard");
      const status = node("div", "success");
      status.append(node("span", "badge", "Connection verified"), node("h3", "", result.title));
      const reading = node("div", "first-reading", "Waiting for the first valid measurement…");
      reading.id = "first-reading";
      reading.setAttribute("aria-live", "polite");
      const another = node("button", "quiet", "Add another instrument");
      another.type = "button";
      another.dataset.action = "another";
      wizard.replaceChildren(status, reading, another);
      if (this.#source === "serial") {
        const wifi = this.#wifiButton(this.#entry);
        wifi.id = "first-reading-wifi";
        wifi.hidden = true;
        wizard.insertBefore(wifi, another);
      }
      this.#refreshAfterSetup(this.#entry);
    } catch (error) {
      this.#feedback(error.message || "Could not test the connection.", true);
    } finally {
      submit.disabled = false;
      this.#busy = false;
    }
  }

  async #abortFlow() {
    const flow = this.#flow;
    this.#flow = null;
    if (flow) await this.#hass.callApi("DELETE", `${FLOW}/${flow}`).catch(() => {});
  }

  async #reset() {
    if (this.#busy) return;
    this.#entry = this.#firstReading = null;
    await this.#abortFlow();
    this.#feedback("");
    this.#showChoices();
  }

  async #refreshRegistry() {
    this.#registry = await this.#hass.callWS({ type: "config/entity_registry/list" });
    this.#loaded = true;
    this.#showInstruments();
    this.#updateReading();
  }

  async #refreshAfterSetup(entry) {
    try {
      for (let attempt = 0; attempt < 20 && this.isConnected && this.#entry === entry; attempt++) {
        await this.#refreshRegistry();
        if (this.#temperatureEntity(entry)) return;
        await pause(300);
      }
    } catch (_error) {
      this.#inventoryError();
    }
  }

  #metric(entry) {
    return Object.keys(METRICS).find((key) => entry.unique_id?.endsWith(`:${key}`));
  }

  #temperatureEntity(configEntry) {
    return this.#registry.find((entry) => entry.platform === "lab_assistant"
      && entry.config_entry_id === configEntry && this.#metric(entry) === "temperature_c");
  }

  #displayValue(state) {
    if (!state || state.state.trim() === "" || !Number.isFinite(Number(state.state))) return null;
    return { value: Number(state.state).toLocaleString(undefined, { maximumFractionDigits: 2 }),
      unit: state.attributes.unit_of_measurement ?? "" };
  }

  #updateReading() {
    const reading = this.#root.querySelector("#first-reading");
    if (!reading) return;
    const entry = this.#temperatureEntity(this.#entry);
    const state = entry && this.#hass.states[entry.entity_id];
    const wifi = this.#root.querySelector("#first-reading-wifi");
    if (wifi) wifi.hidden = !state?.attributes.usb_wifi_configuration;
    if (this.#firstReading) return;
    const result = this.#displayValue(state);
    if (result) {
      this.#firstReading = result;
      reading.replaceChildren(node("span", "muted", "First measurement"),
        node("strong", "value", `${result.value} ${result.unit}`.trim()));
    }
  }

  #wifiButton(entry) {
    const button = node("button", "quiet wifi-button", "Configure Wi-Fi");
    button.type = "button";
    button.dataset.action = "configure-wifi";
    button.dataset.entry = entry;
    return button;
  }

  async #openWifi(entry) {
    const dialog = this.#root.querySelector("#wifi-dialog");
    if (dialog.open || !this.#hass.user?.is_admin) return;
    this.#wifiEntry = entry;
    const close = dialog.querySelector("[data-action=close-wifi]");
    const content = dialog.querySelector("#wifi-content");
    const loading = node("p", "muted", "Reading USB controller…");
    content.replaceChildren(loading);
    dialog.showModal();
    const path = wifiPath(entry);
    try {
      const status = await this.#hass.callApi("GET", path);
      if (this.#wifiEntry !== entry) return;
      const form = wifiForm(this.#hass, path, status, { onBusy: (busy) => { close.disabled = busy; } });
      content.replaceChildren(form);
      form.elements.ssid.focus();
    } catch (error) {
      if (this.#wifiEntry === entry) loading.textContent = error.body?.message || "Could not read the Wi-Fi settings over USB.";
    }
  }

  #inventoryError() {
    if (!this.#loaded) {
      this.#root.querySelector("#instruments").replaceChildren(node("p", "muted", "Could not load instruments. Select Refresh to retry."));
    }
  }

  #showInstruments() {
    if (!this.#hass || !this.#loaded) return;
    const inventory = this.#root.querySelector("#instruments");
    const devices = new Map();
    for (const entry of this.#registry) {
      if (entry.platform !== "lab_assistant" || !this.#metric(entry) || entry.disabled_by) continue;
      const entries = devices.get(entry.config_entry_id) ?? [];
      entries.push(entry);
      devices.set(entry.config_entry_id, entries);
    }
    if (!devices.size) {
      inventory.replaceChildren(node("p", "empty muted", "No instruments are connected. Add one to see its measurements here."));
      return;
    }
    const cards = [];
    for (const entries of devices.values()) {
      const temperature = entries.find((entry) => this.#metric(entry) === "temperature_c");
      const state = temperature && this.#hass.states[temperature.entity_id];
      const fullName = state?.attributes.friendly_name ?? "Temperature instrument";
      const device = node("article", "instrument");
      device.append(node("h3", "", fullName.replace(/ Temperature$/, "")));
      const metrics = node("dl");
      for (const key of Object.keys(METRICS)) {
        const entry = entries.find((item) => this.#metric(item) === key);
        if (!entry) continue;
        const reading = this.#displayValue(this.#hass.states[entry.entity_id]);
        const stat = node("div", "metric");
        stat.append(node("dt", "", METRICS[key]), node("dd", "", reading ? `${reading.value} ${reading.unit}`.trim() : "Unavailable"));
        metrics.append(stat);
      }
      device.append(metrics);
      if (temperature) {
        const detail = node("a", "instrument-link", "Open instrument");
        detail.href = `/lab-assistant/instrument?entry=${encodeURIComponent(temperature.config_entry_id)}`;
        device.append(detail);
      }
      if (this.#hass.user?.is_admin && state?.attributes.usb_wifi_configuration) {
        device.append(this.#wifiButton(temperature.config_entry_id));
      }
      cards.push(device);
    }
    inventory.replaceChildren(...cards);
  }
}

if (!customElements.get("noirbleu-lab-home")) {
  customElements.define("noirbleu-lab-home", NoirbleuLabHome);
}
