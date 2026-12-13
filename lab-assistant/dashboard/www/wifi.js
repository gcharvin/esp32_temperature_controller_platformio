const pause = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

function node(tag, text, cls) {
  const element = document.createElement(tag);
  if (text) element.textContent = text;
  if (cls) element.className = cls;
  return element;
}

function button(text, type = "button", cls = "quiet") {
  const control = node("button", text, cls);
  control.type = type;
  return control;
}

function field(name, label, type, maximum) {
  const input = node("input");
  input.name = name;
  input.type = type;
  input.maxLength = maximum;
  input.required = true;
  input.autocomplete = type === "password" ? "new-password" : "off";
  if (type === "password") input.minLength = 8;
  const wrapper = node("label", label);
  wrapper.append(input);
  return [wrapper, input];
}

function connectionText(status) {
  if (status.restart_required) return "Restart the controller to apply the saved Wi-Fi settings.";
  if (status.wifi_ip) return `Wi-Fi IP address: ${status.wifi_ip}`;
  return "The controller has no Wi-Fi address.";
}

export function wifiPath(entry) {
  return `lab_assistant/instruments/${encodeURIComponent(entry)}/wifi`;
}

export function wifiForm(hass, path, status, { accessPoint = false, onBusy = () => {} } = {}) {
  const form = node("form", null, "wifi-form");
  form.autocomplete = "off";
  const fields = node("fieldset");
  const ip = node("p", connectionText(status), "muted hint");
  const feedback = node("p", null, "wifi-feedback");
  feedback.setAttribute("aria-live", "polite");
  const actions = node("div", null, "actions");
  const save = button(accessPoint ? "Save access point password" : "Save Wi-Fi settings", "submit", "primary");
  actions.append(save);
  let busy = false;
  let ssid;

  function setBusy(value) {
    busy = fields.disabled = value;
    for (const action of actions.querySelectorAll("button")) action.disabled = value;
    onBusy(value);
  }

  function message(text, error = false) {
    feedback.textContent = text;
    feedback.classList.toggle("error", error);
  }

  async function restart(saved) {
    const prefix = saved ? "Settings saved. " : "";
    message(`${prefix}Requesting controller restart…`);
    const result = await hass.callApi("POST", path, { command: "restart" });
    ip.textContent = "Waiting for the controller to reconnect over USB…";
    let rebooted;
    for (let attempt = 0; attempt < 25 && form.isConnected; attempt++) {
      await pause(900);
      const current = await hass.callApi("GET", path).catch(() => null);
      if (current?.boot_id && current.boot_id !== result.previous_boot_id) {
        rebooted = current;
        if (current.wifi_ip || !current.ssid) break;
        message("Controller restarted. Waiting for its Wi-Fi address…");
      }
    }
    if (rebooted) {
      ip.textContent = connectionText(rebooted);
      message("Controller restarted.");
    } else {
      message(`${prefix}Restart was requested. The controller has yet to reconnect over USB.`, true);
    }
  }

  const [passwordLabel, password] = field("password", accessPoint ? "Access point password" : "Wi-Fi password", "password", 63);
  if (!accessPoint) {
    const [ssidLabel, input] = field("ssid", "Wi-Fi network name (SSID)", "text", 32);
    ssid = input;
    ssid.value = status.ssid;
    fields.append(ip, ssidLabel);
    if (status.wifi_tools) {
      const scan = button("Scan for Wi-Fi networks");
      const detected = node("select");
      detected.setAttribute("aria-label", "Detected Wi-Fi networks");
      detected.hidden = true;
      detected.onchange = () => {
        if (detected.value && ssid.value !== detected.value) {
          ssid.value = detected.value;
          password.value = "";
        }
      };
      scan.onclick = async () => {
        if (busy) return;
        setBusy(true);
        detected.hidden = true;
        message("Scanning from the ESP32…");
        try {
          let result = await hass.callApi("POST", path, { command: "wifi_scan_start" });
          for (let attempt = 0; result.status === "running" && attempt < 16 && form.isConnected; attempt++) {
            await pause(850);
            result = await hass.callApi("POST", path, { command: "wifi_scan_status" });
          }
          if (result.status !== "complete") {
            message("The scan did not complete. Try again or enter the SSID manually.", true);
            return;
          }
          detected.replaceChildren(new Option("Select a detected network", ""));
          const networks = result.networks ?? [];
          for (const { ssid: name, rssi } of [...networks].sort((a, b) => b.rssi - a.rssi)) {
            detected.add(new Option(`${name} (${rssi} dBm)`, name));
          }
          detected.hidden = !networks.length;
          message(networks.length ? "Select a detected network or enter an SSID manually." : "No networks found. Enter the SSID manually.");
        } catch (error) {
          message(error.body?.message || "Could not scan for Wi-Fi networks over USB.", true);
        } finally {
          setBusy(false);
        }
      };
      const scanRow = node("div", null, "wifi-scan");
      scanRow.append(scan, detected);
      fields.append(scanRow);
      fields.append(node("p", "Stop the PID and any acquisition before restarting.", "muted hint"));
      const saveRestart = button("Save and restart", "submit");
      saveRestart.value = "restart";
      const restartOnly = button("Restart ESP32");
      restartOnly.onclick = async () => {
        if (busy) return;
        setBusy(true);
        try {
          await restart(false);
        } catch (error) {
          message(error.body?.message || "Could not restart the controller.", true);
        } finally {
          setBusy(false);
        }
      };
      actions.append(saveRestart, restartOnly);
    } else {
      fields.append(node("p", "Update the controller firmware to scan for Wi-Fi networks and restart from here.", "muted hint"));
    }
    fields.append(passwordLabel);
    const openLabel = node("label", null, "checkbox");
    const open = node("input");
    open.type = "checkbox";
    open.onchange = () => {
      password.disabled = open.checked;
      if (open.checked) password.value = "";
    };
    openLabel.append(open, "Open network without a password");
    fields.append(openLabel);
  } else {
    fields.append(passwordLabel);
  }

  form.append(fields, feedback, actions);
  form.onsubmit = async (event) => {
    event.preventDefault();
    if (busy) return;
    const restartNow = event.submitter?.value === "restart";
    const payload = accessPoint ? { ap_password: password.value } : { ssid: ssid.value, password: password.value };
    password.value = "";
    setBusy(true);
    let saved = false;
    message("Saving to the controller over USB…");
    try {
      const result = await hass.callApi("POST", path, payload);
      saved = true;
      if (restartNow) {
        await restart(true);
      } else if (result.restart_required) {
        ip.textContent = connectionText({ restart_required: true });
        message("Saved. Restart the controller when it is safe to apply the settings.");
      } else {
        ip.textContent = "Waiting for the controller’s Wi-Fi address…";
        message("Saved. The controller is applying the settings over USB.");
        const current = await hass.callApi("GET", path).catch(() => null);
        if (current?.wifi_ip) ip.textContent = connectionText(current);
      }
    } catch (error) {
      const reason = error.body?.message || (saved ? "Restart could not be confirmed." : "Saving could not be confirmed.");
      message(saved ? `Settings saved. ${reason}` : reason, true);
    } finally {
      setBusy(false);
    }
  };
  return form;
}
