function node(tag, text, cls) {
  const element = document.createElement(tag);
  if (text) element.textContent = text;
  if (cls) element.className = cls;
  return element;
}

function field(title, type, options = {}) {
  const label = node("label", title);
  const input = node("input");
  Object.assign(input, { type, required: true, ...options });
  label.append(input);
  return [label, input];
}

function action(label, cls = "primary") {
  const button = node("button", label, cls);
  button.type = "submit";
  return button;
}

async function encodeFile(file) {
  const bytes = new Uint8Array(await file.arrayBuffer());
  let binary = "";
  for (let offset = 0; offset < bytes.length; offset += 16384) {
    binary += String.fromCharCode(...bytes.subarray(offset, offset + 16384));
  }
  return btoa(binary);
}

export async function showBenchFirmware(hass, stack, path) {
  const loading = node("p", "Reading firmware update settings…", "muted");
  stack.append(loading);
  let status;
  try {
    status = await hass.callApi("GET", path);
  } catch (error) {
    loading.textContent = error.body?.message || "Could not read the firmware update settings.";
    return;
  }
  if (!stack.isConnected) return;
  loading.remove();
  const provision = node("section", null, "surface");
  provision.append(node("h2", "Set OTA key over USB"));
  const update = node("section", null, "surface");
  update.append(node("h2", "Update Bench PID over Wi-Fi"));
  update.append(node("p", "The controller stops heating before the transfer and keeps it stopped after restarting.", "muted hint"));
  const upload = node("form");
  const [ipLabel, ip] = field("Controller Wi-Fi IP address", "text", { value: status.ip, autocomplete: "off" });
  const keyOptions = { minLength: 64, maxLength: 64, pattern: "[0-9a-fA-F]{64}", autocomplete: "new-password" };
  const [wifiKeyLabel, wifiKey] = field("OTA key (64 hex characters)", "password", keyOptions);
  const [imageLabel, image] = field("PlatformIO firmware.bin", "file", { accept: ".bin,application/octet-stream" });
  const send = action("Update firmware");
  const result = node("p", null, "muted hint");
  result.setAttribute("aria-live", "polite");
  upload.append(ipLabel, wifiKeyLabel, imageLabel, send, result);
  update.append(upload);
  upload.onsubmit = async (event) => {
    event.preventDefault();
    const file = image.files[0];
    if (send.disabled || !file) return;
    if (!file.size || file.size > 0x140000) {
      result.textContent = "Select a Bench PID firmware.bin within the 1.25 MiB OTA partition size.";
      return;
    }
    send.disabled = true;
    result.textContent = "Sending firmware and waiting for the controller to restart…";
    try {
      const body = { ip: ip.value.trim(), key: wifiKey.value, firmware: await encodeFile(file) };
      wifiKey.value = "";
      const response = await hass.callApi("POST", path, body);
      image.value = "";
      result.textContent = response.restart_confirmed ? "Firmware accepted. The controller restarted over Wi-Fi."
        : "Firmware accepted. The controller has yet to reconnect at this IP address.";
    } catch (error) {
      result.textContent = error.body?.message || "The firmware update could not be confirmed.";
    } finally {
      send.disabled = false;
    }
  };

  if (!status.usb_ota_supported) {
    provision.append(node("p", "Connect a Bench PID running the OTA-enabled firmware over USB to set its key.", "muted hint"));
  } else {
    provision.append(node("p", status.key_configured
      ? "An OTA key is configured. Saving a new key replaces it."
      : "Set a key once over USB and keep a copy for later Wi-Fi updates.", "muted hint"));
    provision.append(node("p", "Use Stop PID before changing the OTA key.", "muted hint"));
    const form = node("form");
    const [label, key] = field("New OTA key (64 hex characters)", "password", keyOptions);
    const generate = node("button", "Generate key", "quiet");
    generate.type = "button";
    generate.onclick = () => {
      const bytes = crypto.getRandomValues(new Uint8Array(32));
      key.type = "text";
      key.value = Array.from(bytes, (byte) => byte.toString(16).padStart(2, "0")).join("");
      key.select();
    };
    const save = action("Save OTA key");
    const buttons = node("div", null, "actions");
    buttons.append(generate, save);
    const feedback = node("p", null, "muted hint");
    feedback.setAttribute("aria-live", "polite");
    form.append(label, buttons, feedback);
    form.onsubmit = async (event) => {
      event.preventDefault();
      if (save.disabled) return;
      save.disabled = true;
      generate.disabled = true;
      feedback.textContent = "Saving the key to the controller…";
      try {
        await hass.callApi("POST", path, { key: key.value });
        wifiKey.value = key.value;
        key.value = "";
        key.type = "password";
        feedback.textContent = "OTA key saved.";
      } catch (error) {
        feedback.textContent = error.body?.message || "Could not save the OTA key.";
      } finally {
        save.disabled = false;
        generate.disabled = false;
      }
    };
    provision.append(form);
  }
  stack.append(provision, update);
}
