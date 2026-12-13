# Lab Assistant for Noirbleu

This development setup runs Home Assistant Container with a first
custom integration for the bench temperature controller. It shares the
serial driver and temperature simulator with the Qt console.

## Install on Windows

Use **Ubuntu 24.04 on WSL 2** with its default NAT networking. On a new
PC, run `wsl --install -d Ubuntu-24.04` from an administrator PowerShell
and complete Ubuntu's first launch. Install Docker Engine and the Compose
plugin inside Ubuntu and [give your Ubuntu account access to Docker](https://docs.docker.com/engine/install/linux-postinstall/).
The [WSL installation guide](https://learn.microsoft.com/windows/wsl/install)
and [Docker Engine guide for Ubuntu](https://docs.docker.com/engine/install/ubuntu/)
cover these initial steps.

Run setup once from the repository root in PowerShell.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\lab-assistant\start-windows.ps1 -Install
```

Setup installs [uv](https://docs.astral.sh/uv/getting-started/installation/)
from WinGet if needed, prepares Python and pySerial, and starts the Windows
serial relay, Home Assistant and ESPHome Device Builder. It checks that the
builder is reachable and that Home Assistant can list Windows serial ports
before creating the desktop and Start menu shortcuts.
You can run setup with the USB controller unplugged. Use `-Install -NoWindow`
to verify and install the shortcuts without opening the dashboard.

On subsequent launches, the **Lab Assistant** shortcut starts the container
and the relay as needed, then opens the dashboard in an Edge app window.
ESPHome Device Builder is also started by the shortcut.
Complete Home Assistant's admin onboarding on the first launch. Once
Windows detects the instrument as a COM port, add it from **USB / RS-232**.
The USB device stays attached to Windows during detection and operation.
Closing the window leaves Home Assistant running.

If Windows port detection is unavailable, rerun setup in PowerShell to
see which step failed. Relay startup errors are recorded in
`lab-assistant/.runtime/serial-relay.stderr.log`.

## Start the container

From the repository root on a host with Docker Compose:

```sh
docker compose -f lab-assistant/compose.yaml up -d
```

Open [Lab Assistant](http://127.0.0.1:18123/lab-assistant/home). On a new
installation, Home Assistant opens its account onboarding first. After
onboarding, select **Dashboard** in the sidebar. To make it the
landing dashboard, select **Set as default** for Dashboard in
**Settings → Dashboards**.

Under **Add an instrument**, choose **USB / RS-232**, **Wi-Fi · ESPHome**,
or **Simulator**. **Test connection** verifies the chosen source and
displays the first available temperature. Choose **Open instrument** in
**Instruments** for the **Live** view and temperature history. Bench
controllers with the PC protocol expose their Control, Operation, Display
and Network settings as native Home Assistant entities. These settings are
also grouped in tabs on the instrument page. Use **Stop PID** before
changing gains, probe resistance or the upper temperature limit.

The **Network** tab displays IP and MAC addresses when reported by the
firmware. Use the credentials form to send a station or access point
password to the controller over USB. Home Assistant records only whether
a password is configured. If you change serial framing or baud rate,
restart the controller and select **Reconfigure** on its Lab Assistant
integration entry to enter the new values.

The Compose stack binds the web interface to loopback by default and stores
Home Assistant runtime data and accounts in a Docker volume. The development
stack mounts the repository's `configuration.yaml` and dashboard files
read-only. To reach a Pi from another
computer, set `LAB_ASSISTANT_BIND` to the Pi's LAN IP and use that address
in the browser. The integration and shared Python driver are mounted
read-only from the checkout. Restart Home Assistant after changing the code.

## Connect the bench controller

### Windows

Plug the controller into the PC and disconnect any Qt console or serial monitor
using that port. Open **Dashboard → Add an instrument → USB / RS-232**.
Choose the detected Windows port, such as **COM4**. Use **Detect ports** to
refresh after plugging in the instrument, then select **Test connection**.
The relay keeps USB attached to Windows and is reachable on the WSL virtual
network. The Home Assistant integration's **Add device** dialog also lists
detected ports and marks any port already used by a Lab Assistant instrument.

### Linux or Raspberry Pi

Set `LAB_ASSISTANT_SERIAL_DEVICE` to the controller's serial device path.
Prefer a stable `/dev/serial/by-id/…` link when present.

```sh
export LAB_ASSISTANT_SERIAL_DEVICE=/dev/ttyUSB0
docker compose -f lab-assistant/compose.yaml -f lab-assistant/compose.serial.yaml up -d
```

Open **Dashboard → Add an instrument → USB / RS-232**. The device path
inside the container is `/dev/lab-assistant`. Use the controller's
baud rate and framing, usually **115200, 8N1**. The form probes the real
controller before creating the entry. Firmware with PC commands also
exposes **Saved setpoint**. Earlier bench firmware exposes telemetry.

### Set up Wi-Fi over USB

After adding a compatible USB instrument, choose **Configure Wi-Fi**
in its card or open its **Network** tab. With the updated Bench PID firmware,
choose **Scan for Wi-Fi networks** to list the SSIDs the ESP32 detects, or
enter an SSID manually. **Save Wi-Fi settings** saves the credentials on
the controller. **Save and restart** also requests a restart.
Stop the PID and any acquisition before using this action. Keep USB connected
to confirm the restart and see the newly assigned Wi-Fi IP address.
The controller keeps heating stopped after a remote restart. Older firmware
supports manual Wi-Fi settings and requires a manual controller restart.
Keep the USB entry for serial operation or use **Wi-Fi · ESPHome** for
an instrument that exposes an ESPHome temperature sensor.

### Direct USB passthrough to Ubuntu WSL

To use the Linux mapping under WSL, share the USB adapter with WSL.
Use `usbipd list` to identify the adapter and its current bus ID. Run the
`usbipd bind --busid …` command in an administrator PowerShell. Attach it
with `usbipd attach --wsl --busid …`, then use the path reported in
Ubuntu in the Compose command above. Detach it with
`usbipd detach --busid …` to return the port to Windows.
[Microsoft's WSL USB guide](https://learn.microsoft.com/en-us/windows/wsl/connect-usb)

## Link a Wi-Fi instrument

Pair the device using Home Assistant's official **ESPHome** integration.
Then open **Dashboard → Add an instrument → Wi-Fi · ESPHome**, select
its temperature sensor and choose **Test connection**. This option reads
the temperature entity supplied by ESPHome. If the same device exposes its
**Temperature setpoint** number, the instrument’s **Control** tab changes
that setpoint through Home Assistant and waits for the value confirmed by
the controller. The USB instrument remains accessible in parallel.

## Update ESPHome firmware

The Compose stack installs **ESPHome Device Builder** alongside
Home Assistant. Sign in as a Home Assistant administrator and open
**ESPHome Device Builder** from the Lab Assistant dashboard. The builder's
local address is [localhost:6052](http://127.0.0.1:6052/).
Device YAML, secrets and build files persist in the `esphome-config` volume.

Open or import the YAML for an ESPHome device that already has the
[ESPHome OTA component](https://esphome.io/components/ota/esphome/)
configured. In Device Builder, choose **Install → Wirelessly** to build
and send the update. For a first installation, follow ESPHome's USB
installation steps. On WSL or a Docker bridge, use the device's LAN IP
with `wifi.use_address` if its `.local` name does not resolve.

### Update the PlatformIO Bench PID

The Bench PID uses the **Firmware** tab on its Lab Assistant instrument
page. Install the OTA-capable Bench PID firmware once with the
[PlatformIO USB procedure](../firmware/diagnostic/README.md#compiler-et-installer-ultérieurement).
With USB connected and the PID stopped, generate and save an OTA key in
**Firmware**. Keep the key for subsequent updates. The controller needs
to be connected to the lab Wi-Fi network.

For later updates, enter its Wi-Fi IP and OTA key and select the new
PlatformIO `esp32-pid-bench` **firmware.bin**. Lab Assistant sends the
image over Wi-Fi to TCP port **8208** and reports when the controller
reconnects. The key authenticates a fresh challenge and the exact image
digest. It is not sent to the controller over Wi-Fi. The controller
rejects updates during an acquisition or PID calibration and keeps
heating stopped when it restarts after OTA.

The builder's port is published on loopback. For access from another
workstation, publish it through your HTTPS reverse proxy with access
control, and set `LAB_ASSISTANT_ESPHOME_URL` to that URL. To use the
builder's own login, set both `LAB_ASSISTANT_ESPHOME_USERNAME` and
`LAB_ASSISTANT_ESPHOME_PASSWORD` in the Compose environment or in
`lab-assistant/.env`. Set
`LAB_ASSISTANT_ESPHOME_PORT` if the default local port is in use, then
run Compose again to update the service and dashboard link.
[ESPHome Docker and proxy setup](https://github.com/esphome/device-builder#behind-a-reverse-proxy)

## Related projects reviewed

| Project | Reusable idea for Noirbleu |
| --- | --- |
| [Home Assistant Raw Serial](https://www.home-assistant.io/integrations/serial/) and [serial connectivity](https://www.home-assistant.io/connectivity/serial/) | Display raw serial telemetry and reach local or proxied serial ports. The bench controller's acknowledged writes use its own protocol. |
| [HACS Universal Serial Transceiver](https://github.com/StephanRichter/Universal-Serial-Transceiver-4-Home-Assistant) | Example of a Home Assistant serial transport with configurable message handling. |
| [Home Thermal Lab](https://github.com/minchinweb/ha-home-thermal-lab) | Example of using Home Assistant to model and display a thermal response. |
| [PyMeasure](https://pymeasure.readthedocs.io/en/latest/) and [PyVISA](https://pyvisa.readthedocs.io/en/latest/) | Libraries to consider for future scientific instruments with supported VISA or SCPI protocols. |

This prototype uses the existing Noirbleu bench driver. Experiment
definitions, a scientific acquisition record and the pymmcore-plus API
are future work.
