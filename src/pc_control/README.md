# Instrument Console

From the repository root, run the simulator in PowerShell with `uv` and Python 3.12.

```powershell
uv run --no-project --python 3.12 --with-editable './src/pc_control[gui]' lab-instruments --demo
```

In the simulator, change the saved setpoint in **Control**, then watch it
update in **Live view**. Select **About…** for the installed version and
the [release notes](lab_instruments/RELEASE_NOTES.md).

## Connect a controller
On compatible bench firmware, **Display → LCD backlight** switches the
backlight and saves the choice on the controller.

Omit `--demo` and open **Serial connection…**. Select the serial port
and firmware profile. Bench PID defaults to 115200 baud and 8N1.
**Test connection** waits for recognized telemetry and also requests
the controller state on the Bench PID profile. Click **Add** to keep
the verified connection. The console supports several instruments on
different ports. Use a serial adapter that matches the instrument’s
electrical interface when connecting over RS-232.

On the Bench PID profile, the console sends the PC time at connection
and keeps it synchronized while polling. The controller displays
**USB / PC** during the session and shows the time in hh:mm format.

| Profile | Telemetry | Settings |
| --- | --- | --- |
| Bench PID with PC extension | NTC temperature, active setpoint, requested PWM, PID state, and ambient temperature when available | Setpoint, gains, R25, upper limit, heating authorization, PID start and stop, Wi-Fi station, access point, serial port, and MQTT preference |
| Earlier Bench PID firmware | NTC temperature, setpoint, and requested PWM | Adjust on the controller using the encoder |
| Legacy Arduino (9600, 8N1) | Legacy serial telemetry | Setpoint, gains, and NTC resistance |
| ESPHome NTC (115200, 8N1) | NTC telemetry over JSON | Read-only telemetry |

Bench PID settings follow the same limits as the encoder. In **Control**,
click **Stop PID** to unlock the gains and probe settings. Edit the values,
click **Apply** for each change, then use **Start PID** on the same tab
to resume regulation. The beta coefficient is read-only.
Enabling heating starts the PID immediately. **Stop PID** stops the
current run. Saved network and serial settings take effect after restart.
Passwords are write-only and can be replaced or cleared. The MQTT
checkbox saves a preference for future use.

Build the firmware with serial controls using the PlatformIO target
`esp32-pid-bench`. The [bench diagnostics guide](../../firmware/diagnostic/README.md)
covers the hardware setup and flashing procedure.

```powershell
pio run -d firmware/diagnostic -e esp32-pid-bench
```

## PID calibration

1. Position the NTC on the final setup and let the temperature settle.
   In **Operation**, select **Stop PID** and leave heating enabled.
2. Select **PID calibration → Run heat trial**. The controller saves its
   current gains and records 20 seconds of baseline, up to 120 seconds
   at about 4.7% PWM, and 120 seconds of cooldown. The controller’s
   temperature limits can end the heat pulse early. **Cancel trial**
   turns off the output. A trial started from the console stops if
   communication is lost for 8 seconds.
3. Review the candidate gains and the fit error. The console uses the
   same thermal model and conservative PI recommendation as
   `firmware/diagnostic/fit_pid_trial.py`. **Save trial log…** exports
   the serial samples for separate analysis.
4. With the PID stopped, select **Apply candidate gains** to save the
   three gains together. Start the PID to check the response at your
   operating setpoint. To revert, stop it and select **Restore previous
   gains**.

Bench firmware with calibration commands supports running the trial
from the console. The simulator runs the same workflow at 20× speed.
The [bench diagnostics guide](../../firmware/diagnostic/README.md#essai-dauto-réglage-du-pid)
covers running the trial from the controller’s LCD.

## Micro-Manager acquisition

The **pymmcore-plus** MDA engine requests the setpoint, waits for fresh
measurements to stay within the tolerance band, and then captures the image.
The controller regulates the temperature. Attach a setpoint change to an
event with `metadata={"temperature_c": ...}`.

Each image carries a pre-exposure sample in `extra.lab_temperature`,
including the connection identifier, temperature, setpoint, requested PWM,
controller sample time, UTC receipt time, and a conservative estimate of
sample age. The engine executes each acquisition event in software.

Install the `mda` extra in the acquisition application’s Python
environment. This example uses the temperature simulator and the
Micro-Manager configuration for your microscope or DemoCamera.

```python
from pymmcore_plus import CMMCorePlus
from useq import MDAEvent

from lab_instruments import DeviceSession
from lab_instruments.mda import TemperatureMDAEngine
from lab_instruments.temperature import SimulatedTemperature

core = CMMCorePlus.instance()
core.loadSystemConfiguration()  # Load the workstation’s Micro-Manager configuration.
session = DeviceSession(SimulatedTemperature())
engine = TemperatureMDAEngine(core, session, tolerance_c=0.3, stable_s=1, timeout_s=30)
core.mda.set_engine(engine)

core.mda.run([
    MDAEvent(index={"t": 0}, metadata={"temperature_c": 25.0}),
    MDAEvent(index={"t": 1}, min_start_time=20, metadata={"temperature_c": 28.0}),
    MDAEvent(index={"t": 2}, min_start_time=40, metadata={"temperature_c": 26.0}),
])
```

For Bench PID, create the session with
`SerialTemperature("COM4", "bench", 115200, "8N1")`. Pass the same session
to `InstrumentPanel(session)` or `MainWindow.add_session(session)` when
embedding the console in the Qt acquisition process. A two-process
setup would require a local service to own the serial port.

Start the PID before acquisition. At the first temperature step, the
ESP32 applies a temporary setpoint in RAM. The acquisition renews it
every 4 seconds and releases it at the end so the saved setpoint takes
effect again. If renewal stops, the firmware stops the PID after
15 seconds. Console settings are locked during the acquisition.
**Stop PID** remains available.

## Add an instrument or connection

A driver provides a `Profile` and implements the `Device` operations
`read`, `write`, `action`, and `close`. A `DeviceSession` serializes
requests from the console and the microscope. The profile defines the
settings tabs. Pass an `overview_factory` to provide a custom telemetry
widget. The serial driver and protocol tests run without Qt.

Lab Assistant is the planned Home Assistant-based web interface, hosted
on a Raspberry Pi or PC. For Wi-Fi instruments, pymmcore-plus will use
its API to request controller state and check sample age and availability.
The instrument must acknowledge setpoint changes. Lab Assistant can use
the ESPHome integration to communicate with the controller. The
acquisition API and latency tests are future work. The MDA engine will
reuse the session contract and freshness checks.

| Connection | Connection owner | Microscope access |
| --- | --- | --- |
| USB or direct serial | Local Python session | Client shared with the console |
| Wi-Fi, planned | Lab Assistant on a Raspberry Pi or PC | Lab Assistant network API |

[Custom pymmcore-plus acquisition engines](https://pymmcore-plus.github.io/pymmcore-plus/guides/custom_engine/) · [Lab Assistant architecture](../../docs/lab-assistant/README.md)
