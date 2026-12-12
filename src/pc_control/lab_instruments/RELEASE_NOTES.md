# Release notes

## 0.2.0

- Added the **PID calibration** tab for running or canceling the bench heat trial and saving its serial log.
- The console fits the recorded thermal response and proposes PI gains. Applying them and restoring the previous gains are separate actions.
- The simulator can run the full calibration workflow without a controller.
- **Control** includes **Stop PID** and **Start PID** so gains can be edited without switching tabs.

## 0.1.1

- The console, connection diagnostics, and acquisition messages are now in English.
- **About…** shows the installed version and release notes.
- Controllers with earlier bench firmware still work. The console displays their known error messages in English.

## 0.1.0

- Added the Qt instrument console with serial connection testing and a temperature simulator.
- Added live temperature, setpoint and heater-output monitoring, with PID and network settings for the bench controller.
- Added temperature steps and pre-exposure measurements for pymmcore-plus acquisitions.
