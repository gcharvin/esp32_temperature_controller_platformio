import json
import unittest
from unittest.mock import patch

from lab_instruments import DeviceError, DeviceSession
from lab_instruments.temperature import SimulatedTemperature
from lab_instruments.usb import SerialTemperature, decode_stream


class BenchSerial:
    def __init__(self, **options):
        self.pending = []
        self.options = options
        self.requests = []
        self.notifications = []
        self.command_error = None
        self.setpoint = 30.0
        self.backlight = True
        self.is_open = False

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    def reset_input_buffer(self):
        self.pending = [b"1000 ms NTC=23.10 C cible=30.0 C demande=9.8 % PID running\n"]

    def read_until(self, *_args, **_kwargs):
        return self.pending.pop(0)

    def write(self, payload):
        if not payload.startswith(b"{"):
            self.notifications.append(payload)
            return
        packet = json.loads(payload)
        self.requests.append(packet)
        reply = dict(pc=1, id=packet["id"], ok=True)
        if packet["op"] == "state":
            reply["result"] = dict(
                values=dict(temperature_c=23.1, setpoint_c=self.setpoint, running=True),
                settings=dict(setpoint=self.setpoint, backlight=self.backlight),
                boot_id="123abc00", uptime_ms=1500, sample_uptime_ms=1450,
                measurement_valid=True,
            )
        elif self.command_error:
            reply.update(ok=False, error=self.command_error)
        elif packet["boot_id"] == "123abc00":
            if packet["key"] == "backlight":
                self.backlight = packet["value"]
            else:
                self.setpoint = packet["value"]
        wire = json.dumps(reply).encode() + b"\n"
        self.pending.extend([
            b"BOOT LOG\n",
            b'{"pc":1,"id":0,"ok":false,"error":"old reply"}\n',
            wire[:31], wire[31:],
        ])


class DeviceSessionTests(unittest.TestCase):
    def test_trial_records_survive_rpc_interleaving_and_the_last_read_clears_the_lease(self):
        class TrialSerial(BenchSerial):
            def write(self, payload):
                if not payload.startswith(b"{"):
                    return super().write(payload)
                packet = json.loads(payload)
                self.requests.append(packet)
                reply = dict(pc=1, id=packet["id"], ok=True)
                if packet["op"] == "trial_start":
                    self.pending.append(b"TUNE BEGIN\n")
                elif packet["op"] == "state":
                    complete = bool(packet.get("trial_token"))
                    if complete:
                        self.pending.extend([b"TUNE SAMPLE,0,20.0,0.0\n", b"TUNE COMPLETE\n"])
                    reply["result"] = dict(
                        values=dict(trial_phase="complete" if complete else "idle", trial_sequence=int(complete)),
                        settings={}, boot_id="123abc00", uptime_ms=1500, sample_uptime_ms=1450,
                    )
                self.pending.append(json.dumps(reply).encode() + b"\n")

        with patch("lab_instruments.usb.serial.Serial", TrialSerial):
            device = SerialTemperature("COM9", "bench", 115200, "8N1")
        try:
            device.action("trial_start")
            state = device.read()
            self.assertEqual(state.trial_log, "TUNE BEGIN\nTUNE SAMPLE,0,20.0,0.0\nTUNE COMPLETE")
            self.assertEqual(device._serial.requests[1]["trial_token"], device._serial.requests[2]["trial_token"])
            self.assertEqual(device._serial.requests[2]["boot_id"], "123abc00")
            self.assertIsNone(device._trial_token)
            device.action("trial_apply", boot=state.boot_id, trial_sequence=1, kp=1.2, ki=0.1, kd=0)
            self.assertEqual(device._serial.requests[-1]["gains"], {"kp": 1.2, "ki": 0.1, "kd": 0})
        finally:
            device.close()

    def test_existing_bench_firmware_errors_are_reported_in_english(self):
        with patch("lab_instruments.usb.serial.Serial", BenchSerial):
            device = SerialTemperature("COM9", "bench", 115200, "8N1")
        try:
            device._serial.command_error = "Arrêter le PID"
            with self.assertRaisesRegex(DeviceError, "Stop the PID before changing this setting"):
                device.write("kp", 5)
        finally:
            device.close()

    def test_backlight_setting_is_independent_of_pid_settings(self):
        with patch("lab_instruments.usb.serial.Serial", BenchSerial):
            session = DeviceSession(SerialTemperature("COM9", "bench", 115200, "8N1"))
        try:
            state = session.write("backlight", False)
            self.assertIs(state.settings["backlight"], False)
            self.assertTrue(state.values["running"])
            self.assertEqual(state.settings["setpoint"], 30.0)
            self.assertIs(session.write("backlight", True).settings["backlight"], True)
        finally:
            session.close()

    def test_pc_link_sets_clock_renews_and_clears_on_close(self):
        with patch("lab_instruments.usb.serial.Serial", BenchSerial), patch(
            "lab_instruments.usb.time", return_value=1797062400
        ):
            device = SerialTemperature("COM9", "bench", 115200, "8N1")
            try:
                initial = [b"TIME 1797062400\n", b"LINK PC\n"]
                self.assertEqual(device._serial.notifications, initial)
                device.read()
                self.assertEqual(device._serial.notifications, initial)
                device._next_pc_sync = 0
                device.read()
                self.assertEqual(device._serial.notifications, initial * 2)
            finally:
                device.close()
            self.assertEqual(device._serial.notifications[-1], b"LINK PC OFF\n")

    def test_fragmented_reply_and_readback_match_request(self):
        with patch("lab_instruments.usb.serial.Serial", BenchSerial):
            device = SerialTemperature("COM9", "bench", 115200, "8N1")
        session = DeviceSession(device)
        try:
            self.assertTrue(device.profile.acquisition)
            self.assertFalse(device._serial.dtr)
            self.assertFalse(device._serial.rts)
            readback = session.write("setpoint", 27.5)
            self.assertEqual(readback.settings["setpoint"], 27.5)
            self.assertEqual(readback.boot_id, "123abc00")
            self.assertGreaterEqual(readback.age(), 0.05)
            self.assertEqual(device._serial.requests[1]["op"], "set")
        finally:
            session.close()
        self.assertFalse(device._serial.is_open)

    def test_invalid_temperature_is_missing(self):
        bench = decode_stream("1200 ms NTC=nan C cible=30.0 C demande=0.0 % NTC disconnected", "bench")
        self.assertFalse(bench.measurement_valid)
        self.assertIsNone(bench.values["temperature_c"])
        esphome = decode_stream(
            '{"type":"ntc_sample","temperature_c":25,"measurement_valid":false}', "esphome"
        )
        self.assertFalse(esphome.measurement_valid)
        self.assertIsNone(esphome.values["temperature_c"])

    def test_acquisition_blocks_persistent_settings_and_restores_target(self):
        session = DeviceSession(SimulatedTemperature())
        session.claim("microscope")
        with self.assertRaisesRegex(DeviceError, "microscope is using"):
            session.write("setpoint", 31.0)
        session.action("target", owner="microscope", token="microscope", value=27.0)
        during = session.read()
        self.assertEqual(during.values["setpoint_c"], 27.0)
        self.assertEqual(during.settings["setpoint"], 30.0)
        session.action("release", owner="microscope", token="microscope")
        session.release("microscope")
        self.assertEqual(session.read().values["setpoint_c"], 30.0)
        session.close()
