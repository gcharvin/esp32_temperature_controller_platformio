import unittest
from unittest.mock import patch

from lab_instruments import DeviceError, DeviceSession
from lab_instruments.pid_calibration import RejectedTrial, completed_trial, recommend
from lab_instruments.temperature import SimulatedTemperature


class CalibrationTests(unittest.TestCase):
    def test_trial_recommends_gains_without_applying_them_and_can_restore(self):
        with patch("lab_instruments.temperature.monotonic", return_value=100.0) as clock:
            session = DeviceSession(SimulatedTemperature())
            session.action("stop")
            before = session.read().settings
            session.action("trial_start")
            self.assertEqual(session.read().values["trial_phase"], "baseline")
            with self.assertRaisesRegex(DeviceError, "heat trial is in progress"):
                session.claim("microscope")
            clock.return_value = 103.0
            self.assertEqual(session.read().values["trial_phase"], "heating")
            clock.return_value = 108.0
            self.assertEqual(session.read().values["trial_phase"], "cooling")
            clock.return_value = 114.0
            trial = session.read()
            self.assertEqual(trial.values["trial_phase"], "complete")
            self.assertEqual(trial.settings, before)

            kp, ki, *_ = recommend(completed_trial(trial.trial_log))
            args = dict(kp=kp, ki=ki, kd=0, boot=trial.boot_id, trial_sequence=trial.values["trial_sequence"])
            with self.assertRaisesRegex(DeviceError, "latest completed trial"):
                session.action("trial_apply", **{**args, "trial_sequence": 0})
            session.action("trial_apply", **args)
            applied = session.read()
            self.assertEqual(applied.settings["kp"], kp)
            self.assertNotEqual(applied.settings["kp"], before["kp"])
            self.assertFalse(applied.values["running"])
            session.action("trial_restore")
            self.assertEqual(session.read().settings, before)
            session.close()

    def test_cancelled_trial_is_rejected_by_the_fitter(self):
        session = DeviceSession(SimulatedTemperature())
        session.action("stop")
        session.action("trial_start")
        session.action("stop")
        state = session.read()
        self.assertEqual(state.values["trial_phase"], "failed")
        self.assertEqual(state.values["output_percent"], 0)
        with self.assertRaisesRegex(RejectedTrial, "Trial cancelled"):
            completed_trial(state.trial_log)
        session.close()
