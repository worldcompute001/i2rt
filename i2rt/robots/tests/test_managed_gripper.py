"""Regression checks for interrupted YAM bring-up, entirely on fake motors."""

import unittest
from unittest import mock

import can

from i2rt.motor_drivers import dm_driver
from i2rt.robots import get_robot, utils


class ManagedGripperTests(unittest.TestCase):
    """Exercise the public factory through partial activation and verified cleanup."""

    def setUp(self) -> None:
        self.enterContext(mock.patch.object(can, "Bus", side_effect=AssertionError("unexpected hardware")))
        self.enterContext(mock.patch.object(dm_driver, "run_startup_checks"))
        self.motors = self.enterContext(mock.patch.object(dm_driver, "DMSingleMotorCanInterface")).return_value
        self.opener = mock.Mock(side_effect=AssertionError("unexpected hardware"))

    def activate(self) -> None:
        get_robot.get_yam_robot(
            arm_type=utils.ArmType.YAM,
            gripper_type=utils.GripperType.LINEAR_4310,
            managed_gripper=True,
            can_bus_factory=self.opener,
            repair_motor_config=False,
        )

    def test_lost_reply_unwinds_attempted_motors(self) -> None:
        self.motors.motor_on.side_effect = [mock.Mock()] * 3 + [AssertionError("no reply")]
        with self.assertRaisesRegex(RuntimeError, "Motor 4 enable unconfirmed"):
            self.activate()
        self.assertEqual(
            self.motors.motor_on.call_args_list,
            [mock.call(i, mock.ANY, clear_faults=False) for i in range(1, 5)],
        )
        self.assertEqual(
            self.motors.motor_off.call_args_list,
            [mock.call(i, verify_disabled=True) for i in range(4, 0, -1)],
        )
        self.motors.close.assert_called_once()

    def test_gripper_failure_with_unconfirmed_shutdown(self) -> None:
        self.motors.motor_on.side_effect = [mock.Mock()] * 6 + [RuntimeError("gripper fault")]
        self.motors.motor_off.side_effect = [RuntimeError("still enabled")] + [None] * 6
        with self.assertLogs(level="ERROR"), self.assertRaisesRegex(RuntimeError, "gripper fault.*unconfirmed.*7"):
            self.activate()
        self.assertEqual(
            self.motors.motor_off.call_args_list,
            [mock.call(i, verify_disabled=True) for i in range(7, 0, -1)],
        )
        self.motors.close.assert_called_once()

    def test_late_startup_error_and_unconfirmed_shutdown(self) -> None:
        """Keep both errors when factory initialization and disabling fail."""
        with mock.patch.object(get_robot, "DMChainCanInterface") as factory:
            chain = factory.return_value
            chain.read_states.side_effect = RuntimeError("feedback lost")
            chain.close.side_effect = RuntimeError("Motor disable unconfirmed for [7]")
            with self.assertRaisesRegex(RuntimeError, "feedback lost.*disable unconfirmed.*7"):
                self.activate()
            chain.close.assert_called_once_with()
            self.opener.assert_not_called()

    def test_interrupt_cleans_up_before_propagating(self) -> None:
        self.motors.motor_on.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.activate()
        self.motors.motor_off.assert_called_once_with(1, verify_disabled=True)
        self.motors.close.assert_called_once()

    def test_incompatible_configuration_rejected_before_activation(self) -> None:
        with self.assertRaises(ValueError):
            get_robot.get_yam_robot(managed_gripper=True, arm_only_gravity=True, can_bus_factory=self.opener)
        with self.assertRaises(ValueError):
            get_robot.get_yam_robot(managed_gripper=True, can_bus_factory=self.opener, repair_motor_config=True)
        self.opener.assert_not_called()
        self.motors.motor_on.assert_not_called()
