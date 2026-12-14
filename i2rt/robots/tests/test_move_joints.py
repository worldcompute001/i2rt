"""Exercise native interpolation without constructing a hardware controller."""

import threading
import unittest
from unittest import mock

import numpy as np

from i2rt.robots import motor_chain_robot


class _Robot(motor_chain_robot.MotorChainRobot):
    def __init__(self) -> None:
        self._state_lock = threading.Lock()
        self._joint_state = motor_chain_robot.JointStates(
            names=[f"joint{i}" for i in range(1, 7)],
            pos=np.zeros(6),
            vel=np.zeros(6),
            eff=np.zeros(6),
            temp_mos=np.zeros(6),
            temp_rotor=np.zeros(6),
            timestamp=0.0,
        )
        self.commands: list[np.ndarray] = []

    def command_joint_pos(self, joint_pos: np.ndarray) -> None:
        self.commands.append(joint_pos)


class MoveJointsTests(unittest.TestCase):
    def test_default_path_and_hook_match(self) -> None:
        robot = _Robot()
        with mock.patch.object(motor_chain_robot.time, "sleep") as sleep:
            robot.move_joints(np.ones(6))
        self.assertEqual(sleep.call_count, 51)
        expected = robot.commands.copy()
        robot.commands.clear()
        fractions: list[float] = []

        def dispatch(sample: np.ndarray, progress: float) -> None:
            robot.command_joint_pos(sample)
            fractions.append(progress)

        robot.move_joints(np.ones(6), 0.0, dispatch=dispatch, interrupt=threading.Event())
        np.testing.assert_allclose(robot.commands, expected)
        np.testing.assert_allclose(fractions, np.linspace(0, 1, 51))

    def test_interrupt_prevents_further_targets(self) -> None:
        robot = _Robot()
        interrupt = threading.Event()

        def dispatch(sample: np.ndarray, progress: float) -> None:
            robot.command_joint_pos(sample)
            interrupt.set()

        robot.move_joints(np.ones(6), dispatch=dispatch, interrupt=interrupt)
        robot.move_joints(np.ones(6), dispatch=dispatch, interrupt=interrupt)
        self.assertEqual(len(robot.commands), 1)

    def test_failed_dispatch_propagates(self) -> None:
        robot = _Robot()
        dispatch = mock.Mock(side_effect=RuntimeError("feedback fault"))
        with self.assertRaisesRegex(RuntimeError, "feedback fault"):
            robot.move_joints(np.ones(6), dispatch=dispatch)
        dispatch.assert_called_once()
        self.assertFalse(robot.commands)
