"""Verify offline access to the standard YAM model."""

import unittest
from unittest import mock

import can

from i2rt.motor_drivers import can_interface
from i2rt.robots import get_robot


class ModelTests(unittest.TestCase):
    """Exercise the packaged model with hardware entry points blocked."""

    def test_stock_model(self) -> None:
        """Match the stock arm and keep the gripper out of angular limits."""
        with (
            mock.patch.object(can, "Bus", side_effect=AssertionError("unexpected CAN")),
            mock.patch.object(can_interface, "open_can_bus", side_effect=AssertionError("unexpected adapter")),
            mock.patch.object(get_robot, "get_yam_robot", side_effect=AssertionError("unexpected activation")),
        ):
            rows = get_robot.get_yam_model_metadata()
        self.assertEqual([row.motor_id for row in rows], list(range(1, 8)))
        self.assertEqual([row.motor_type for row in rows], ["DM4340"] * 3 + ["DM4310"] * 4)
        self.assertEqual([row.name for row in rows[:-1]], [f"joint{i}" for i in range(1, 7)])
        self.assertEqual(rows[1].position_range, (0.0, 3.66519))
        self.assertEqual(rows[-1].name, "gripper")
        self.assertIsNone(rows[-1].position_range)
