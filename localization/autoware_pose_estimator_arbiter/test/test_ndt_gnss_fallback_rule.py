#!/usr/bin/env python3

# Copyright 2026 Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import time
import unittest

from ament_index_python import get_package_share_directory
from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from diagnostic_msgs.msg import DiagnosticArray
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
import launch_testing
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile

# This test confirms that GNSS is relayed only while NDT does not publish its pose.


@pytest.mark.launch_test
def generate_test_description():
    pose_estimator_arbiter = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("autoware_pose_estimator_arbiter"),
                "launch",
                "pose_estimator_arbiter.launch.xml",
            )
        ),
        launch_arguments={
            "pose_sources": "[ndt, gnss]",
            "input_pointcloud": "/sensing/lidar/top/pointcloud",
            "switch_rule": "ndt_gnss_fallback_rule",
        }.items(),
    )

    return launch.LaunchDescription(
        [pose_estimator_arbiter, launch_testing.actions.ReadyToTest()]
    )


class TestNdtGnssFallbackRule(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_node")
        self.relayed = 0
        self.level = None

        self.pub_ndt = self.node.create_publisher(
            PoseStamped, "/localization/pose_estimator/pose", 10
        )
        self.pub_gnss = self.node.create_publisher(
            PoseWithCovarianceStamped, "/sensing/gnss/pose_with_covariance", 10
        )
        self.pub_localization = self.node.create_publisher(
            PoseWithCovarianceStamped, "/localization/pose_with_covariance", 10
        )
        self.pub_state = self.node.create_publisher(
            LocalizationInitializationState,
            "/localization/initialization_state",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.node.create_subscription(
            PoseWithCovarianceStamped,
            "/localization/pose_estimator/pose_with_covariance",
            self.on_relayed,
            10,
        )
        self.node.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 10)

    def tearDown(self):
        self.node.destroy_node()

    def on_relayed(self, _):
        self.relayed += 1

    def on_diagnostics(self, msg):
        for status in msg.status:
            if status.name == "localization: ndt_gnss_fallback_rule":
                self.level = status.level

    def publish_for(self, duration_sec, with_ndt, with_gnss=True):
        """Publish the inputs at 20 Hz and return the number of relayed GNSS poses."""
        pose = PoseWithCovarianceStamped()
        pose.pose.pose.orientation.w = 1.0
        pose.pose.covariance[0] = pose.pose.covariance[7] = 0.03**2
        pose.pose.covariance[14] = 0.05**2
        pose.pose.covariance[35] = 0.002**2

        self.relayed = 0
        end_time = time.time() + duration_sec
        while time.time() < end_time:
            if with_ndt:
                self.pub_ndt.publish(PoseStamped())
            if with_gnss:
                self.pub_gnss.publish(pose)
            self.pub_localization.publish(pose)
            next_time = time.time() + 0.05
            while time.time() < next_time:
                rclpy.spin_once(self.node, timeout_sec=0.01)
        return self.relayed

    def test_fallback(self):
        # Nothing is relayed before the initialization
        self.publish_for(1.0, with_ndt=False)
        self.assertEqual(self.publish_for(1.0, with_ndt=False), 0)
        self.assertEqual(self.level, DiagnosticStatus.WARN)

        self.pub_state.publish(
            LocalizationInitializationState(state=LocalizationInitializationState.INITIALIZED)
        )

        # GNSS is not relayed until NDT confirms it
        self.publish_for(1.0, with_ndt=False)
        self.assertEqual(self.publish_for(1.0, with_ndt=False), 0)
        self.assertEqual(self.level, DiagnosticStatus.ERROR)

        # NDT is available
        self.publish_for(2.0, with_ndt=True)
        self.assertEqual(self.publish_for(1.0, with_ndt=True), 0)
        self.assertEqual(self.level, DiagnosticStatus.OK)

        # NDT is lost
        self.publish_for(1.0, with_ndt=False)
        self.assertGreater(self.publish_for(1.0, with_ndt=False), 5)
        self.assertEqual(self.level, DiagnosticStatus.OK)

        # NDT comes back
        self.publish_for(2.0, with_ndt=True)
        self.assertEqual(self.publish_for(1.0, with_ndt=True), 0)
        self.assertEqual(self.level, DiagnosticStatus.OK)

        # Both are lost
        self.publish_for(1.5, with_ndt=False, with_gnss=False)
        self.assertEqual(self.level, DiagnosticStatus.ERROR)


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):
    def test_exit_code(self, proc_info):
        # Check that process exits with code 0: no error
        launch_testing.asserts.assertExitCodes(proc_info)
