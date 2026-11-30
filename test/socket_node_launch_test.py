import os
import unittest

import launch
import launch.event_handlers
import launch.events
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
from ament_index_python.packages import get_package_prefix


@pytest.mark.launch_test
def generate_test_description():
    prefix = get_package_prefix('nmea_comms')
    socket_node = launch_ros.actions.Node(
        package='nmea_comms', executable='socket_node', name='socket_node')
    gtest = launch.actions.ExecuteProcess(
        cmd=[os.path.join(prefix, 'lib', 'nmea_comms', 'test_socket_node')],
        output='screen')
    return launch.LaunchDescription([
        socket_node,
        gtest,
        launch.actions.RegisterEventHandler(
            launch.event_handlers.OnProcessExit(
                target_action=gtest,
                on_exit=[launch.actions.EmitEvent(
                    event=launch.events.Shutdown())])),
        launch_testing.actions.ReadyToTest(),
    ]), {'gtest': gtest}


@launch_testing.post_shutdown_test()
class TestSocketNodeExit(unittest.TestCase):
    def test_gtest_passed(self, proc_info, gtest):
        launch_testing.asserts.assertExitCodes(proc_info, process=gtest)
