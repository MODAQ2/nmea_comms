import os
import pty
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from nmea_msgs.msg import Gpgga, Sentence


@pytest.mark.launch_test
def generate_test_description():
    devices = [pty.openpty(), pty.openpty()]
    nodes = [
        launch_ros.actions.Node(
            package='nmea_comms',
            executable='serial_node',
            namespace=namespace,
            parameters=[{
                'port': os.ttyname(slave),
                'publish_typed': True,
                'publish_raw_nmea_string': enabled,
            }],
            output='screen',
        )
        for (_, slave), namespace, enabled in zip(
            devices, ('raw_off', 'raw_on'), (False, True))
    ]
    return launch.LaunchDescription(
        nodes + [launch_testing.actions.ReadyToTest()]
    ), {'devices': devices}


class TestSerialRawPublishing(unittest.TestCase):
    def test_raw_flag_does_not_affect_typed_messages(self, devices):
        rclpy.init()
        node = rclpy.create_node('test_serial_raw')
        raw = {'raw_off': [], 'raw_on': []}
        typed = {'raw_off': [], 'raw_on': []}
        subscriptions = []
        try:
            for namespace in raw:
                subscriptions.append(node.create_subscription(
                    Sentence, f'/{namespace}/nmea_sentence',
                    lambda msg, key=namespace: raw[key].append(msg.sentence), 10))
                subscriptions.append(node.create_subscription(
                    Gpgga, f'/{namespace}/gpgga',
                    lambda msg, key=namespace: typed[key].append(msg), 10))

            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                if all(subscription.get_publisher_count() > 0
                       for subscription in subscriptions):
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertTrue(all(subscription.get_publisher_count() > 0
                                for subscription in subscriptions))

            sentences = [
                '$GPXXX,unknown*0B',
                '$GPGGA,invalid*00',
                '$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47',
            ]
            data = ''.join(sentence + '\r\n' for sentence in sentences).encode()
            for master, _ in devices:
                self.assertEqual(len(data), os.write(master, data))

            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if all(typed.values()) and len(raw['raw_on']) == len(sentences):
                    break
            self.assertTrue(all(typed.values()), 'Both nodes must publish typed GGA')
            self.assertEqual(sentences, raw['raw_on'])

            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertEqual([], raw['raw_off'])
        finally:
            node.destroy_node()
            rclpy.shutdown()
            for master, slave in devices:
                os.close(master)
                os.close(slave)
