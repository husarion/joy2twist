#!/usr/bin/env python3

# Copyright 2026 Husarion S.A.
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

# Feeds the joy node js_event structs through a FIFO and checks that /joy follows the state the
# kernel resends after its event queue overflows (JS_EVENT_INIT events after live ones), and that a
# constant stream of events does not silence the topic. The node reopens the device after an
# overflow; dev is a symlink, so a test can point it at another FIFO with the state to be read then.
# Needs no hardware.

import os
import shutil
import struct
import tempfile
import threading
import time
import unittest

import launch_testing
import launch_testing.asserts
import rclpy
from launch import LaunchDescription
from launch_ros.actions import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Joy

BUTTON = 0x01
AXIS = 0x02
INIT = 0x80


def js_event(event_type, number, value):
    return struct.pack("=IhBB", 0, value, event_type, number)


class FakeJoystick:
    """A FIFO behind a symlink, held open for writing so the node never blocks or gets EOF."""

    def __init__(self, directory, name):
        self.path = os.path.join(directory, name)
        self._fds = []
        self.replace()

    def replace(self, state=b""):
        """Point the path at a new FIFO holding state. An open reader keeps the old one."""
        fifo = f"{self.path}.{len(self._fds)}"
        os.mkfifo(fifo)
        fd = os.open(fifo, os.O_RDWR)
        if state:
            os.write(fd, state)
        self._fds.append(fd)
        os.symlink(fifo, self.path + ".tmp")
        os.replace(self.path + ".tmp", self.path)

    def send(self, *events, fifo=-1):
        os.write(self._fds[fifo], b"".join(events))


def joy_node(namespace, joystick, **parameters):
    return Node(
        package="joy2twist",
        executable="resilient_joy_linux_node",
        namespace=namespace,
        parameters=[{"dev": joystick.path, "dev_ff": "", **parameters}],
        output="screen",
    )


def generate_test_description():
    directory = tempfile.mkdtemp()
    # One node per test, so no test depends on the state another one left.
    names = ["initial", "axis", "button", "reopen", "taps", "stream", "sticky"]
    joysticks = {name: FakeJoystick(directory, name) for name in names}
    nodes = {
        name: joy_node(name, joystick, sticky_buttons=name == "sticky")
        for name, joystick in joysticks.items()
    }
    return (
        LaunchDescription([*nodes.values(), launch_testing.actions.ReadyToTest()]),
        {"nodes": nodes, "joysticks": joysticks, "directory": directory},
    )


class TestOverflow(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_overflow")
        self.messages = []

    def tearDown(self):
        self.node.destroy_node()

    def open(self, name, nodes, joysticks, proc_output):
        proc_output.assertWaitFor("Opened joystick", process=nodes[name], timeout=15.0)
        self.node.create_subscription(
            Joy, f"/{name}/joy", self.messages.append, QoSProfile(depth=1000)
        )
        # Autorepeat publishes with no input, so this also waits for discovery.
        self.wait_for(lambda msg: True, "no message")
        return joysticks[name]

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait_for(self, condition, what, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.messages and condition(self.messages[-1]):
                return
        self.fail(f"{what}, last message: {self.messages[-1] if self.messages else None}")

    def wait_for_axis(self, number, condition, what):
        self.wait_for(lambda msg: len(msg.axes) > number and condition(msg.axes[number]), what)

    def wait_for_button(self, number, value, what):
        self.wait_for(lambda msg: len(msg.buttons) > number and msg.buttons[number] == value, what)

    def test_initial_axis_state_is_ignored(self, nodes, joysticks, proc_output):
        joystick = self.open("initial", nodes, joysticks, proc_output)
        joystick.send(js_event(AXIS | INIT, 5, -32767))
        self.wait_for_axis(5, lambda value: True, "axis 5 not published")
        self.spin(0.5)
        self.assertEqual({0.0}, {msg.axes[5] for msg in self.messages if len(msg.axes) > 5})

    def test_resent_axis_state_is_applied(self, nodes, joysticks, proc_output):
        joystick = self.open("axis", nodes, joysticks, proc_output)
        joystick.send(js_event(AXIS, 3, 30000))
        self.wait_for_axis(3, lambda value: abs(value) > 0.5, "axis 3 did not move")
        joystick.send(js_event(AXIS | INIT, 3, 0))
        self.wait_for_axis(3, lambda value: value == 0.0, "axis 3 kept a stale value")

    def test_resent_button_state_is_applied(self, nodes, joysticks, proc_output):
        joystick = self.open("button", nodes, joysticks, proc_output)
        joystick.send(js_event(BUTTON, 4, 1))
        self.wait_for_button(4, 1, "button 4 not pressed")
        joystick.send(js_event(BUTTON | INIT, 4, 0))
        self.wait_for_button(4, 0, "button 4 kept a stale value")

    def test_state_is_read_again_after_overflow(self, nodes, joysticks, proc_output):
        joystick = self.open("reopen", nodes, joysticks, proc_output)
        joystick.send(js_event(AXIS, 3, 30000))
        self.wait_for_axis(3, lambda value: abs(value) > 0.5, "axis 3 did not move")
        # The axis is centred after joydev resent it, so that change is not in the queue.
        joystick.replace(js_event(AXIS | INIT, 3, 0))
        joystick.send(js_event(AXIS | INIT, 3, 20000), fifo=0)
        self.wait_for_axis(3, lambda value: value == 0.0, "axis 3 kept a stale value")

    def test_button_tap_in_one_batch_is_published(self, nodes, joysticks, proc_output):
        joystick = self.open("taps", nodes, joysticks, proc_output)
        tap = [js_event(BUTTON, 1, 1), js_event(BUTTON, 1, 0)]
        joystick.send(*tap, *tap, *tap)
        self.spin(1.0)
        states = [msg.buttons[1] for msg in self.messages if len(msg.buttons) > 1]
        self.assertEqual([1, 0, 1, 0, 1, 0], states[:6])

    def test_constant_events_do_not_silence_the_topic(self, nodes, joysticks, proc_output):
        joystick = self.open("stream", nodes, joysticks, proc_output)
        stop = threading.Event()

        def stream():
            # Blocks when the FIFO is full, so the node always has events waiting.
            chunk = [js_event(AXIS, 0, 20000 + i % 2) for i in range(512)]
            while not stop.is_set():
                joystick.send(*chunk)

        writer = threading.Thread(target=stream, daemon=True)
        writer.start()
        try:
            self.spin(0.5)
            self.messages.clear()
            self.spin(1.0)
            count = len(self.messages)
        finally:
            stop.set()
            writer.join(timeout=5.0)
        self.assertGreater(count, 10)

    def test_resent_state_does_not_toggle_sticky_button(self, nodes, joysticks, proc_output):
        joystick = self.open("sticky", nodes, joysticks, proc_output)
        joystick.send(js_event(BUTTON, 2, 1))
        self.wait_for_button(2, 1, "button 2 not toggled on")
        joystick.send(js_event(BUTTON | INIT, 2, 1))
        self.messages.clear()
        self.spin(0.5)
        self.assertEqual({1}, {msg.buttons[2] for msg in self.messages})


@launch_testing.post_shutdown_test()
class TestExitCode(unittest.TestCase):

    def test_exit_codes_are_zero(self, proc_info, directory):
        shutil.rmtree(directory, ignore_errors=True)
        launch_testing.asserts.assertExitCodes(proc_info)
