import os
import subprocess
import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from actuator_msgs.msg import Actuators
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import ParameterValue
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool, Trigger

CONFIG = os.path.join(get_package_share_directory("teleop"), "config")
PAD = os.path.join(CONFIG, "inputs", "dualsense.yaml")
DRIVE = os.path.join(CONFIG, "outputs", "drive.yaml")
ARM = os.path.join(CONFIG, "outputs", "arm.yaml")
EXCAVATION = os.path.join(CONFIG, "outputs", "excavation.yaml")
EXECUTABLE = os.path.join(
    get_package_prefix("teleop"), "lib", "teleop", "generic_controller"
)

DRIVE_TOPIC = "joy_vel"
ARM_TOPIC = "/servo_node/delta_twist_cmds"
BUCKET_TOPIC = "bucket_actuators"
AUX_TOPIC = "aux"
FLAGS_TOPIC = "flags"
FLAG_NAMES = ["low", "near", "full", "past_half", "combo", "follow_turbo"]
STOP_BURST = 5
STARTED = "Generic controller initialized"

EXTRAS = {
    "device.enables.fine.button": 4,
    "device.enables.fine.priority": 1,
    "device.enables.aux_deadman.button": 5,
    "device.inputs.drive_forward.scaling.fine": 0.1,
    "device.enables.low.axis": 7,
    "device.enables.low.condition.comparison": "lt",
    "device.enables.low.condition.threshold": -0.5,
    "device.enables.near.axis": 7,
    "device.enables.near.condition.comparison": "eq",
    "device.enables.near.condition.threshold": 0.0,
    "device.enables.near.condition.tolerance": 0.1,
    "device.enables.full.axis": 7,
    "device.enables.full.condition.comparison": ["gt", "eq"],
    "device.enables.full.condition.threshold": 1.0,
    "device.enables.past_half.axis": 7,
    "device.enables.past_half.condition.comparison": ["gt", "ne"],
    "device.enables.past_half.condition.threshold": 0.5,
    "device.enables.lights.button": 6,
    "device.enables.combo.button": 7,
    "device.enables.combo.dependent": "lights",
    "device.enables.reset.button": 8,
    "device.enables.follow_turbo.follows": "enables.turbo",
    "device.enables.follow_turbo.button": 9,
    "device.inputs.follow_forward.follows": "inputs.drive_forward",
    "device.inputs.follow_forward.scaling.default": 2.0,
    "device.inputs.follow_scaling.axis": 0,
    "device.inputs.follow_scaling.scaling.follows": "inputs.drive_forward.scaling",
    "device.inputs.aux_turn.axis": 0,
    "device.inputs.aux_turn.deadman": "aux_deadman",
    "device.inputs.aux_turn.scaling.default": 1.0,
    "task.aux.interface_type": "geometry_msgs/msg/TwistStamped",
    "task.aux.topic": AUX_TOPIC,
    "task.aux.deadman": "deadman",
    "task.aux.message.twist.linear.x": "follow_forward",
    "task.aux.message.twist.linear.y": "follow_scaling",
    "task.aux.message.twist.angular.z": "aux_turn",
    "task.flags.interface_type": "rcl_interfaces/msg/ParameterValue",
    "task.flags.topic": FLAGS_TOPIC,
    "task.flags.deadman": "deadman",
    "task.flags.message.bool_value": "lights",
    "task.flags.message.bool_array_value": FLAG_NAMES,
    "task.lights.interface_type": "std_srvs/srv/SetBool",
    "task.lights.service": "/test/lights",
    "task.lights.trigger": "lights",
    "task.lights.message.data": "combo",
    "task.reset.interface_type": "std_srvs/srv/Trigger",
    "task.reset.service": "/test/reset",
    "task.reset.trigger": "reset",
    "task.reset.deadman": "deadman",
    "task.absent.interface_type": "std_srvs/srv/Trigger",
    "task.absent.service": "/test/absent",
    "task.absent.trigger": "reset",
}


@pytest.mark.launch_test
def generate_test_description():
    controller = launch_ros.actions.Node(
        package="teleop",
        executable="generic_controller",
        name="generic_controller",
        parameters=[PAD, EXCAVATION, ARM, EXTRAS],
    )
    return launch.LaunchDescription(
        [controller, launch_testing.actions.ReadyToTest()]
    ), {"controller": controller}


def make_joy(forward=0.0, turn=0.0, deadman=False, turbo=False, axes=8):
    joy = Joy()
    joy.axes = [0.0] * axes
    joy.buttons = [0] * 13
    if axes > 5:
        joy.axes[0] = turn
        joy.axes[1] = forward
        joy.axes[2] = -1.0 if deadman else 1.0
        joy.axes[5] = -1.0 if turbo else 1.0
    return joy


def all_zero(msgs):
    for msg in msgs:
        twist = msg.twist
        values = [
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z,
        ]
        if any(value != 0.0 for value in values):
            return False
    return True


def run_config(*overrides, files=(PAD, DRIVE)):
    command = [EXECUTABLE, "--ros-args"]
    for file in files:
        command += ["--params-file", file]
    for override in overrides:
        command += ["-p", override]
    env = dict(
        os.environ, ROS_DOMAIN_ID=str(int(os.environ.get("ROS_DOMAIN_ID", "0")) + 1)
    )
    process = subprocess.Popen(
        command,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    watchdog = threading.Timer(10.0, process.kill)
    watchdog.start()
    output = ""
    for line in process.stdout:
        output += line
        if STARTED in line:
            process.terminate()
            break
    process.communicate()
    watchdog.cancel()
    return output


class TestConfig(unittest.TestCase):
    def assert_starts(self, *overrides, files=(PAD, DRIVE)):
        self.assertIn(STARTED, run_config(*overrides, files=files))

    def assert_rejects(self, reason, *overrides, files=(PAD, DRIVE)):
        output = run_config(*overrides, files=files)
        self.assertNotIn(STARTED, output)
        self.assertIn(reason, output)

    def test_shipped_configs_start(self):
        for output in (DRIVE, ARM, EXCAVATION):
            with self.subTest(output):
                self.assert_starts(files=(PAD, output))

    def test_message_fields_are_checked(self):
        field = "task.drive.message.twist.linear"
        cases = (
            ("has no field", f"{field}.w:=drive_forward"),
            ("not a float", "task.drive.message.header.frame_id:=drive_forward"),
            ("is not an array", f"{field}.x:=[drive_forward]"),
            ("no input or enable called strafe", f"{field}.y:=strafe"),
            ("not a bool field", f"{field}.y:=turbo"),
        )
        for reason, override in cases:
            with self.subTest(override):
                self.assert_rejects(reason, override)
        self.assert_rejects(
            "is an array",
            "task.bucket.message.velocity:=bucket_lift",
            files=(PAD, EXCAVATION),
        )

    def test_input_cannot_fill_bool(self):
        self.assert_rejects(
            "not a float or double",
            "task.flag.interface_type:=std_msgs/msg/Bool",
            "task.flag.topic:=flag",
            "task.flag.deadman:=deadman",
            "task.flag.message.data:=drive_forward",
        )

    def test_task_settings_are_checked(self):
        cases = (
            ("Nope", "task.drive.interface_type:=geometry_msgs/msg/Nope"),
            ("no device.enables.boost", "task.drive.deadman:=boost"),
            ("unknown key enables", "task.drive.enables:=[turbo]"),
            ("either topic or service", "task.drive.service:=/x"),
            ("only works with service", "task.drive.trigger:=turbo"),
        )
        for reason, override in cases:
            with self.subTest(override):
                self.assert_rejects(reason, override)

    def test_missing_deadman_is_rejected(self):
        aux = (
            "task.aux.interface_type:=geometry_msgs/msg/TwistStamped",
            "task.aux.topic:=aux",
            "task.aux.message.twist.linear.x:=drive_forward",
        )
        self.assert_rejects("no deadman", *aux)
        self.assert_starts(*aux, "device.inputs.drive_forward.deadman:=turbo")

    def test_service_needs_a_known_trigger(self):
        call = (
            "task.call.interface_type:=std_srvs/srv/Trigger",
            "task.call.service:=/call",
        )
        self.assert_rejects("task.call.trigger", *call)
        self.assert_rejects(
            "no device.enables.boost", *call, "task.call.trigger:=boost"
        )
        self.assert_starts(*call, "task.call.trigger:=turbo")

    def test_pad_settings_are_checked(self):
        turbo = "device.enables.turbo"
        forward = "device.inputs.drive_forward"
        cases = (
            ("no device.enables.boost", f"{forward}.scaling.boost:=1.0"),
            ("no device.enables.boost", f"{forward}.deadman:=boost"),
            ("either axis or button", f"{forward}.button:=1"),
            ("unknown key threshold", f"{turbo}.threshold:=0.75"),
            ("no device.enables.boost", f"{turbo}.dependent:=boost"),
            ("dependent loops", f"{turbo}.dependent:=turbo"),
            ("comparison must be", f"{turbo}.condition.comparison:=[gt, lt]"),
            ("comparison must be", f"{turbo}.condition.comparison:=ge"),
            ("can't be negative", f"{turbo}.condition.tolerance:=-0.1"),
            ("both an enable and an input", "device.inputs.turbo.axis:=1"),
        )
        for reason, override in cases:
            with self.subTest(override):
                self.assert_rejects(reason, override)

    def test_follows_is_checked(self):
        self.assert_rejects(
            "has no device.inputs.nope", "device.inputs.a.follows:=inputs.nope"
        )
        self.assert_rejects(
            "follows itself",
            "device.inputs.a.follows:=inputs.b",
            "device.inputs.b.follows:=inputs.a",
        )

    def test_same_priority_is_rejected(self):
        fine = (
            "device.enables.fine.button:=4",
            "device.inputs.drive_forward.scaling.fine:=0.1",
        )
        self.assert_rejects("same priority", *fine)
        self.assert_starts(*fine, "device.enables.fine.priority:=1")

    def test_unsafe_values_are_rejected(self):
        deadman = "device.enables.deadman"
        cases = (
            ("frequency must be", "task.drive.frequency:=0.0"),
            ("frequency must be", "task.drive.frequency:=-1.0"),
            ("timeout_ns must be", "task.drive.timeout_ns:=0"),
            ("stop_burst must be", "task.drive.stop_burst:=-1"),
            ("can't be the same", f"{deadman}.pressed:=1.0"),
            ("both rest and pressed", "device.inputs.drive_forward.rest:=1.0"),
        )
        for reason, override in cases:
            with self.subTest(override):
                self.assert_rejects(reason, override)

    def test_wrong_type_names_the_setting(self):
        self.assert_rejects(
            "device.inputs.drive_forward.axis", "device.inputs.drive_forward.axis:=1.5"
        )


class TestController(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("generic_controller_tester")
        cls.drive = []
        cls.arm = []
        cls.bucket = []
        cls.aux = []
        cls.flags = []
        cls.lights = []
        cls.resets = []

        cls.joy_publisher = cls.node.create_publisher(Joy, "joy", 10)
        cls.node.create_subscription(TwistStamped, DRIVE_TOPIC, cls.drive.append, 100)
        cls.node.create_subscription(TwistStamped, ARM_TOPIC, cls.arm.append, 100)
        cls.node.create_subscription(Actuators, BUCKET_TOPIC, cls.bucket.append, 100)
        cls.node.create_subscription(TwistStamped, AUX_TOPIC, cls.aux.append, 100)
        cls.node.create_subscription(ParameterValue, FLAGS_TOPIC, cls.flags.append, 100)
        cls.node.create_service(SetBool, "/test/lights", cls.on_lights)
        cls.node.create_service(Trigger, "/test/reset", cls.on_reset)

        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if cls.joy_publisher.get_subscription_count() > 0:
                break
            rclpy.spin_once(cls.node, timeout_sec=0.1)

    @classmethod
    def on_lights(cls, request, response):
        cls.lights.append(request.data)
        return response

    @classmethod
    def on_reset(cls, request, response):
        cls.resets.append(request)
        return response

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.send(make_joy(), 0.3)
        self.drive.clear()
        self.arm.clear()
        self.bucket.clear()
        self.aux.clear()
        self.flags.clear()
        self.lights.clear()
        self.resets.clear()

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.002)

    def send(self, joy, seconds, rate=50.0):
        period = 1.0 / rate
        deadline = time.monotonic() + seconds
        next_send = time.monotonic()
        while time.monotonic() < deadline:
            if time.monotonic() >= next_send:
                joy.header.stamp = self.node.get_clock().now().to_msg()
                self.joy_publisher.publish(joy)
                next_send += period
            rclpy.spin_once(self.node, timeout_sec=0.001)

    def test_node_is_up(self):
        self.assertGreater(self.joy_publisher.get_subscription_count(), 0)

    def test_released_publishes_nothing(self):
        self.send(make_joy(forward=0.5, turn=-0.4), 1.0)
        self.assertEqual(len(self.drive), 0)
        self.assertEqual(len(self.arm), 0)

    def test_half_pressed_deadman_is_not_held(self):
        joy = make_joy(forward=0.5, deadman=True)
        joy.axes[2] = 0.0
        self.send(joy, 0.5)
        self.assertEqual(len(self.drive), 0)

    def test_drive_scaling(self):
        self.send(make_joy(forward=0.5, turn=-0.4, deadman=True), 0.3)
        self.assertAlmostEqual(self.drive[-1].twist.linear.x, 0.35, places=4)
        self.assertAlmostEqual(self.drive[-1].twist.angular.z, -0.2, places=4)

    def test_arm_scaling(self):
        self.send(make_joy(forward=0.5, turn=-0.4, deadman=True), 0.3)
        self.assertAlmostEqual(self.arm[-1].twist.linear.x, 0.15, places=4)
        self.assertAlmostEqual(self.arm[-1].twist.linear.y, -0.12, places=4)

    def test_turbo_scaling(self):
        self.send(make_joy(forward=0.5, turn=-0.4, deadman=True, turbo=True), 0.3)
        self.assertAlmostEqual(self.drive[-1].twist.linear.x, 1.25, places=4)
        self.assertAlmostEqual(self.drive[-1].twist.angular.z, -1.0, places=4)
        self.assertAlmostEqual(self.arm[-1].twist.linear.x, 0.5, places=4)

    def test_lowest_priority_wins(self):
        joy = make_joy(forward=0.5, deadman=True)
        joy.buttons[4] = 1
        self.send(joy, 0.3)
        self.assertAlmostEqual(self.drive[-1].twist.linear.x, 0.05, places=4)
        joy.axes[5] = -1.0
        self.send(joy, 0.3)
        self.assertAlmostEqual(self.drive[-1].twist.linear.x, 1.25, places=4)

    def press(self, *buttons, seconds=0.2, **joy_options):
        joy = make_joy(**joy_options)
        for button in buttons:
            joy.buttons[button] = 1
        self.send(joy, seconds)

    def test_input_has_its_own_deadman(self):
        self.press(forward=0.5, turn=-0.4, deadman=True)
        self.assertAlmostEqual(self.aux[-1].twist.linear.x, 1.0, places=4)
        self.assertEqual(self.aux[-1].twist.angular.z, 0.0)

        self.press(5, forward=0.5, turn=-0.4, deadman=True)
        self.assertAlmostEqual(self.aux[-1].twist.linear.x, 1.0, places=4)
        self.assertAlmostEqual(self.aux[-1].twist.angular.z, -0.4, places=4)

        self.drive.clear()
        self.press(5, forward=0.5, turn=-0.4, seconds=0.4)
        self.assertEqual(self.aux[-1].twist.linear.x, 0.0)
        self.assertAlmostEqual(self.aux[-1].twist.angular.z, -0.4, places=4)
        self.assertEqual(len(self.drive), STOP_BURST)

        self.aux.clear()
        self.press(forward=0.5, turn=-0.4, seconds=0.4)
        self.assertEqual(len(self.aux), STOP_BURST)
        self.assertTrue(all_zero(self.aux))

    def test_follows(self):
        self.press(forward=0.5, turn=-0.4, deadman=True)
        self.assertAlmostEqual(self.aux[-1].twist.linear.x, 1.0, places=4)
        self.assertAlmostEqual(self.aux[-1].twist.linear.y, -0.28, places=4)
        self.press(forward=0.5, turn=-0.4, deadman=True, turbo=True)
        self.assertAlmostEqual(self.aux[-1].twist.linear.x, 1.25, places=4)
        self.assertAlmostEqual(self.aux[-1].twist.linear.y, -1.0, places=4)
        self.press(forward=0.05, deadman=True)
        self.assertEqual(self.aux[-1].twist.linear.x, 0.0)

    def test_enables_fill_bools(self):
        self.press(6, deadman=True)
        self.assertIs(self.flags[-1].bool_value, True)
        self.press(deadman=True)
        self.assertIs(self.flags[-1].bool_value, False)
        self.press(6, deadman=True)
        self.press(6)
        self.assertIs(self.flags[-1].bool_value, False)

    def flags_held(self, *buttons, axis=0.0):
        joy = make_joy(deadman=True)
        joy.axes[7] = axis
        for button in buttons:
            joy.buttons[button] = 1
        self.send(joy, 0.1)
        values = self.flags[-1].bool_array_value
        self.assertEqual(len(values), len(FLAG_NAMES))
        return {name for name, value in zip(FLAG_NAMES, values) if value}

    def test_conditions(self):
        cases = (
            (-1.0, {"low"}),
            (-0.5, set()),
            (-0.05, {"near"}),
            (0.05, {"near"}),
            (0.5, set()),
            (0.6, {"past_half"}),
            (1.0, {"full", "past_half"}),
            (float("nan"), set()),
        )
        for axis, expected in cases:
            with self.subTest(axis):
                self.assertEqual(self.flags_held(axis=axis), expected)

    def test_dependent_needs_both(self):
        self.assertNotIn("combo", self.flags_held(7))
        self.assertNotIn("combo", self.flags_held(6))
        self.assertIn("combo", self.flags_held(6, 7))

    def test_follows_with_a_button_drops_the_trigger_range(self):
        self.assertNotIn("follow_turbo", self.flags_held())
        self.assertIn("follow_turbo", self.flags_held(9))

    def test_service_is_called_once_per_press(self):
        self.press(6)
        self.assertEqual(self.lights, [False])
        self.press()
        self.press(6, 7)
        self.assertEqual(self.lights, [False, True])

    def test_service_deadman(self):
        self.press(8)
        self.press(8, deadman=True)
        self.assertEqual(len(self.resets), 0)
        self.press(deadman=True)
        self.press(8, deadman=True)
        self.assertEqual(len(self.resets), 1)

    def test_deadband(self):
        self.send(make_joy(forward=0.05, deadman=True), 0.2)
        self.assertEqual(self.drive[-1].twist.linear.x, 0.0)
        self.send(make_joy(forward=0.1, deadman=True), 0.2)
        self.assertAlmostEqual(self.drive[-1].twist.linear.x, 0.07, places=4)

    def test_stamp_is_set(self):
        self.send(make_joy(forward=0.5, deadman=True), 0.2)
        self.assertGreater(self.drive[-1].header.stamp.sec, 0)

    def test_publish_rate_follows_joy(self):
        self.send(make_joy(forward=0.5, deadman=True), 1.0, rate=50.0)
        self.assertTrue(40 <= len(self.drive) <= 60, len(self.drive))
        self.assertTrue(40 <= len(self.arm) <= 60, len(self.arm))

    def test_release_sends_stop_burst(self):
        self.send(make_joy(forward=0.5, deadman=True), 0.3)
        self.drive.clear()
        self.arm.clear()
        self.send(make_joy(forward=0.5), 0.5)
        self.assertEqual(len(self.drive), STOP_BURST)
        self.assertEqual(len(self.arm), STOP_BURST)
        self.assertTrue(all_zero(self.drive))
        self.assertTrue(all_zero(self.arm))

    def test_joy_timeout_sends_stop_burst(self):
        self.send(make_joy(forward=0.5, deadman=True), 0.3)
        self.drive.clear()
        self.arm.clear()
        self.spin(0.4)
        self.assertEqual(len(self.drive), 0)
        self.spin(1.0)
        self.assertEqual(len(self.drive), STOP_BURST)
        self.assertEqual(len(self.arm), STOP_BURST)
        self.assertTrue(all_zero(self.drive))
        self.assertTrue(all_zero(self.arm))

    def test_short_axes_does_not_crash(self):
        self.send(make_joy(axes=2), 0.3)
        self.send(make_joy(axes=0), 0.3)
        self.assertEqual(len(self.drive), 0)
        self.send(make_joy(forward=0.5, deadman=True), 0.2)
        self.assertGreater(len(self.drive), 0)

    def test_bucket_arrays(self):
        joy = make_joy(deadman=True)
        joy.axes[4] = 0.5
        joy.axes[6] = 1.0
        self.send(joy, 0.3)
        self.assertEqual(len(self.bucket[-1].velocity), 4)
        self.assertEqual(len(self.bucket[-1].normalized), 1)
        self.assertAlmostEqual(self.bucket[-1].velocity[0], 0.05, places=4)
        self.assertAlmostEqual(self.bucket[-1].velocity[3], -0.5, places=4)
        self.assertEqual(self.bucket[-1].normalized[0], 1.0)

        joy.buttons[0] = 1
        self.send(joy, 0.2)
        self.assertEqual(self.bucket[-1].normalized[0], 0.0)

    def test_bucket_stop_burst_keeps_array_sizes(self):
        self.send(make_joy(deadman=True), 0.3)
        self.bucket.clear()
        self.send(make_joy(), 0.5)
        self.assertEqual(len(self.bucket), STOP_BURST)
        for msg in self.bucket:
            self.assertEqual(list(msg.velocity), [0.0, 0.0, 0.0, 0.0])
            self.assertEqual(list(msg.normalized), [0.0])

    def test_out_of_range_axis_is_not_clamped(self):
        self.send(make_joy(forward=5.0, deadman=True), 0.2)
        self.assertAlmostEqual(self.drive[-1].twist.linear.x, 3.5, places=4)

    def test_nan_axis_publishes_zero(self):
        self.send(make_joy(forward=float("nan"), deadman=True), 0.2)
        self.assertEqual(self.drive[-1].twist.linear.x, 0.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
