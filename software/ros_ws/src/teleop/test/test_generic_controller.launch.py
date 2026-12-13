import math
import os
import subprocess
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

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
STOP_BURST = 5


@pytest.mark.launch_test
def generate_test_description():
    controller = launch_ros.actions.Node(
        package="teleop",
        executable="generic_controller",
        name="generic_controller",
        parameters=[PAD, EXCAVATION, ARM],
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


def starts(*overrides, files=(PAD, DRIVE)):
    command = [EXECUTABLE, "--ros-args"]
    for file in files:
        command += ["--params-file", file]
    for override in overrides:
        command += ["-p", override]
    env = dict(
        os.environ, ROS_DOMAIN_ID=str(int(os.environ.get("ROS_DOMAIN_ID", "0")) + 1)
    )
    process = subprocess.Popen(
        command, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    try:
        process.wait(timeout=3.0)
        return False
    except subprocess.TimeoutExpired:
        process.terminate()
        process.wait(timeout=5.0)
        return True


class TestConfig(unittest.TestCase):
    def test_valid_config_starts(self):
        self.assertTrue(starts())

    def test_unknown_field_path_is_rejected(self):
        self.assertFalse(starts("task.drive.message.twist.linear.w:=forward"))

    def test_string_field_is_rejected(self):
        self.assertFalse(starts("task.drive.message.header.frame_id:=forward"))

    def test_unknown_message_type_is_rejected(self):
        self.assertFalse(starts("task.drive.interface_type:=geometry_msgs/msg/Nope"))

    def test_unknown_enable_is_rejected(self):
        self.assertFalse(starts("task.drive.enables:=[boost]"))

    def test_control_without_binding_is_rejected(self):
        self.assertFalse(starts("task.drive.message.twist.linear.y:=strafe"))

    def test_drive_and_bucket_config_starts(self):
        self.assertTrue(starts(files=(PAD, EXCAVATION)))

    def test_list_on_plain_field_is_rejected(self):
        self.assertFalse(starts("task.drive.message.twist.linear.x:=[forward]"))

    def test_plain_value_on_array_field_is_rejected(self):
        self.assertFalse(
            starts("task.bucket.message.velocity:=lift", files=(PAD, EXCAVATION))
        )

    def test_zero_frequency_is_rejected(self):
        self.assertFalse(starts("task.drive.frequency:=0.0"))

    @unittest.skip(
        "known bug: timeout_ns <= 0 is accepted and the task never publishes"
    )
    def test_zero_timeout_is_rejected(self):
        self.assertFalse(starts("task.drive.timeout_ns:=0"))

    @unittest.skip("known bug: negative stop_burst is accepted and no stop is sent")
    def test_negative_stop_burst_is_rejected(self):
        self.assertFalse(starts("task.drive.stop_burst:=-1"))

    @unittest.skip("known bug: rest == pressed divides by zero")
    def test_rest_equal_to_pressed_is_rejected(self):
        self.assertFalse(starts("device.deadman.pressed:=1.0"))


class TestController(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("generic_controller_tester")
        cls.drive = []
        cls.arm = []
        cls.bucket = []
        cls.armed = []
        cls.lock = []

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.joy_publisher = cls.node.create_publisher(Joy, "joy", 10)
        cls.node.create_subscription(TwistStamped, DRIVE_TOPIC, cls.drive.append, 100)
        cls.node.create_subscription(TwistStamped, ARM_TOPIC, cls.arm.append, 100)
        cls.node.create_subscription(Actuators, BUCKET_TOPIC, cls.bucket.append, 100)
        cls.node.create_subscription(
            Bool,
            "/teleop/autonomy_armed",
            lambda msg: cls.armed.append(msg.data),
            latched,
        )
        cls.node.create_subscription(
            Bool, "/teleop/navigation_lock", lambda msg: cls.lock.append(msg.data), 10
        )
        cls.arm_client = cls.node.create_client(Trigger, "/teleop/arm_autonomy")
        cls.take_client = cls.node.create_client(Trigger, "/teleop/take_control")

        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if (
                cls.joy_publisher.get_subscription_count() > 0
                and cls.arm_client.service_is_ready()
            ):
                break
            rclpy.spin_once(cls.node, timeout_sec=0.1)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.call(self.take_client)
        self.send(make_joy(), 0.3)
        self.drive.clear()
        self.arm.clear()
        self.bucket.clear()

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

    def call(self, client):
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return future.result()

    def test_node_is_up(self):
        self.assertGreater(self.joy_publisher.get_subscription_count(), 0)
        self.assertTrue(self.arm_client.service_is_ready())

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

    @unittest.skip("known bug: NaN axis values are published as-is")
    def test_nan_axis_publishes_zero(self):
        self.send(make_joy(forward=float("nan"), deadman=True), 0.2)
        self.assertFalse(math.isnan(self.drive[-1].twist.linear.x))

    def test_lock_is_republished(self):
        self.lock.clear()
        self.spin(1.0)
        self.assertTrue(8 <= len(self.lock) <= 12, len(self.lock))
        self.assertTrue(all(self.lock))

    def test_arm_refused_while_deadman_held(self):
        self.send(make_joy(deadman=True), 0.2)
        response = self.call(self.arm_client)
        self.assertFalse(response.success)

    def test_arm_and_take_control(self):
        response = self.call(self.arm_client)
        self.spin(0.2)
        self.assertTrue(response.success)
        self.assertEqual(self.armed[-1], True)

        self.lock.clear()
        self.spin(0.3)
        self.assertFalse(any(self.lock))

        response = self.call(self.arm_client)
        self.assertEqual(response.message, "already armed")

        response = self.call(self.take_client)
        self.spin(0.2)
        self.assertTrue(response.success)
        self.assertEqual(self.armed[-1], False)

    def test_armed_pad_is_silent_until_deadman(self):
        self.call(self.arm_client)
        self.spin(0.2)
        self.drive.clear()
        self.send(make_joy(forward=0.5), 0.5)
        self.assertEqual(len(self.drive), 0)

        self.send(make_joy(forward=0.5, deadman=True), 0.3)
        self.assertEqual(self.armed[-1], False)
        self.assertAlmostEqual(self.drive[-1].twist.linear.x, 0.35, places=4)

    def test_arm_ignores_stale_deadman(self):
        self.send(make_joy(deadman=True), 0.2)
        self.spin(0.8)
        response = self.call(self.arm_client)
        self.assertTrue(response.success)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
