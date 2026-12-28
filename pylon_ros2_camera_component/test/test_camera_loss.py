"""A camera that is lost, or missing at the start, must not end the process its driver runs in."""

import os
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from composition_interfaces.srv import LoadNode
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from pylon_ros2_camera_interfaces.srv import SetSleeping
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool, Trigger

DRIVER = "/camera_1/pylon_ros2_camera_node"
PARAMETERS = {
    "device_user_id": "1",
    "image_encoding": "mono8",
    "gain_raw": True,
    "gain_sequence": [15.0],
    "exposure_sequence": [5000.0],
    "frame_rate": 12.0,
    "acquisition_frame_rate": 10.0,
    "startup_user_set": "",
    "gige.mtu_size": 1500,
}


def camera(command):
    """Control of the fake camera."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as control:
        control.settimeout(3)
        control.sendto(command.encode(), ("127.0.0.1", 39560))
        return control.recv(100).decode()


def network_interface():
    """Address of the interface with the default route: pylon does not look for cameras on loopback."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.connect(("192.0.2.1", 9))
        return probe.getsockname()[0]


class Driver:
    """The driver in a component container, and a node that uses it."""

    def __init__(self, log):
        container = Path(get_package_prefix("rclcpp_components"), "lib/rclcpp_components/component_container_isolated")
        self.process = subprocess.Popen([container], stdout=log, stderr=subprocess.STDOUT)
        self.node = rclpy.create_node("test_camera_loss")
        self.images = []
        self.diagnostics = {}
        self.node.create_subscription(Image, f"{DRIVER}/image_raw", self.images.append, 5)
        self.node.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 10)

    def on_diagnostics(self, message):
        self.diagnostics.update({status.name: status.level for status in message.status})

    def wait(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            assert self.process.poll() is None, f"the container ended with {self.process.returncode}"
            if condition():
                return True
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return False

    def call(self, service, name, request, timeout=20.0):
        client = self.node.create_client(service, name)
        assert self.wait(client.service_is_ready, timeout), name
        future = client.call_async(request)
        assert self.wait(future.done, timeout), name
        return future.result()

    def load(self):
        request = LoadNode.Request(
            package_name="pylon_ros2_camera_component",
            plugin_name="pylon_ros2_camera::PylonROS2CameraNode",
            node_namespace="/camera_1",
            parameters=[Parameter(name, value=value).to_parameter_msg() for name, value in PARAMETERS.items()],
        )
        assert self.call(LoadNode, "/ComponentManager/_container/load_node", request).success

    def new_images(self, count, timeout):
        self.images.clear()
        return self.wait(lambda: len(self.images) >= count, timeout)

    def is_away(self):
        return any(
            level == DiagnosticStatus.ERROR
            for name, level in self.diagnostics.items()
            if name.endswith("camera_availability")
        )

    def stop(self):
        self.process.send_signal(signal.SIGINT)
        return self.process.wait(10)


@pytest.fixture
def driver(tmp_path):
    fake = subprocess.Popen([sys.executable, Path(__file__).with_name("fake_gige_camera.py"), network_interface(), "1"])
    rclpy.init()
    with open(tmp_path / "container.log", "w") as log:
        driver = Driver(log)
        time.sleep(1)
        assert fake.poll() is None, "the fake camera did not start, is UDP port 3956 in use?"
        yield driver
        driver.process.kill()
    fake.kill()
    driver.node.destroy_node()
    rclpy.shutdown()
    print((tmp_path / "container.log").read_text()[-5000:])


def test_camera_lost_while_asleep(driver):
    """The usual state of a camera that is only needed now and then: connected, asleep, not grabbing."""
    driver.load()
    assert driver.call(SetSleeping, f"{DRIVER}/set_sleeping", SetSleeping.Request(set_sleeping=True)).success
    assert driver.call(Trigger, f"{DRIVER}/stop_grabbing", Trigger.Request()).success
    assert driver.call(SetBool, f"{DRIVER}/set_trigger_mode", SetBool.Request(data=False)).success

    camera("drop")
    assert driver.wait(driver.is_away, 15)
    started = time.monotonic()
    response = driver.call(Trigger, f"{DRIVER}/start_grabbing", Trigger.Request())
    assert not response.success and "not available" in response.message
    assert time.monotonic() - started < 1
    assert driver.call(SetSleeping, f"{DRIVER}/set_sleeping", SetSleeping.Request(set_sleeping=False)).success

    camera("reboot")
    camera("up")
    assert driver.new_images(5, 20)
    # of the parameters, and of the services: free run, and grabbing as asked for while it was away
    assert float(camera("get ExposureTime")) == 5000.0
    assert float(camera("get Gain")) == 15.0
    assert camera("get TriggerMode") == "0"
    assert driver.stop() == 0


def test_camera_missing_at_the_start(driver):
    camera("drop")
    driver.load()
    assert driver.wait(driver.is_away, 10)
    camera("up")
    assert driver.new_images(5, 20)

    # and the shutdown does not wait for a camera that is away
    camera("drop")
    assert driver.wait(driver.is_away, 15)
    assert driver.stop() == 0
