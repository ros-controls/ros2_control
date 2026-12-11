# Copyright 2026 ros2_control Development Team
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

import subprocess
import sys
import threading
import unittest
from unittest import mock

from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.task import Future

from controller_manager_testing.test_utils import (
    _list_controllers,
    check_controllers_running,
    check_node_running,
)


class ClientDroppingResponses:
    """Client whose first responses never arrive, as with middlewares that drop them."""

    srv_name = "controller_manager/list_controllers"

    def __init__(self, dropped):
        self.dropped = dropped
        self.calls = 0

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.calls += 1
        future = Future()
        if self.calls > self.dropped:
            future.set_result(ListControllers.Response())
        return future


class TestCheckControllersRunning(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_check_controllers_running")
        self.executor = SingleThreadedExecutor()
        self.spin_thread = threading.Thread(target=self.executor.spin)
        self.spin_thread.start()

    def tearDown(self):
        nodes = self.executor.get_nodes()
        self.executor.shutdown()
        self.spin_thread.join()
        for node in nodes:
            node.destroy_node()
        self.node.destroy_node()

    def start_controller_manager(self, namespace, controllers, serve=True):
        # Each test uses its own namespace, so it can neither see the nodes of another test
        # nor a real controller_manager started by a test running in parallel.
        for name, _ in controllers:
            self.executor.add_node(rclpy.create_node(name, namespace=namespace))
        if serve:
            self.serve_list_controllers(namespace, controllers)

    def serve_list_controllers(self, namespace, controllers):
        def list_controllers(request, response):
            response.controller = [ControllerState(name=n, state=s) for n, s in controllers]
            return response

        cm = rclpy.create_node("controller_manager", namespace=namespace)
        cm.create_service(ListControllers, "~/list_controllers", list_controllers)
        self.executor.add_node(cm)

    def test_active(self):
        self.start_controller_manager("/active", [("ctrl_a", "active"), ("ctrl_b", "active")])
        check_controllers_running(self.node, ["ctrl_a", "ctrl_b"], namespace="active")

    def test_namespace_forms_and_state(self):
        for namespace in ("ns_relative", "/ns_absolute", "/ns_trailing_slash/"):
            with self.subTest(namespace=namespace):
                self.start_controller_manager("/" + namespace.strip("/"), [("ctrl", "inactive")])
                check_controllers_running(
                    self.node, ["ctrl"], namespace=namespace, state="inactive"
                )

    def test_wrong_state(self):
        self.start_controller_manager("/wrong_state", [("ctrl", "inactive")])
        with self.assertRaisesRegex(AssertionError, "not active"):
            check_controllers_running(self.node, ["ctrl"], namespace="wrong_state", timeout=1.0)

    def test_one_client_per_node_and_service(self):
        self.start_controller_manager("/one_client", [("ctrl", "active")])
        with mock.patch.object(
            self.node, "create_client", wraps=self.node.create_client
        ) as create_client:
            check_controllers_running(self.node, ["ctrl"], namespace="one_client")
            check_controllers_running(self.node, ["ctrl"], namespace="one_client")
        create_client.assert_called_once_with(
            ListControllers, "/one_client/controller_manager/list_controllers"
        )
        self.assertEqual(len(list(self.node.clients)), 1)

    def test_remapping_is_applied_once(self):
        # rules a -> b and b -> c: only one is applied, so the client reaches b
        rules = []
        for source, target in (("a", "b"), ("b", "c")):
            rules += [
                "-r",
                f"/remap_{source}/controller_manager/list_controllers:="
                f"/remap_{target}/controller_manager/list_controllers",
            ]
        node = rclpy.create_node(
            "remapped", cli_args=["--ros-args", *rules], use_global_arguments=False
        )
        self.addCleanup(node.destroy_node)
        self.start_controller_manager("/remap_a", [("ctrl", "active")], serve=False)
        self.serve_list_controllers("/remap_b", [("ctrl", "active")])
        self.serve_list_controllers("/remap_c", [("ctrl", "inactive")])
        check_controllers_running(node, ["ctrl"], namespace="remap_a", timeout=1.0)

    def test_service_missing(self):
        self.start_controller_manager("/no_service", [("ctrl", "active")], serve=False)
        with self.assertRaisesRegex(
            RuntimeError,
            "Could not contact service /no_service/controller_manager/list_controllers",
        ):
            check_controllers_running(self.node, ["ctrl"], namespace="no_service")

    def test_service_appears_after_timeout(self):
        # timeout bounds the polling only, the first call still waits for the service
        controllers = [("ctrl", "active")]
        self.start_controller_manager("/late_service", controllers, serve=False)
        timer = threading.Timer(1.5, self.serve_list_controllers, ("/late_service", controllers))
        timer.start()
        try:
            check_controllers_running(self.node, ["ctrl"], namespace="late_service", timeout=1.0)
        finally:
            timer.join()

    def test_node_running(self):
        self.start_controller_manager("/node_running", [("ctrl", "active")], serve=False)
        check_node_running(self.node, "ctrl")
        with self.assertRaisesRegex(AssertionError, "missing not found"):
            check_node_running(self.node, "missing", timeout=0.5)

    def test_retry_after_lost_response(self):
        client = ClientDroppingResponses(dropped=2)
        _list_controllers(self.node, client, call_timeout=0.1)
        self.assertEqual(client.calls, 3)

    def test_give_up_after_max_attempts(self):
        client = ClientDroppingResponses(dropped=3)
        with self.assertRaisesRegex(RuntimeError, "after 3 attempts"):
            _list_controllers(self.node, client, call_timeout=0.1)
        self.assertEqual(client.calls, 3)


class TestImports(unittest.TestCase):
    def test_does_not_import_controller_manager(self):
        # controller_manager depends on this package, so importing it here would be a
        # dependency cycle
        code = (
            "import sys, controller_manager_testing.test_utils; "
            "loaded = sorted(m for m in sys.modules if m.split('.')[0] == 'controller_manager'); "
            "assert not loaded, loaded"
        )
        result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
