# Copyright (c) 2024 AIT - Austrian Institute of Technology GmbH
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Christoph Froehlich

import time
import weakref

from controller_manager_msgs.srv import ListControllers
from launch_testing_ros import WaitForTopics
import rclpy
from sensor_msgs.msg import JointState

# one client per node and service name, as with controller_manager's SingletonServiceCaller
_clients = weakref.WeakKeyDictionary()


def _get_client(node, service_name):
    clients = _clients.setdefault(node, {})
    if service_name not in clients:
        clients[service_name] = node.create_client(ListControllers, service_name)
    return clients[service_name]


# shortcut: copy of controller_manager.controller_manager_services.service_caller, as depending on
# controller_manager would be circular while it depends on this package for the deprecated
# controller_manager.test_utils; replace with its list_controllers once that module is removed
def _list_controllers(node, client, service_timeout=5.0, call_timeout=10.0, max_attempts=3):
    if not client.service_is_ready():
        node.get_logger().info(f"waiting for service {client.srv_name} to become available...")
        if not client.wait_for_service(timeout_sec=service_timeout):
            raise RuntimeError(f"Could not contact service {client.srv_name}")
    # some middlewares drop service responses, so retry instead of waiting forever
    for attempt in range(max_attempts):
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=call_timeout)
        if future.result() is not None:
            return future.result()
        node.get_logger().warning(
            f"Failed getting a result from calling {client.srv_name} in "
            f"{call_timeout}. (Attempt {attempt + 1} of {max_attempts}.)"
        )
    raise RuntimeError(
        f"Could not successfully call service {client.srv_name} after {max_attempts} attempts."
    )


def check_node_running(node, node_name, timeout=5.0):
    """
    Checks if a node with the specified name is running within a given timeout.

    Args:
      node (Node): The ROS 2 node instance to use for discovering nodes.
      node_name (str): The name of the node to check for.
      timeout (float, optional): The maximum time to wait for the node to appear, in seconds. Defaults to 5.0.

    Raises:
      AssertionError: If the node with the specified name is not found within the timeout period.
    """

    start = time.time()
    found = False
    while time.time() - start < timeout and not found:
        found = node_name in node.get_node_names()
        time.sleep(0.1)
    assert found, f"{node_name} not found!"


def check_controllers_running(node, cnames, namespace="", state="active", timeout=10.0):
    """
    Check if the specified controllers are running on the given node.

    Args:
      node (Node): The ROS 2 node instance to use for discovering controllers.
      cnames (list of str): List of controller names to check.
      namespace (str, optional): The namespace in which to look for controllers. Defaults to "".
      state (str, optional): The desired state of the controllers. Defaults to "active".
      timeout (float, optional): The maximum time, in seconds, to poll for the controller nodes and then
        again for the controller states. Defaults to 10.0. It is checked between polls only: each
        call of the list_controllers service may additionally wait up to 5 s for the service and
        up to 3 x 10 s for a response.

    Raises:
      AssertionError: If any of the specified controllers are not found or not in the desired state within the timeout period.
      RuntimeError: If the list_controllers service of the controller manager cannot be reached or does not respond.
    """

    # wait for controller to be loaded before we call the CM services
    found = {cname: False for cname in cnames}  # Define 'found' as a dictionary
    start = time.time()
    # namespace is either "/" (empty) or "/ns" if set
    # Use strip to handle both empty string and "/" correctly, always resulting in absolute namespace
    namespace_api = "/" + namespace.strip("/")

    while time.time() - start < timeout and not all(found.values()):
        node_names_namespaces = node.get_node_names_and_namespaces()
        for cname in cnames:
            if any(name == cname and ns == namespace_api for name, ns in node_names_namespaces):
                found[cname] = True
        time.sleep(0.1)
    assert all(
        found.values()
    ), f"Controller node(s) not found: {', '.join(['ns: ' + namespace_api + ', ctrl:' + cname for cname, is_found in found.items() if not is_found])}, but seeing {node.get_node_names_and_namespaces()}"

    found = {cname: False for cname in cnames}  # Define 'found' as a dictionary
    start = time.time()
    # Build absolute service name from namespace_api to avoid resolving against test node's namespace
    cm_service = namespace_api.rstrip("/") + "/controller_manager"
    # the name is absolute, so there is nothing to expand; create_client applies the remapping rules
    client = _get_client(node, f"{cm_service}/list_controllers")
    while time.time() - start < timeout and not all(found.values()):
        controllers = _list_controllers(node, client).controller
        assert controllers, "No controllers found!"
        for c in controllers:
            for cname in cnames:
                if c.name == cname and c.state == state:
                    found[cname] = True
                    break
        time.sleep(0.1)

    assert all(
        found.values()
    ), f"Controller(s) not found or not {state}: {', '.join([cname for cname, is_found in found.items() if not is_found])}"


def check_if_js_published(topic, joint_names):
    """
    Check if a JointState message is published on a given topic with the expected joint names.

    Args:
      topic (str): The name of the topic to check.
      joint_names (list of str): The expected joint names in the JointState message.

    Raises:
      RuntimeError: If no message is received on the topic within the timeout.
      AssertionError: If the number of joints in the message is incorrect,
              or the joint names do not match the expected names.
    """
    # context manager guarantees shutdown() (own context + non-daemon spin thread) on failure too
    with WaitForTopics([(topic, JointState)], timeout=20.0) as wait_for_topics:
        msg = wait_for_topics.received_messages(topic)[0]
        assert len(msg.name) == len(joint_names), "Wrong number of joints in message"
        # use a set to compare the joint names, as the order might be different
        assert set(msg.name) == set(joint_names), "Wrong joint names"
