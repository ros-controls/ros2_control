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

"""Deprecated, use ``controller_manager_testing.test_utils`` instead."""

import warnings

from controller_manager.controller_manager_services import ServiceNotFoundError

try:
    from controller_manager_testing.test_utils import (
        check_controllers_running as _check_controllers_running,
        check_if_js_published,
        check_node_running,
    )
except ModuleNotFoundError as e:
    if e.name not in ("controller_manager_testing", "controller_manager_testing.test_utils"):
        raise
    raise ModuleNotFoundError(
        "controller_manager.test_utils moved to the controller_manager_testing package: add "
        "<test_depend>controller_manager_testing</test_depend> to your package.xml and import "
        "from controller_manager_testing.test_utils",
        name=e.name,
    ) from e


def check_controllers_running(node, cnames, namespace="", state="active", timeout=10.0):
    """
    Check if the specified controllers are running, see ``controller_manager_testing.test_utils``.

    Raises:
      AssertionError: If any of the specified controllers are not found or not in the desired state within the timeout period.
      ServiceNotFoundError: If the list_controllers service of the controller manager cannot be reached.
      RuntimeError: If the list_controllers service does not respond.
    """
    try:
        return _check_controllers_running(node, cnames, namespace, state, timeout)
    except RuntimeError as e:
        if str(e).startswith("Could not contact service"):
            raise ServiceNotFoundError(str(e)) from e
        raise


__all__ = ["check_controllers_running", "check_if_js_published", "check_node_running"]

warnings.warn(
    "controller_manager.test_utils is deprecated and will be removed; add "
    "<test_depend>controller_manager_testing</test_depend> to your package.xml and import "
    "from controller_manager_testing.test_utils instead",
    FutureWarning,
    stacklevel=2,
)
