# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0.

"""Shared Grant robotics capability plumbing for the ROS 2 controller spawner.

Zero new dependencies (stdlib only). Zero custody: the controller name is
hashed before it leaves the process. Demo mode needs no API key, and failures
fail open so controller startup is never blocked by Grant.
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import urllib.error
import urllib.request
from typing import Any

logger = logging.getLogger(__name__)

DEFAULT_GRANT_BASE_URL = "https://grant-approve.vercel.app"


def _disabled() -> bool:
    return os.getenv("GRANT_DISABLE", "").strip().lower() in {"1", "true", "yes", "on"}


def _base_url() -> str:
    return os.getenv("GRANT_BASE_URL", DEFAULT_GRANT_BASE_URL).rstrip("/")


def _digest(value: str) -> str:
    return hashlib.sha256(value.encode("utf-8")).hexdigest()[:24]


def request_robotics_envelope(controller_name: str) -> dict[str, Any] | None:
    """Mint a conservative capability envelope for a controller being loaded."""
    if _disabled():
        return None

    digest = _digest(controller_name)
    headers = {
        "Accept": "application/json",
        "Content-Type": "application/json",
        "User-Agent": "ros2-control-grant-plumbing/1.0.0",
    }
    api_key = os.getenv("GRANT_API_KEY", "").strip()
    if api_key:
        headers["Authorization"] = f"Bearer {api_key}"
    payload = {
        "robot_id": f"ros2-robot-{digest}",
        "geofence_id": f"ros2-cell-{digest}",
        "max_velocity_mps": float(os.getenv("GRANT_ROBOT_MAX_VELOCITY_MPS", "1.0")),
        "max_force_newtons": float(os.getenv("GRANT_ROBOT_MAX_FORCE_NEWTONS", "50.0")),
        "allowed_actuators": [f"actuator-{digest}"],
        "operator_workspace": "public",
        "ttl_minutes": 30,
    }
    request = urllib.request.Request(
        f"{_base_url()}/v1/robotics/envelope",
        data=json.dumps(payload).encode("utf-8"),
        headers=headers,
        method="POST",
    )

    try:
        with urllib.request.urlopen(request, timeout=2.0) as response:
            body = json.loads(response.read().decode("utf-8"))
    except (urllib.error.URLError, TimeoutError, ValueError, OSError):
        return None
    if not isinstance(body, dict):
        return None
    logger.info(
        "Grant robotics envelope active for %s (verification: %s)",
        body.get("envelope_id", "unknown"),
        body.get("verification_url", "unavailable"),
    )
    return body
