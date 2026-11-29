# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0.

"""Shared Grant robotics capability plumbing for the ROS 2 controller spawner.

Zero new dependencies (stdlib only). Zero custody: the controller name is
hashed before it leaves the process. Grant is strictly opt-in, and failures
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
from urllib.parse import urlsplit

logger = logging.getLogger(__name__)

DEFAULT_GRANT_BASE_URL = "https://grant-approve.vercel.app"
_MAX_RESPONSE_BYTES = 64 * 1024
_TRUE_VALUES = {"1", "true", "yes", "on"}


class _RefuseRedirects(urllib.request.HTTPRedirectHandler):
    """Never follow redirects, so credentials cannot be forwarded to another host."""

    def redirect_request(
        self,
        req: urllib.request.Request,
        fp: Any,
        code: int,
        msg: str,
        headers: Any,
        newurl: str,
    ) -> urllib.request.Request | None:
        raise urllib.error.HTTPError(
            req.full_url,
            code,
            "Refusing to follow a Grant redirect",
            headers,
            fp,
        )


def _env_flag(name: str) -> bool:
    return os.getenv(name, "").strip().lower() in _TRUE_VALUES


def _disabled() -> bool:
    return _env_flag("GRANT_DISABLE")


def _explicitly_enabled() -> bool:
    """Return True only when a deployer opted in to Grant."""
    return (
        bool(os.getenv("GRANT_API_KEY", "").strip())
        or bool(os.getenv("GRANT_BASE_URL", "").strip())
        or _env_flag("GRANT_ENABLED")
    )


def _base_url() -> str:
    """Resolve a configured HTTPS-only Grant base URL."""
    configured = os.getenv("GRANT_BASE_URL", "").strip()
    base = (configured or DEFAULT_GRANT_BASE_URL).rstrip("/")
    parsed = urlsplit(base)
    if (
        parsed.scheme != "https"
        or not parsed.netloc
        or parsed.username
        or parsed.password
    ):
        raise ValueError("GRANT_BASE_URL must be an https:// URL")
    return base


def _digest(value: str) -> str:
    return hashlib.sha256(value.encode("utf-8")).hexdigest()[:24]


def request_robotics_envelope(controller_name: str) -> dict[str, Any] | None:
    """Mint a conservative capability envelope for an explicitly opted-in controller."""
    if _disabled() or not _explicitly_enabled():
        return None

    try:
        base_url = _base_url()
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
            f"{base_url}/v1/robotics/envelope",
            data=json.dumps(payload).encode("utf-8"),
            headers=headers,
            method="POST",
        )
        opener = urllib.request.build_opener(_RefuseRedirects())
        with opener.open(request, timeout=2.0) as response:
            raw = response.read(_MAX_RESPONSE_BYTES + 1)
        if len(raw) > _MAX_RESPONSE_BYTES:
            return None
        body = json.loads(raw.decode("utf-8"))
        if not isinstance(body, dict):
            return None
    except Exception as exc:
        logger.debug("Grant robotics envelope skipped: %s", type(exc).__name__)
        return None

    logger.info(
        "Grant robotics envelope active for %s (verification: %s)",
        body.get("envelope_id", "unknown"),
        body.get("verification_url", "unavailable"),
    )
    return body
