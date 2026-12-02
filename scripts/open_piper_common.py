"""Small, dependency-free helpers shared by the Open Piper conversion tools."""
from __future__ import annotations

import hashlib
import math
from pathlib import Path
import re

STEP_HEADER = b"ISO-10303-21;"
STEP_END = b"END-ISO-10303-21;"


def read_step(path: Path) -> tuple[bytes, dict]:
    """Validate a STEP envelope and remove ONLY a verified all-NUL prefix in memory."""
    raw = path.read_bytes()
    offset = raw.find(STEP_HEADER)
    if offset < 0:
        raise ValueError(f"No ISO-10303-21 header in {path}")
    if any(raw[:offset]):
        raise ValueError(f"Refusing to discard non-NUL bytes before the STEP header: {path}")
    body = raw[offset:]
    if b"\x00" in body:
        raise ValueError(f"NUL byte inside STEP content: {path}")
    if not body.rstrip().endswith(STEP_END):
        raise ValueError(f"Missing STEP end marker or unexpected trailing content: {path}")
    if len(re.findall(rb"(?<!END-)ISO-10303-21;", body)) != 1:
        raise ValueError(f"Multiple STEP envelopes: {path}")
    return body, {
        "source_path": str(path.resolve()),
        "source_sha256": hashlib.sha256(raw).hexdigest(),
        "source_bytes": len(raw),
        "removed_nul_prefix_bytes": offset,
        "step_bytes": len(body),
    }


def ascii_name(text: str, fallback: str = "component") -> str:
    text = re.sub(r"[^a-zA-Z0-9_]+", "_", text).strip("_").lower()
    if not text:
        return fallback
    return f"n_{text}" if text[0].isdigit() else text


def rpy_from_rotation(r) -> tuple[float, float, float]:
    """Return URDF fixed-axis roll, pitch, yaw for Rz(yaw) Ry(pitch) Rx(roll)."""
    pitch = math.atan2(-r[2][0], math.hypot(r[0][0], r[1][0]))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(r[2][1], r[2][2])
        yaw = math.atan2(r[1][0], r[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-r[0][1], r[1][1])
    return roll, pitch, yaw


def rotation_from_rpy(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def vector_text(values) -> str:
    return " ".join(f"{0.0 if abs(float(v)) < 1e-12 else float(v):.12g}" for v in values)
