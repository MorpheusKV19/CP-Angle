"""CRC-16/CCITT-FALSE framing utilities matching docs/protocol.md."""

from __future__ import annotations

import json
from typing import Any, Dict, Tuple


def crc16_ccitt_false(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def encode_frame(payload: Dict[str, Any]) -> bytes:
    """Encode a dictionary as `$<JSON>*<CRC16_HEX>\\r\\n`."""
    body = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    if len(body) > 500:
        raise ValueError(f"Frame payload too large: {len(body)} bytes (limit 500)")
    crc = crc16_ccitt_false(body)
    return b"$" + body + f"*{crc:04X}\r\n".encode("ascii")


def decode_frame(raw: bytes) -> Tuple[bool, Dict[str, Any] | None, str]:
    """Decode and verify a framed JSON packet.

    Returns (ok, payload_dict, error_reason).
    """
    text = raw.strip()
    if not text.startswith(b"$") or b"*" not in text:
        return False, None, "INVALID_DELIMITERS"
    star_idx = text.rfind(b"*")
    body = text[1:star_idx]
    crc_hex = text[star_idx + 1 :]
    if len(crc_hex) != 4:
        return False, None, "INVALID_CRC_LEN"
    try:
        expected_crc = int(crc_hex.decode("ascii"), 16)
    except (UnicodeDecodeError, ValueError):
        return False, None, "INVALID_CRC_HEX"
    actual_crc = crc16_ccitt_false(body)
    if actual_crc != expected_crc:
        return False, None, "CRC_MISMATCH"
    try:
        obj = json.loads(body.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError):
        return False, None, "INVALID_JSON"
    if not isinstance(obj, dict):
        return False, None, "PAYLOAD_NOT_OBJECT"
    return True, obj, ""
