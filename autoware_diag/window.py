"""Shared nanosecond-precise log time windows."""
from __future__ import annotations

import re
from datetime import datetime
from decimal import Decimal, InvalidOperation
from typing import Any

from dateutil import parser as dateutil_parser

from .errors import INVALID_PARAMS, AnalysisError


def _seconds_to_ns(value: Any) -> int:
    seconds = Decimal(str(value))
    # MCAP timestamps are unsigned 64-bit nanoseconds. Also bound offsets so
    # formatting/extreme exponents cannot cause overflow or unbounded allocation.
    if not seconds.is_finite() or abs(seconds) > 2**64 / 1e9:
        raise ValueError("seconds out of range")
    return int(seconds * 1_000_000_000)


def _parse_time_value(val: Any, label: str = "time", *, iso=False) -> int:
    """Parse Unix seconds or ISO timestamps without a floating-point round trip."""
    try:
        if not iso:
            try:
                return _seconds_to_ns(val)
            except InvalidOperation:
                if not isinstance(val, str):
                    raise
        text = val.strip()
        date = dateutil_parser.parse(text)
        fraction = re.search(r"\d{2}:\d{2}:\d{2}[.,](\d+)", text)
        nanos = int(fraction[1][:9].ljust(9, '0')) if fraction else date.microsecond * 1000
        return int(date.replace(microsecond=0).timestamp()) * 1_000_000_000 + nanos
    except (ValueError, InvalidOperation, OverflowError, OSError) as exc:
        raise AnalysisError(INVALID_PARAMS, f"Cannot parse {label}={val!r} (expected Unix seconds or ISO string)") from exc


def window_iso(ns: int) -> str:
    seconds, nanos = divmod(ns, 1_000_000_000)
    local = datetime.fromtimestamp(seconds).astimezone()
    if nanos % 1000 == 0:
        return local.replace(microsecond=nanos // 1000).isoformat()
    return local.strftime("%Y-%m-%dT%H:%M:%S") + f".{nanos:09d}" + local.isoformat()[19:]


def parse_window(args, default_seconds=2):
    is_range = bool(
        args.get("start") is not None or args.get("start_iso") is not None
        or args.get("end") is not None or args.get("end_iso") is not None
    )
    is_point = bool(
        args.get("timestamp") is not None or args.get("timestamp_iso") is not None
    )

    if is_range and (args.get('start', args.get('start_iso')) is None
                     or args.get('end', args.get('end_iso')) is None):
        raise AnalysisError(INVALID_PARAMS, 'Provide both start and end of the range')
    if is_range:
        # Time range mode — 直接取值，避免 args[key] 的 KeyError 风险
        ts_start_ns = _parse_time_value(
            args.get("start", args.get("start_iso")),
            label="start/start_iso", iso="start" not in args,
        )
        ts_end_ns = _parse_time_value(
            args.get("end", args.get("end_iso")),
            label="end/end_iso", iso="end" not in args,
        )
        if ts_end_ns <= ts_start_ns:
            raise AnalysisError(INVALID_PARAMS, "end must be after start")
        ts_ns = None  # no center point
    elif is_point:
        # Single point mode
        ts_ns = _parse_time_value(
            args.get("timestamp", args.get("timestamp_iso")),
            label="timestamp/timestamp_iso", iso="timestamp" not in args,
        )
        try:
            window_ns = _seconds_to_ns(args.get("window_seconds", default_seconds))
        except (ValueError, InvalidOperation) as exc:
            raise AnalysisError(INVALID_PARAMS, "window_seconds must be a positive number") from exc
        if window_ns <= 0:
            raise AnalysisError(INVALID_PARAMS, "window_seconds must be positive")
        ts_start_ns = ts_ns - window_ns
        ts_end_ns = ts_ns + window_ns
    else:
        raise AnalysisError(
            INVALID_PARAMS,
            "Provide either timestamp/timestamp_iso (point mode) "
            "or start/end or start_iso/end_iso (range mode)",
        )

    return ts_start_ns, ts_end_ns, ts_ns


def bounded_window(args, default_seconds, max_duration):
    start, end, center = parse_window(args, default_seconds)
    if start < 0 or end >= 2**64 or end - start > max_duration * 10**9:
        raise AnalysisError(INVALID_PARAMS, f"Expected a valid log-time window of at most {max_duration} seconds")
    return start, end, center


def time_range(start, end):
    return {"start_ns": start, "end_ns": end, "start_iso": window_iso(start),
            "end_iso": window_iso(end), "duration_seconds": (end - start) / 1e9}


def message_stamp_ns(message):
    stamp = getattr(getattr(message, 'header', None), 'stamp', None)
    if stamp is None:
        stamp = getattr(message, 'stamp', None)
    if hasattr(stamp, 'sec') and hasattr(stamp, 'nanosec'):
        return stamp.sec * 10**9 + stamp.nanosec
    return None
