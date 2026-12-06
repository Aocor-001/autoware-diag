"""Pix-specific interpretation of chassis and gate mode observations."""
from __future__ import annotations

from .parsers import _CONTROL_MODE_LABELS, _GATE_MODE_LABELS
from .window import window_iso

CHASSIS_MODE = '/vehicle/status/control_mode'
GATE_MODE = '/control/current_gate_mode'
MODE_TOPICS = (CHASSIS_MODE, GATE_MODE)
MODE_MAX_SKEW_NS = 250_000_000


def mode_value(topic, data, schema):
    names = ('mode',) if topic == CHASSIS_MODE else ('data', 'gate_mode', 'mode')
    value = next((data[key] for key in names if key in data), None)
    if isinstance(value, str):
        return {'value': value, 'label': value.upper()}
    if not isinstance(value, int) or isinstance(value, bool):
        return None
    labels = _CONTROL_MODE_LABELS if topic == CHASSIS_MODE else _GATE_MODE_LABELS
    label = labels.get(value, 'UNKNOWN')
    if schema is not None:
        # Some deployed GateMode schemas have a distinct MANUAL constant.
        # Preserve EXTERNAL when that is what the bag's schema declares.
        for line in schema.data.decode('utf-8', 'replace').splitlines():
            if line.startswith('==='):
                break
            left, sep, right = line.split('#', 1)[0].partition('=')
            fields = left.split()
            if sep and len(fields) == 2 and right.strip() == str(value):
                label = fields[-1]
                break
    return {'value': value, 'label': label}


def pix_mode(chassis, gate):
    chassis = 'AUTO' if chassis == 'AUTONOMOUS' else chassis
    gate = 'AUTO' if gate == 'AUTONOMOUS' else gate
    return {('AUTO', 'AUTO'): 'AUTONOMOUS',
            ('MANUAL', 'AUTO'): 'MANUAL_TAKEOVER_WITH_AUTO_GATE',
            ('MANUAL', 'MANUAL'): 'MANUAL'}.get((chassis, gate), 'UNRESOLVED')


class ModeEvidence:
    def __init__(self):
        self.latest = {}
        self.last_state = None

    def add(self, topic, state, log_time_ns):
        if topic in self.latest and log_time_ns < self.latest[topic]['log_time_ns']:
            return None
        self.latest[topic] = dict(state, log_time_ns=log_time_ns)
        row = self.snapshot()
        signature = (row['state'], *(row[side]['label'] if row[side] else None
                                    for side in ('chassis', 'gate')))
        if row['state'] == 'INSUFFICIENT_EVIDENCE' and self.last_state is None:
            return None
        if self.last_state == signature:
            return None
        event = 'initial_state' if self.last_state is None else 'observed_change'
        self.last_state = signature
        return dict(row, event=event, log_time_ns=log_time_ns, log_time=window_iso(log_time_ns))

    def snapshot(self, as_of_ns=None):
        chassis, gate = (self.latest.get(topic) for topic in MODE_TOPICS)
        skew = abs(chassis['log_time_ns'] - gate['log_time_ns']) if chassis and gate else None
        fresh = True
        if as_of_ns is not None:
            fresh = all(sample and 0 <= as_of_ns - sample['log_time_ns'] <= MODE_MAX_SKEW_NS
                        for sample in (chassis, gate))
        state = 'INSUFFICIENT_EVIDENCE'
        if fresh and skew is not None and skew <= MODE_MAX_SKEW_NS:
            state = pix_mode(chassis['label'], gate['label'])
        return {'state': state, 'chassis': chassis, 'gate': gate,
                'pair_skew_ms': skew / 1e6 if skew is not None else None}
