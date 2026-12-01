#!/usr/bin/env python3
"""Parse and gate a perception target for the PiPER-cell MVEs.

The colour payload (``known_rectangle``) and the depth payload
(``depth_top_rectangle``) share the ``CellTarget`` contract: ``center_m`` and
a ``cell -> target`` transform whose +z is the top-face normal and whose +x is
the long axis. The depth payload adds the measured footprint, height, fill and
boundary RMS that this module checks before an MVE is allowed to plan.

The colour path keeps the original behaviour: ``CellTarget`` plus the top-face
normal check. The depth path adds a fail-closed gate. It never falls back to
a seed, a CLI pose or a different source: a rejected target stops the MVE
before any gateway command.
"""

from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path

import numpy as np

from jcheng_system_core.transport import CellTarget, TransportError

# The depth detector's working window (config/cell_piper_x_depth.yaml): the
# reachable table area, excluding the arm base behind the cell origin.
DEFAULT_ROI = (0.05, 0.55, -0.25, 0.30)

# Fail-closed thresholds for a depth top-face payload. They are deliberately
# loose enough for the 128 x 86 mm tray and the other cell objects, and tight
# enough to reject a wall, the arm base or a fragment.
MIN_SIZE_M = 0.05
MAX_SIZE_M = 0.30
MIN_HEIGHT_M = 0.005
MAX_HEIGHT_M = 0.15
MIN_FILL = 0.50
MAX_BOUNDARY_RMS_MM = 25.0
MAX_CENTER_HEIGHT_MISMATCH_M = 0.005
YAW_SOURCES = ('side_wall', 'top_edge', 'seed')


@dataclasses.dataclass(frozen=True)
class TargetPose:
    """A parsed target, ready for the MVE planners."""

    x: float
    y: float
    yaw_deg: float
    source: str
    target: CellTarget
    payload: dict
    notes: tuple[str, ...] = ()


def _number(payload, key, *, context):
    value = payload.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TransportError(
            '{} payload is missing a numeric {}'.format(context, key))
    value = float(value)
    if not math.isfinite(value):
        raise TransportError(
            '{} payload {} is not finite'.format(context, key))
    return value


def _pair(payload, key, *, context):
    value = payload.get(key)
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise TransportError(
            '{} payload is missing a two-element {}'.format(context, key))
    values = []
    for item in value:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise TransportError(
                '{} payload {} must be numeric'.format(context, key))
        item = float(item)
        if not math.isfinite(item):
            raise TransportError(
                '{} payload {} is not finite'.format(context, key))
        values.append(item)
    return values


def _gate_depth(payload, target, *, roi, expected_length_m,
                expected_width_m, size_tolerance_m):
    """Apply the depth payload's consistency and cell-window gates."""
    if payload.get('frame_id') != 'depth_top_rectangle':
        raise TransportError(
            'target is not a depth top-face payload (frame_id {!r})'.format(
                payload.get('frame_id')))

    length, width = _pair(payload, 'dimensions_m', context='depth')
    if not (MIN_SIZE_M <= width <= length <= MAX_SIZE_M):
        raise TransportError(
            'depth target size {:.3f} x {:.3f} m is outside [{:.3f}, {:.3f}]'
            .format(length, width, MIN_SIZE_M, MAX_SIZE_M))
    height = _number(payload, 'height_m', context='depth')
    if not MIN_HEIGHT_M <= height <= MAX_HEIGHT_M:
        raise TransportError(
            'depth target height {:.4f} m is outside [{:.3f}, {:.3f}]'.format(
                height, MIN_HEIGHT_M, MAX_HEIGHT_M))
    fill = _number(payload, 'fill', context='depth')
    if not 0.0 <= fill <= 1.0 or fill < MIN_FILL:
        raise TransportError(
            'depth target fill {:.2f} is below the {:.2f} gate'.format(
                fill, MIN_FILL))
    boundary = _number(payload, 'boundary_rms_mm', context='depth')
    if not 0.0 <= boundary <= MAX_BOUNDARY_RMS_MM:
        raise TransportError(
            'depth target boundary RMS {:.1f} mm exceeds the {:.1f} mm gate'
            .format(boundary, MAX_BOUNDARY_RMS_MM))
    yaw_source = payload.get('yaw_source')
    if yaw_source not in YAW_SOURCES:
        raise TransportError(
            'depth target yaw_source {!r} is not one of {}'.format(
                yaw_source, ', '.join(YAW_SOURCES)))
    center = target.center_m
    if abs(center[2] - height) > MAX_CENTER_HEIGHT_MISMATCH_M:
        raise TransportError(
            'depth target center z {:.4f} m and height {:.4f} m disagree'
            .format(center[2], height))
    x_min, x_max, y_min, y_max = roi
    if not (x_min <= center[0] <= x_max and y_min <= center[1] <= y_max):
        raise TransportError(
            'depth target ({:.4f}, {:.4f}) is outside the cell window '
            'x {}..{} y {}..{}'.format(
                center[0], center[1], x_min, x_max, y_min, y_max))
    if expected_length_m is not None:
        if abs(length - expected_length_m) > size_tolerance_m:
            raise TransportError(
                'depth target length {:.3f} m differs from the expected '
                '{:.3f} m by more than {:.3f} m'.format(
                    length, expected_length_m, size_tolerance_m))
    if expected_width_m is not None:
        if abs(width - expected_width_m) > size_tolerance_m:
            raise TransportError(
                'depth target width {:.3f} m differs from the expected '
                '{:.3f} m by more than {:.3f} m'.format(
                    width, expected_width_m, size_tolerance_m))
    notes = []
    if yaw_source == 'seed':
        notes.append(
            'yaw_source=seed: no side wall or top edge refined the yaw')
    return tuple(notes)


def load_target(path: str | Path, source: str = 'colour', *,
                roi=DEFAULT_ROI, expected_length_m=None,
                expected_width_m=None, size_tolerance_m=0.010):
    """Load a target JSON and return a gated :class:`TargetPose`.

    ``source='colour'`` keeps the original target parsing. ``source='depth'``
    requires a ``depth_top_rectangle`` payload and applies the gates above.
    """
    payload = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(payload, dict):
        raise TransportError('target must be a JSON mapping')
    target = CellTarget.from_dict(payload)
    rotation = np.asarray(target.transform[:3, :3], dtype=np.float64)
    if rotation[2, 2] < 0.9:
        raise TransportError(
            'target {} is not a top-face pose (normal z {:.2f})'.format(
                path, float(rotation[2, 2])))
    yaw_deg = math.degrees(math.atan2(
        float(rotation[1, 0]), float(rotation[0, 0])))
    x, y = float(target.center_m[0]), float(target.center_m[1])

    if source == 'colour':
        notes = ()
    elif source == 'depth':
        notes = _gate_depth(
            payload, target, roi=roi,
            expected_length_m=expected_length_m,
            expected_width_m=expected_width_m,
            size_tolerance_m=size_tolerance_m)
    else:
        raise TransportError(
            "target source {!r} is not 'colour' or 'depth'".format(source))
    return TargetPose(
        x=x, y=y, yaw_deg=yaw_deg, source=source, target=target,
        payload=payload, notes=notes)
