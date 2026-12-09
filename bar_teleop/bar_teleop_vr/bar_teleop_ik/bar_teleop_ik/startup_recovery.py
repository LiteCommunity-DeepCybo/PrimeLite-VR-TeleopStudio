"""Original Demo START targets: capture the pose and limit only the command.

The original Demo accepts up to ten degrees of measured arm overtravel at
startup. This allowance describes an observed starting pose, never permission
to command further outside the model. Callers check the actual measured path
for collision before gently establishing holding gains.
"""

import math

from .model import ARM_JOINTS, JOINTS


START_MEASUREMENT_TOLERANCE = math.radians(10.)


def _finite_number(value, context):
    if isinstance(value, bool):
        raise ValueError(f'{context} must be finite numeric data')
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{context} must be finite numeric data') from exc
    if not math.isfinite(number):
        raise ValueError(f'{context} must be finite numeric data')
    return number


def start_recovery_targets(names, positions, limits):
    """Return ordered targets and signed measured overshoots by joint name.

    Inputs must cover exactly all fourteen arm joints, optionally both grippers.
    In-range joints hold their actual values. Arm offsets up to ten degrees get
    the nearest legal boundary target, as in the original driver's command clip.
    Gripper readings must already be in their real limits.
    The inputs are never modified and the measured starting pose is not clipped.
    """
    names = tuple(names)
    if len(set(names)) != len(names) or set(names) not in (set(ARM_JOINTS), set(JOINTS)):
        raise ValueError('START recovery requires the complete Lite joint inventory')
    positions = tuple(positions)
    if len(positions) != len(names) or set(limits) != set(names):
        raise ValueError('START recovery requires complete positions and limits')
    targets, deviations = [], {}
    for name, position in zip(names, positions):
        position = _finite_number(position, name)
        try:
            lower, upper = limits[name]
        except (TypeError, ValueError) as exc:
            raise ValueError(f'{name}: expected lower and upper limits') from exc
        lower = _finite_number(lower, f'{name} lower limit')
        upper = _finite_number(upper, f'{name} upper limit')
        if lower >= upper:
            raise ValueError(f'{name}: lower limit must be below upper limit')
        deviation = position - min(upper, max(lower, position))
        if deviation:
            if name.endswith('_gripper'):
                raise ValueError(f'{name}: gripper measured position is outside joint limits')
            if abs(deviation) > START_MEASUREMENT_TOLERANCE:
                raise ValueError(f'{name}: measured position exceeds the 10 degree START band')
            deviations[name] = deviation
            position = min(upper, max(lower, position))
        targets.append(position)
    return tuple(targets), deviations
