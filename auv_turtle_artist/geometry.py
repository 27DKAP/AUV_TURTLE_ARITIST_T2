import math
from typing import Tuple


SHAPE_SPECS = {
    "square": (4, math.pi / 2.0),
    "triangle": (3, (2.0 * math.pi) / 3.0),
}


def get_shape_spec(shape_type: str) -> Tuple[int, float]:
    """Return (num_sides, exterior_turn_angle_rad) for a supported shape."""
    if not isinstance(shape_type, str):
        raise ValueError("Shape type must be a string.")
    key = shape_type.strip().lower()
    if key not in SHAPE_SPECS:
        raise ValueError(
            f"Unsupported shape '{shape_type}'. Supported shapes: {sorted(SHAPE_SPECS.keys())}"
        )
    return SHAPE_SPECS[key]


def compute_turn_angle(num_sides: int) -> float:
    """Return exterior turn angle in radians for a regular polygon with num_sides >= 3."""
    if num_sides < 3:
        raise ValueError("num_sides must be >= 3")
    return (2.0 * math.pi) / float(num_sides)


def compute_travel_duration(distance: float, speed: float) -> float:
    """Return travel duration in seconds for distance >= 0 and speed > 0."""
    if distance < 0.0:
        raise ValueError("distance must be non-negative")
    if speed <= 0.0:
        raise ValueError("speed must be positive")
    return float(distance) / float(speed)


def compute_percent_complete(
    completed_sides: int,
    current_side_fraction: float,
    total_sides: int,
) -> float:
    """Compute overall shape completion percentage in [0.0, 100.0]."""
    if total_sides <= 0:
        raise ValueError("total_sides must be positive")
    clamped_sides = max(0, min(completed_sides, total_sides))
    clamped_frac = max(0.0, min(current_side_fraction, 1.0))
    if clamped_sides >= total_sides:
        return 100.0
    pct = ((clamped_sides + clamped_frac) / float(total_sides)) * 100.0
    return max(0.0, min(100.0, pct))


def clamp_follower_command(
    dx: float,
    dy: float,
    standoff: float,
    kp_linear: float,
    kp_angular: float,
    max_linear: float,
    max_angular: float,
) -> Tuple[float, float, float]:
    """Compute (linear_x, angular_z, distance_to_target) maintaining standoff distance."""
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return 0.0, 0.0, 0.0

    error = dist - standoff
    if abs(error) < 0.05:
        lin_cmd = 0.0
    else:
        lin_cmd = kp_linear * error
        lin_cmd = max(-max_linear, min(max_linear, lin_cmd))

    desired_yaw = math.atan2(dy, dx)
    ang_cmd = kp_angular * desired_yaw
    ang_cmd = max(-max_angular, min(max_angular, ang_cmd))
    return lin_cmd, ang_cmd, dist