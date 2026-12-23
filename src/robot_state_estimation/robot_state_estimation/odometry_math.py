"""Pure differential-drive maths (no ROS), so it can be unit-tested on any machine."""
import math


def integrate(x, y, yaw, dphi_l, dphi_r, wheel_radius, wheel_separation):
    """Advance the pose by the wheel rotations [rad] since the last update (midpoint rule)."""
    ds = 0.5 * wheel_radius * (dphi_r + dphi_l)
    dyaw = wheel_radius * (dphi_r - dphi_l) / wheel_separation
    mid = yaw + 0.5 * dyaw
    return x + ds * math.cos(mid), y + ds * math.sin(mid), yaw + dyaw


def body_velocity(omega_l, omega_r, wheel_radius, wheel_separation):
    """Wheel speeds [rad/s] -> (forward speed [m/s], yaw rate [rad/s])."""
    v = 0.5 * wheel_radius * (omega_r + omega_l)
    w = wheel_radius * (omega_r - omega_l) / wheel_separation
    return v, w
