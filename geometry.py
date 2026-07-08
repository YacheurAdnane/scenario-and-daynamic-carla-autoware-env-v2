"""
geometry.py
===========
Small, dependency-light helpers shared across the package.
"""
import carla


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def speed_mps(actor):
    return actor.get_velocity().length()


def speed_kmh(actor):
    return speed_mps(actor) * 3.6


def forward_dot(a, b):
    """Dot of two carla forward vectors in the XY plane (alignment test)."""
    return a.x * b.x + a.y * b.y


def signed_longitudinal(ego_tf, loc):
    """Signed distance of `loc` along the ego's forward axis (+ = ahead)."""
    f = ego_tf.get_forward_vector()
    return (loc.x - ego_tf.location.x) * f.x + (loc.y - ego_tf.location.y) * f.y


def ego_frame(ego_tf, loc):
    """Project `loc` into the ego frame -> (lon ahead, lat right), metres."""
    f = ego_tf.get_forward_vector()
    r = ego_tf.get_right_vector()
    dx, dy = loc.x - ego_tf.location.x, loc.y - ego_tf.location.y
    return dx * f.x + dy * f.y, dx * r.x + dy * r.y


def same_direction(wp_a, wp_b):
    """True if two waypoints run the same way down the same road."""
    return (wp_a.road_id == wp_b.road_id) and (wp_a.lane_id * wp_b.lane_id > 0)


def on_same_lane(wp_a, wp_b):
    return wp_a.road_id == wp_b.road_id and wp_a.lane_id == wp_b.lane_id
