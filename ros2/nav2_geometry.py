"""Geographic conversion helpers for the Nav2 participant adapter."""
import math


def local_xy(latitude, longitude, origin_latitude, origin_longitude):
    """Return east/north metres in a local tangent plane around the first fix."""
    if not all(map(math.isfinite, (latitude, longitude, origin_latitude, origin_longitude))):
        raise ValueError("coordinates must be finite")
    if not (-90 <= latitude <= 90 and -90 <= origin_latitude <= 90
            and -180 <= longitude <= 180 and -180 <= origin_longitude <= 180):
        raise ValueError("coordinates are outside latitude/longitude bounds")
    east = math.radians(math.remainder(longitude - origin_longitude, 360)) * 6371000 * math.cos(math.radians(origin_latitude))
    north = math.radians(latitude - origin_latitude) * 6371000
    return east, north


def yaw_quaternion(yaw):
    if not math.isfinite(yaw):
        raise ValueError("yaw must be finite")
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)
