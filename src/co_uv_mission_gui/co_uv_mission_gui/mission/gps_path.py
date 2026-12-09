"""Global Path to GNSS waypoints: what the UGV is handed.

The Main PC drives the rover over the FrodoBots SDK's local HTTP REST
interface, so the path Nav2 planned in the map frame has to leave here as
GNSS coordinates - an ordered waypoint list the rover follows using its own
GNSS and drive state.

Two things this module is honest about. The conversion needs a datum: the
WGS84 position the map origin sits at, which nothing in the mission measures
yet. Without one the document is still written, in map coordinates, flagged as
unconverted, rather than carrying invented latitudes. And it assumes the map's
+x points east and +y points north, which is true of a Nav2 map built from a
levelled cloud but is not something this module can verify.
"""
import os
from math import cos, degrees, radians, sin, sqrt

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

# A rover waypoint every metre. A NavFn path carries a pose every few
# centimetres - thousands of points describing a route a GNSS receiver could
# not resolve between, and more than the transport should carry.
DEFAULT_SPACING_M = 1.0


def parse_datum(text):
    """"lat,lon" (optionally ",alt") into floats; None when unset or unusable."""
    if not text:
        return None
    parts = [piece.strip() for piece in text.split(",")]
    if len(parts) not in (2, 3):
        return None
    try:
        values = [float(piece) for piece in parts]
    except ValueError:
        return None
    if not (-90.0 <= values[0] <= 90.0 and -180.0 <= values[1] <= 180.0):
        return None
    return tuple(values)


def datum_from_environment():
    return parse_datum(os.environ.get("CO_UV_MAP_DATUM"))


def enu_to_wgs84(datum_lat, datum_lon, east, north):
    """Local tangent plane to latitude/longitude.

    A flat-earth step off the datum, which is what the curvature of the earth
    over a mission-sized map amounts to: the error stays under a centimetre
    within a kilometre of the origin.
    """
    lat0 = radians(datum_lat)
    sin_lat = sin(lat0)
    # Metres per radian at the datum, along the meridian and the prime vertical.
    denominator = 1.0 - WGS84_E2 * sin_lat * sin_lat
    prime_vertical = WGS84_A / sqrt(denominator)
    meridian = WGS84_A * (1.0 - WGS84_E2) / (denominator ** 1.5)
    latitude = datum_lat + degrees(north / meridian)
    longitude = datum_lon + degrees(east / (prime_vertical * cos(lat0)))
    return latitude, longitude


def simplify(poses, spacing=DEFAULT_SPACING_M):
    """Thin a dense path to roughly one point per `spacing` metres.

    The first and last poses always survive: they are the rover's start and the
    survivor, and no thinning is allowed to move either.
    """
    if len(poses) < 3 or spacing <= 0:
        return list(poses)
    kept = [poses[0]]
    for pose in poses[1:-1]:
        last = kept[-1]
        if (pose[0] - last[0]) ** 2 + (pose[1] - last[1]) ** 2 >= spacing ** 2:
            kept.append(pose)
    kept.append(poses[-1])
    return kept


def waypoint_document(mission_id, frame_id, poses, datum=None,
                      spacing=DEFAULT_SPACING_M):
    """The JSON body handed to the UGV, converted when a datum is known."""
    thinned = simplify(poses, spacing)
    converted = datum is not None
    waypoints = []
    for sequence, pose in enumerate(thinned):
        x, y = float(pose[0]), float(pose[1])
        point = {"seq": sequence, "map_x": round(x, 3), "map_y": round(y, 3)}
        if converted:
            latitude, longitude = enu_to_wgs84(datum[0], datum[1], x, y)
            point["latitude"] = round(latitude, 8)
            point["longitude"] = round(longitude, 8)
        waypoints.append(point)
    return {
        "mission_id": mission_id,
        "source_frame": frame_id,
        "coordinate_system": "wgs84" if converted else "map",
        "converted": converted,
        "datum": ({"latitude": datum[0], "longitude": datum[1]}
                  if converted else None),
        "spacing_m": spacing,
        "source_pose_count": len(poses),
        "waypoint_count": len(waypoints),
        "waypoints": waypoints,
    }
