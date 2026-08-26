"""Quaternion and rigid-transform helpers.

Quaternions are (x, y, z, w) numpy arrays, matching geometry_msgs. Nothing
here imports ROS, so the marker maths stays unit-testable on its own.
"""
import numpy as np


def normalize(quaternion) -> np.ndarray:
    q = np.asarray(quaternion, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(q))
    if norm < 1e-12:
        raise ValueError("Cannot normalize a zero quaternion")
    return q / norm


def multiply(left, right) -> np.ndarray:
    """Return left * right, i.e. right applied first."""
    x1, y1, z1, w1 = np.asarray(left, dtype=np.float64).reshape(4)
    x2, y2, z2, w2 = np.asarray(right, dtype=np.float64).reshape(4)
    return np.array(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ]
    )


def rotate(quaternion, vector) -> np.ndarray:
    q = np.asarray(quaternion, dtype=np.float64).reshape(4)
    v = np.asarray(vector, dtype=np.float64).reshape(3)
    u = q[:3]
    w = float(q[3])
    return 2.0 * np.dot(u, v) * u + (w * w - np.dot(u, u)) * v + 2.0 * w * np.cross(u, v)


def matrix_from_quaternion(quaternion) -> np.ndarray:
    x, y, z, w = normalize(quaternion)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def quaternion_from_matrix(matrix) -> np.ndarray:
    """Shepperd's method: pick the branch with the largest denominator."""
    m = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(m))
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] >= m[1, 1] and m[0, 0] >= m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] >= m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return normalize(np.array([x, y, z, w]))


def slerp(left, right, ratio: float) -> np.ndarray:
    """Interpolate between two orientations along the shortest arc."""
    start = normalize(left)
    end = normalize(right)
    dot = float(np.dot(start, end))
    if dot < 0.0:
        # q and -q are the same rotation; flip so the arc is the short one.
        end = -end
        dot = -dot
    if dot > 0.9995:
        # Nearly parallel: slerp is numerically unstable, and a straight line
        # between them is indistinguishable at this separation.
        return normalize(start + (end - start) * float(ratio))
    theta = np.arccos(np.clip(dot, -1.0, 1.0))
    sin_theta = np.sin(theta)
    a = np.sin((1.0 - ratio) * theta) / sin_theta
    b = np.sin(ratio * theta) / sin_theta
    return normalize(a * start + b * end)


def compose(parent_translation, parent_rotation, child_translation, child_rotation):
    """Chain parent_from_mid with mid_from_child into parent_from_child."""
    translation = np.asarray(parent_translation, dtype=np.float64).reshape(3) + rotate(
        parent_rotation, child_translation
    )
    return translation, normalize(multiply(parent_rotation, child_rotation))


def chain(*transforms):
    """Compose (translation, rotation) pairs, outermost parent first.

    ``chain(odom_from_base, base_from_camera, camera_from_marker)`` is the
    marker in the odometry frame. Spelling the whole path as one call is
    deliberate: composing it in pieces is how a link gets dropped, and a
    dropped link does not fail, it just reports the wrong place.
    """
    if not transforms:
        raise ValueError("At least one transform is required")
    translation, rotation = transforms[0]
    for next_translation, next_rotation in transforms[1:]:
        translation, rotation = compose(
            translation, rotation, next_translation, next_rotation
        )
    return translation, rotation


def average_quaternion(quaternions) -> np.ndarray:
    """Markley's average: principal eigenvector of sum(q q^T).

    Sign-agnostic, so it is safe for samples that flip between q and -q.
    """
    stacked = np.asarray(quaternions, dtype=np.float64).reshape(-1, 4)
    if len(stacked) == 0:
        raise ValueError("At least one quaternion is required")
    lengths = np.linalg.norm(stacked, axis=1)
    if np.any(lengths < 1e-12):
        raise ValueError("Cannot average a zero quaternion")
    stacked = stacked / lengths[:, None]
    accumulator = stacked.T @ stacked
    _, vectors = np.linalg.eigh(accumulator)
    average = vectors[:, -1]
    # eigh returns an arbitrary sign; align with the first sample so the
    # result stays close to the input instead of flipping hemispheres.
    if np.dot(average, stacked[0]) < 0.0:
        average = -average
    return normalize(average)


def angle_between(left, right) -> float:
    """Smallest rotation angle in radians between two orientations."""
    dot = abs(float(np.dot(normalize(left), normalize(right))))
    return float(2.0 * np.arccos(np.clip(dot, -1.0, 1.0)))
