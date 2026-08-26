import math

import numpy as np
import pytest

from uav_aruco import geometry


def rotation_z(degrees):
    angle = math.radians(degrees)
    return np.array([0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2)])


def test_rotate_matches_the_matrix_form():
    quaternion = rotation_z(90.0)
    vector = np.array([1.0, 0.0, 0.0])
    assert np.allclose(geometry.rotate(quaternion, vector), [0.0, 1.0, 0.0], atol=1e-9)
    assert np.allclose(
        geometry.matrix_from_quaternion(quaternion) @ vector,
        geometry.rotate(quaternion, vector),
    )


def test_multiply_applies_the_right_operand_first():
    combined = geometry.multiply(rotation_z(30.0), rotation_z(60.0))
    assert geometry.angle_between(combined, rotation_z(90.0)) < 1e-9


def test_matrix_quaternion_round_trip_across_all_branches():
    # Each of Shepperd's four branches must be exercised, so cover rotations
    # whose trace and diagonal put them in different quadrants.
    for axis in np.eye(3):
        for degrees in (0.0, 45.0, 120.0, 179.0, 250.0):
            angle = math.radians(degrees)
            quaternion = np.concatenate(
                [axis * math.sin(angle / 2), [math.cos(angle / 2)]]
            )
            matrix = geometry.matrix_from_quaternion(quaternion)
            recovered = geometry.quaternion_from_matrix(matrix)
            assert geometry.angle_between(recovered, quaternion) < 1e-6
            assert np.allclose(geometry.matrix_from_quaternion(recovered), matrix, atol=1e-9)


def test_compose_chains_translation_and_rotation():
    # A marker 2 m in front of a camera that sits at x=5 rotated 90 deg about z.
    position, orientation = geometry.compose(
        [5.0, 0.0, 0.0], rotation_z(90.0), [2.0, 0.0, 0.0], rotation_z(0.0)
    )
    assert np.allclose(position, [5.0, 2.0, 0.0], atol=1e-9)
    assert geometry.angle_between(orientation, rotation_z(90.0)) < 1e-9


def test_compose_is_associative_with_matrix_composition():
    parent_t, parent_q = np.array([1.0, -2.0, 0.5]), rotation_z(37.0)
    child_t, child_q = np.array([0.3, 0.4, -1.0]), rotation_z(-12.0)
    position, orientation = geometry.compose(parent_t, parent_q, child_t, child_q)
    expected = geometry.matrix_from_quaternion(parent_q) @ child_t + parent_t
    assert np.allclose(position, expected, atol=1e-9)
    assert geometry.angle_between(orientation, rotation_z(25.0)) < 1e-9


def test_average_of_identical_quaternions_is_that_quaternion():
    quaternion = rotation_z(42.0)
    average = geometry.average_quaternion([quaternion] * 7)
    assert geometry.angle_between(average, quaternion) < 1e-9


def test_average_ignores_quaternion_sign():
    quaternion = rotation_z(42.0)
    average = geometry.average_quaternion([quaternion, -quaternion, quaternion])
    assert geometry.angle_between(average, quaternion) < 1e-9
    # The returned sign follows the first sample rather than flipping.
    assert np.dot(average, quaternion) > 0.0


def test_average_lands_between_two_rotations():
    average = geometry.average_quaternion([rotation_z(0.0), rotation_z(90.0)])
    assert geometry.angle_between(average, rotation_z(45.0)) < 1e-9


def test_angle_between_is_symmetric_and_bounded():
    left, right = rotation_z(10.0), rotation_z(200.0)
    assert geometry.angle_between(left, right) == pytest.approx(
        geometry.angle_between(right, left)
    )
    assert 0.0 <= geometry.angle_between(left, right) <= math.pi + 1e-9


def test_zero_quaternion_is_rejected():
    with pytest.raises(ValueError):
        geometry.normalize([0.0, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError):
        geometry.average_quaternion([[0.0, 0.0, 0.0, 0.0]])
    with pytest.raises(ValueError):
        geometry.average_quaternion([])


def test_chain_of_one_is_that_transform():
    translation, rotation = geometry.chain(
        (np.array([1.0, 2.0, 3.0]), np.array([0.0, 0.0, 0.0, 1.0]))
    )
    assert translation == pytest.approx([1.0, 2.0, 3.0])
    assert rotation == pytest.approx([0.0, 0.0, 0.0, 1.0])


def test_chain_matches_composing_the_same_links_by_hand():
    a = (np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, np.sin(0.4), np.cos(0.4)]))
    b = (np.array([0.0, 2.0, 0.0]), np.array([np.sin(0.3), 0.0, 0.0, np.cos(0.3)]))
    c = (np.array([0.0, 0.0, 3.0]), np.array([0.0, np.sin(0.2), 0.0, np.cos(0.2)]))
    by_hand = geometry.compose(*geometry.compose(a[0], a[1], b[0], b[1]), c[0], c[1])
    chained = geometry.chain(a, b, c)
    assert chained[0] == pytest.approx(by_hand[0])
    assert geometry.angle_between(chained[1], by_hand[1]) < 1e-12


def test_chain_needs_at_least_one_transform():
    with pytest.raises(ValueError):
        geometry.chain()
