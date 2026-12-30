"""Test the functions in boat_simulator/common/utils.py"""

import math

import numpy as np
import pytest

from boat_simulator.common import utils


@pytest.mark.parametrize(
    "test_input, expected_output",
    [
        (math.pi, 180),
        (math.pi / 2, 90),
        (math.pi / 4, 45),
        (0, 0),
        (math.pi / 12, 180 / 12),
        (-math.pi / 4.5, -180 / 4.5),
    ],
)
def test_rad_to_degrees(test_input, expected_output):
    actual_output = utils.rad_to_degrees(test_input)
    assert math.isclose(actual_output, expected_output)


@pytest.mark.parametrize(
    "test_input, expected_output",
    [
        (180, math.pi),
        (90, math.pi / 2),
        (45, math.pi / 4),
        (0, 0),
        (180 / 12, math.pi / 12),
        (-180 / 4.5, -math.pi / 4.5),
    ],
)
def test_degrees_to_rad(test_input, expected_output):
    actual_output = utils.degrees_to_rad(test_input)
    assert math.isclose(actual_output, expected_output)


def test_ned_to_body_rotation_matrix_identity() -> None:
    actual = utils.ned_to_body_rotation_matrix(0.0, 0.0, 0.0)
    np.testing.assert_allclose(actual, np.eye(3), atol=1e-15)


def test_ned_to_body_rotation_matrix_yaw() -> None:
    actual = utils.ned_to_body_rotation_matrix(0.0, 0.0, math.pi / 2)
    expected = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    np.testing.assert_allclose(actual, expected, atol=1e-15)


@pytest.mark.parametrize(
    ("angles", "expected"),
    [
        (
            (math.pi / 2, 0.0, 0.0),
            np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]),
        ),
        (
            (0.0, math.pi / 2, 0.0),
            np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]),
        ),
    ],
)
def test_ned_to_body_rotation_matrix_roll_and_pitch(angles, expected) -> None:
    actual = utils.ned_to_body_rotation_matrix(*angles)
    np.testing.assert_allclose(actual, expected, atol=1e-15)


def test_ned_to_body_rotation_matrix_is_orthonormal() -> None:
    actual = utils.ned_to_body_rotation_matrix(0.3, -0.2, 1.1)
    np.testing.assert_allclose(actual @ actual.T, np.eye(3), atol=1e-15)
    assert np.linalg.det(actual) == pytest.approx(1.0)


@pytest.mark.parametrize("angle", [math.inf, -math.inf, math.nan])
def test_ned_to_body_rotation_matrix_rejects_nonfinite_angles(angle: float) -> None:
    with pytest.raises(ValueError, match="finite"):
        utils.ned_to_body_rotation_matrix(angle, 0.0, 0.0)


def test_body_to_ned_rotation_matrix_yaw() -> None:
    actual = utils.body_to_ned_rotation_matrix(0.0, 0.0, math.pi / 2)
    expected = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    np.testing.assert_allclose(actual, expected, atol=1e-15)


def test_body_to_ned_and_ned_to_body_are_inverses() -> None:
    angles = (0.3, -0.2, 1.1)
    body_to_ned = utils.body_to_ned_rotation_matrix(*angles)
    ned_to_body = utils.ned_to_body_rotation_matrix(*angles)

    np.testing.assert_allclose(body_to_ned @ ned_to_body, np.eye(3), atol=1e-15)
    np.testing.assert_allclose(body_to_ned.T, ned_to_body, atol=1e-15)


@pytest.mark.parametrize(
    "angle, isDegrees, expected_output",
    [
        # Degree tests
        (0, True, 0),
        (270, True, -90),
        (-450, True, -90),
        (360, True, 0),
        (
            np.array([540, -540, 899, -899, 5, -30]),
            True,
            np.array([-180, -180, 179, -179, 5, -30]),
        ),
        # Radian tests
        (0, False, 0),
        (2 * math.pi, False, 0),
        (3 / 2 * math.pi, False, -0.5 * math.pi),
        (-2.5 * math.pi, False, -0.5 * math.pi),
        (np.array([3 * math.pi, -3 * math.pi]), False, np.array([-math.pi, -math.pi])),
        (
            np.array([4.44 * math.pi, -5.68 * math.pi]),
            False,
            np.array([0.44 * math.pi, 0.32 * math.pi]),
        ),
        (
            np.array([1 / 36 * math.pi, -0.334 * math.pi]),
            False,
            np.array([1 / 36 * math.pi, -0.334 * math.pi]),
        ),
    ],
)
def test_bound_to_180(angle, isDegrees, expected_output):
    actual_output = utils.bound_to_180(angle, isDegrees)
    assert np.isclose(actual_output, expected_output).all()


@pytest.mark.parametrize(
    "angle, isDegrees, expected_output",
    [
        # Degree tests
        (0, True, 0),
        (360, True, 0),
        (-270, True, 90),
        (750.2, True, 30.2),
        (
            np.array([754.4, -540, 899, 719.99, 5, -30.74]),
            True,
            np.array([34.4, 180, 179, 359.99, 5, 329.26]),
        ),
        # Radian tests
        (0, False, 0),
        (2 * math.pi, False, 0),
        (1.5 * math.pi, False, 1.5 * math.pi),
        (-2.5 * math.pi, False, 1.5 * math.pi),
        (np.array([3 * math.pi, -3 * math.pi]), False, np.array([math.pi, math.pi])),
        (
            np.array([4.44 * math.pi, -5.68 * math.pi]),
            False,
            np.array([0.44 * math.pi, 0.32 * math.pi]),
        ),
        (
            np.array([1 / 36 * math.pi, -0.334 * math.pi]),
            False,
            np.array([1 / 36 * math.pi, 1.666 * math.pi]),
        ),
    ],
)
def test_bound_to_360(angle, isDegrees, expected_output):
    actual_output = utils.bound_to_360(angle, isDegrees)
    assert np.isclose(actual_output, expected_output).all()


@pytest.mark.parametrize(
    ("heading_rad", "expected_deg"),
    [
        (0.0, 0.0),
        (math.pi / 2, 90.0),
        (-math.pi / 2, -90.0),
        (-math.pi, 180.0),
        (math.pi, 180.0),
    ],
)
def test_ned_heading_rad_to_helper_heading_deg(heading_rad: float, expected_deg: float) -> None:
    deg = utils.ned_heading_rad_to_helper_heading_deg(heading_rad)
    assert -180.0 < deg <= 180.0
    assert deg == pytest.approx(expected_deg)


@pytest.mark.parametrize(
    ("u_aw", "v_aw", "expected_dir_deg"),
    [
        (-5.0, 0.0, 0.0),  # bow -> stern (headwind)
        (5.0, 0.0, 180.0),  # stern -> bow (dead downwind)
        (0.0, -5.0, 90.0),  # starboard -> port (starboard beam wind)
        (0.0, 5.0, -90.0),  # port -> starboard (port beam wind)
    ],
)
def test_apparent_wind_body_to_sensor_direction_round_trip(
    u_aw: float, v_aw: float, expected_dir_deg: float
) -> None:
    direction_deg = utils.apparent_wind_body_to_sensor_direction_deg(u_aw, v_aw)
    assert -180.0 < direction_deg <= 180.0
    assert direction_deg == pytest.approx(expected_dir_deg)

    theta_back = utils.sensor_direction_deg_to_apparent_wind_angle_rad(direction_deg)
    expected_theta = math.atan2(v_aw, u_aw)
    # Compare unit vectors so -pi and +pi match cleanly
    assert math.cos(theta_back) == pytest.approx(math.cos(expected_theta), abs=1e-9)
    assert math.sin(theta_back) == pytest.approx(math.sin(expected_theta), abs=1e-9)
