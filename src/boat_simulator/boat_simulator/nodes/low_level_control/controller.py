"""Low level control logic for actuating the rudder and the sail."""

from math import atan2, copysign, cos, degrees, radians, sin
from typing import Optional, Tuple

import numpy as np

from boat_simulator.common.angle_conventions import Heading, RudderAngle, TrimTabAngle, clamp
from boat_simulator.common.constants import RUDDER_MAX_ANGLE_RANGE, SAIL_MAX_ANGLE_RANGE
from boat_simulator.common.utils import bound_to_180


class ActuatorController:
    """Base class for rate-limited rudder and sail actuation mechanisms.

    Attributes:
        `current_control_ang` (float): Current control mechanism angle in degrees.
        `time_step` (float): Time taken per iteration given in seconds.
        `control_speed` (float): Speed of control angle change in degrees / second.
        `max_angle_range` (Tuple): Max control angle range in degrees, (min, max).
    """

    def __init__(
        self,
        current_control_ang: float,
        time_step: float,
        control_speed: float,
        max_angle_range: Tuple[float, float],
    ):
        """Initializes the class attributes.

        Args:
            `current_control_ang` (float): Current control mechanism angle in degrees.
            `time_step` (float): Time per iteration given in seconds.
            `control_speed` (float): Speed of control angle change in degrees / second.
            `max_angle_range` (Tuple): Max control angle range in degrees, (min, max).
        """
        self.current_control_ang = float(current_control_ang)
        self.time_step = float(time_step)
        self.control_speed = float(control_speed)
        self.max_angle_range = max_angle_range
        self.running_error = 0.0

    def update_state(self) -> bool:
        """Advances the actuator position by at most ``control_speed * time_step`` toward the
        current target angle, clamped to ``max_angle_range``.

        Returns:
            True if the target control angle (or saturation limit) has been reached, else False.
        """
        if np.isclose(self.running_error, 0.0, atol=1e-2):
            self.running_error = 0.0
            self.current_control_ang = clamp(
                self.current_control_ang, self.max_angle_range[0], self.max_angle_range[1]
            )
            return True

        max_step = abs(self.control_speed * self.time_step)
        change = copysign(max_step, self.running_error)

        if abs(self.running_error) > max_step:
            next_control = clamp(
                self.current_control_ang + change,
                self.max_angle_range[0],
                self.max_angle_range[1],
            )
            self.running_error -= change
            is_target_reached = False
        else:
            next_control = clamp(
                self.current_control_ang + self.running_error,
                self.max_angle_range[0],
                self.max_angle_range[1],
            )
            self.running_error = 0.0
            is_target_reached = True

        self.current_control_ang = next_control
        return is_target_reached

    @property
    def is_target_reached(self) -> bool:
        return bool(np.isclose(self.running_error, 0.0, atol=1e-2))


class RudderController(ActuatorController):
    """Discrete-time PID heading controller with rate-limited rudder actuation.

    Implements the Polaris Low-Level Control Design Specification:
      - Wrapped shortest-way heading error ``e_k = wrap_to_pi(psi_d - psi_k)``
      - Proportional term ``P_k = kp * e_k``
      - Integral term ``I_k`` with conditional-integration anti-windup and clamping so the
        integrator never blows up while the rudder is saturated at ``max_angle_range``
      - Derivative on measurement ``D_k = -kd * wrap_to_pi(psi_k - psi_{k-1}) / dt`` with a
        first-order low-pass filter to prevent derivative kick on setpoint steps and attenuate
        heading-sensor noise
      - Output saturation to ``max_angle_range`` (default ±30°) and slew-rate limiting via
        :meth:`update_state`
    """

    def __init__(
        self,
        current_heading: float,
        desired_heading: float,
        current_control_ang: float,
        time_step: float,
        kp: float,
        cp: float = 0.0,
        control_speed: float = 30.0,
        max_angle_range: Tuple[float, float] = RUDDER_MAX_ANGLE_RANGE,
        ki: float = 0.0,
        kd: float = 0.0,
        derivative_filter_tau: float = 0.1,
    ):
        """Initializes the PID rudder heading controller.

        Args:
            `current_heading` (float): Current boat NED compass heading in degrees
                (0° North, increasing CW).
            `desired_heading` (float): Target boat NED compass heading in degrees
                (0° North, increasing CW).
            `current_control_ang` (float): Current rudder angle in degrees.
            `time_step` (float): Control loop period ``dt`` in seconds.
            `kp` (float): Proportional gain (rad rudder per rad heading error).
            `cp` (float): Optional nonlinear proportional attenuation denominator parameter
                (default 0.0 for standard linear PID).
            `control_speed` (float): Rudder slew rate in degrees per second.
            `max_angle_range` (Tuple): Rudder limits in degrees, ``(min, max)``.
            `ki` (float): Integral gain (rad rudder per rad·s heading error).
            `kd` (float): Derivative gain (rad rudder per rad/s yaw rate).
            `derivative_filter_tau` (float): First-order low-pass filter time constant (seconds)
                for the derivative-on-measurement term. Set to 0.0 to disable filtering.
        """
        super().__init__(
            clamp(current_control_ang, max_angle_range[0], max_angle_range[1]),
            time_step,
            control_speed,
            max_angle_range,
        )

        self.current_heading = bound_to_180(current_heading, isDegrees=True)
        self.desired_heading = bound_to_180(desired_heading, isDegrees=True)
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.cp = float(cp)
        self.derivative_filter_tau = max(0.0, float(derivative_filter_tau))

        self._integral_rad: float = 0.0
        self._prev_heading_rad: Optional[float] = None
        self._filtered_derivative_rad: float = 0.0
        self.setpoint: float = 0.0  # Target rudder angle in degrees

        # Compute initial proportional setpoint without advancing integrator or derivative.
        self._compute_setpoint(advance_state=False)
        self._prev_heading_rad = radians(self.current_heading)

    def reset_pid(self) -> None:
        """Resets internal PID integrator and derivative-filter state."""
        self._integral_rad = 0.0
        self._prev_heading_rad = None
        self._filtered_derivative_rad = 0.0

    def reset_setpoint(self, new_desired_heading: float, new_current_heading: float) -> float:
        """Updates desired and current heading (degrees), recalculating the PID rudder setpoint
        and running error.

        Args:
            `new_desired_heading` (float): New desired heading in degrees.
            `new_current_heading` (float): New current heading in degrees.

        Returns:
            float: Recomputed rudder setpoint in degrees.
        """
        self.desired_heading = bound_to_180(new_desired_heading, isDegrees=True)
        self.current_heading = bound_to_180(new_current_heading, isDegrees=True)
        return self._compute_setpoint(advance_state=True)

    def step(self, current_heading_deg: float, desired_heading_deg: float) -> float:
        """Executes one closed-loop control tick: recalculates the PID rudder setpoint from the
        latest heading measurement and slews the rudder toward it by one ``time_step``.

        Args:
            `current_heading_deg` (float): Measured NED boat heading in degrees.
            `desired_heading_deg` (float): Desired NED boat heading in degrees.

        Returns:
            float: Updated physical rudder angle in degrees.
        """
        self.reset_setpoint(desired_heading_deg, current_heading_deg)
        self.update_state()
        return self.current_control_ang

    def _compute_error(self) -> float:
        """Computes the shortest-way heading error ``desired - current`` wrapped to ``(-pi, pi]``
        radians (0 North, positive CW).
        """
        desired_rad = radians(self.desired_heading)
        current_rad = radians(self.current_heading)
        return atan2(sin(desired_rad - current_rad), cos(desired_rad - current_rad))

    def _compute_setpoint(self, advance_state: bool = True) -> float:
        """Evaluates the discrete PID control law and updates ``self.setpoint`` and
        ``self.running_error`` (degrees).

        Args:
            `advance_state` (bool): When True, integrates error (with anti-windup) and updates
                the derivative-on-measurement state.

        Returns:
            float: Clamped rudder setpoint in degrees.
        """
        heading_error_rad = self._compute_error()
        current_rad = radians(self.current_heading)
        min_rad = radians(self.max_angle_range[0])
        max_rad = radians(self.max_angle_range[1])

        # Proportional term (reduces to standard kp * e when cp == 0).
        p_term = (self.kp * heading_error_rad) / (1.0 + self.cp * abs(heading_error_rad))

        # Derivative on measurement (wrapped so crossing ±180° never causes a spike).
        if advance_state and self._prev_heading_rad is not None and self.time_step > 0.0:
            delta_heading = atan2(
                sin(current_rad - self._prev_heading_rad),
                cos(current_rad - self._prev_heading_rad),
            )
            raw_d = -self.kd * (delta_heading / self.time_step)
            if self.derivative_filter_tau > 0.0:
                alpha = self.time_step / (self.derivative_filter_tau + self.time_step)
                self._filtered_derivative_rad = (
                    alpha * raw_d + (1.0 - alpha) * self._filtered_derivative_rad
                )
            else:
                self._filtered_derivative_rad = raw_d
        d_term = self._filtered_derivative_rad if advance_state else 0.0

        # Integral term with conditional-integration anti-windup and clamping.
        if self.ki != 0.0:
            if advance_state and self.time_step > 0.0:
                candidate_integral = self._integral_rad + heading_error_rad * self.time_step
                unsat_raw = p_term + self.ki * candidate_integral + d_term
                saturating_high = unsat_raw > max_rad and heading_error_rad > 0.0
                saturating_low = unsat_raw < min_rad and heading_error_rad < 0.0
                if not (saturating_high or saturating_low):
                    max_int = abs(max_rad / self.ki)
                    self._integral_rad = clamp(candidate_integral, -max_int, max_int)
            i_term = self.ki * self._integral_rad
        else:
            i_term = 0.0

        if advance_state:
            self._prev_heading_rad = current_rad

        rudder_setpoint_rad = clamp(p_term + i_term + d_term, min_rad, max_rad)
        rudder_setpoint_deg = degrees(rudder_setpoint_rad)

        self.setpoint = rudder_setpoint_deg
        self.running_error = rudder_setpoint_deg - self.current_control_ang
        return rudder_setpoint_deg

    def _change_desired_heading(self, changed_desired_heading: float) -> None:
        """Changes desired heading to a new angle. Used for testing purposes."""
        self.desired_heading = bound_to_180(changed_desired_heading, isDegrees=True)

    @property
    def heading_error_deg(self) -> float:
        """Shortest-way heading error ``desired - current`` in degrees, in ``(-180, 180]``."""
        return degrees(self._compute_error())

    @property
    def integral_term_rad(self) -> float:
        """Current accumulated integral state (rad·s), exposed for diagnostics/testing."""
        return self._integral_rad

    @property
    def current_heading_angle(self) -> Heading:
        """Current NED compass heading as a unit-checked :class:`Heading`."""
        return Heading.from_degrees(self.current_heading)

    @property
    def desired_heading_angle(self) -> Heading:
        """Desired NED compass heading as a unit-checked :class:`Heading`."""
        return Heading.from_degrees(self.desired_heading)

    @property
    def rudder_setpoint(self) -> RudderAngle:
        """Target rudder angle as a range-checked :class:`RudderAngle` (±30°)."""
        return RudderAngle.from_degrees(self.setpoint)

    @property
    def current_rudder_angle(self) -> RudderAngle:
        """Current rudder angle as a range-checked :class:`RudderAngle` (±30°)."""
        return RudderAngle.from_degrees(self.current_control_ang)


class SailController(ActuatorController):
    """Rate-limited trim-tab actuator controller."""

    def __init__(
        self,
        target_angle: float,
        current_control_ang: float,
        time_step: float,
        control_speed: float,
        max_angle_range: Tuple[float, float] = SAIL_MAX_ANGLE_RANGE,
    ):
        """Initializes the sail trim-tab actuator controller.

        Args:
            `target_angle` (float): Target angle for the trim tab in degrees.
            `current_control_ang` (float): Current control mechanism angle in degrees.
            `time_step` (float): Time per iteration given in seconds.
            `control_speed` (float): Speed at which the controller turns in degrees / second.
            `max_angle_range` (Tuple): Trim tab angle range in degrees, ``(min, max)``.
        """
        super().__init__(
            current_control_ang,
            time_step,
            control_speed,
            max_angle_range,
        )
        self.target_angle = float(target_angle)
        self.reset_setpoint(self.target_angle)

    def reset_setpoint(self, new_target: float) -> None:
        """Resets a new desired trim tab angle and updates the running_error.

        Args:
            `new_target` (float): New desired sail trim-tab angle in degrees.
        """
        self.target_angle = float(new_target)
        self._compute_error()

    def _compute_error(self) -> float:
        """Computes the remaining angular error between target and current trim tab angle
        in degrees.
        """
        self.running_error = self.target_angle - self.current_control_ang
        return self.running_error

    @property
    def trim_tab_setpoint(self) -> TrimTabAngle:
        """Target trim-tab angle as a range-checked :class:`TrimTabAngle` (±40°)."""
        return TrimTabAngle.from_degrees(
            clamp(self.target_angle, self.max_angle_range[0], self.max_angle_range[1])
        )

    @property
    def current_trim_tab_angle(self) -> TrimTabAngle:
        """Current trim-tab angle as a range-checked :class:`TrimTabAngle` (±40°)."""
        return TrimTabAngle.from_degrees(
            clamp(self.current_control_ang, self.max_angle_range[0], self.max_angle_range[1])
        )
