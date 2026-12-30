"""This module provides functionality for computing the lift and drag forces acting on a medium."""

import math
from typing import Optional, Tuple

import numpy as np
from numpy.typing import NDArray
from rclpy.logging import get_logger

from boat_simulator.common.angle_conventions import wrap_to_pi
from boat_simulator.common.constants import (
    AIR_DENSITY,
    AIR_KINEMATIC_VISCOSITY,
    BM_METACENTRIC_RADIUS,
    BOAT_PROPERTIES,
    DECK_EDGE_IMMERSION_ANGLE_RAD,
    DISPLACED_VOLUME,
    EARTH_GRAVITY,
    HULL_CE_REL_TO_CG,
    HULL_LINEAR_DRAG,
    KEEL_CE_REL_TO_CG,
    KEEL_CHORD,
    MAST_PIVOT_CHORD_FRACTION,
    METACENTRIC_HEIGHT,
    RUDDER_CE_REL_TO_CG,
    RUDDER_CHORD,
    SAIL_CE_REL_TO_CG,
    TAB_CHORD,
    WATER_DENSITY,
    WATER_KINEMATIC_VISCOSITY,
    WING_SAIL_CHORD,
    WINGSAIL_TO_TRIM_TAB_BOOM_LENGTH,
)
from boat_simulator.common.conventions import (
    Body,
    Force,
    Velocity,
)
from boat_simulator.common.hydrostatics import restoring_roll_moment
from boat_simulator.common.types import CoeffGrid, Vec2, Vec4
from boat_simulator.common.utils import bound_to_180

_logger = get_logger(__name__)

# Lower bound on |cos(roll)| in hull_force's sway-flow division. cos(roll) -> 0 as the
# boat heels toward 90°, where the 4-DOF hull model is no longer valid; without a floor
# the division produces an enormous force that overflows the integrator. 0.1 ~= 84° heel.
MIN_HULL_COS_ROLL = 0.1


class MediumForceComputation:
    """This class calculates the lift and drag forces experienced by a medium when subjected to
    fluid flow.

    The lift/drag coefficients depend on both the angle of attack and the Reynolds number
    ``Re = flow_speed * chord / kinematic_viscosity``, which is computed from the flow speed at
    lookup time so a foil's polar shifts realistically with speed.

    Attributes:
        `lift_coefficients` (CoeffGrid): Lift coefficient as a function of angle of attack
            (degrees) and Reynolds number.
        `drag_coefficients` (CoeffGrid): Drag coefficient as a function of angle of attack
            (degrees) and Reynolds number.
        `areas` (float): A 2D area of the aero/hydrofoil.
        `fluid_density` (float): The density of the fluid acting on the medium, in
            kilograms per cubic meter.
        `chord` (float): The foil's mean chord length, in meters, used to compute the Reynolds
            number.
        `kinematic_viscosity` (float): The kinematic viscosity of the fluid, in square meters per
            second, used to compute the Reynolds number.
    """

    def __init__(
        self,
        lift_coefficients: CoeffGrid,
        drag_coefficients: CoeffGrid,
        areas: float,
        fluid_density: float,
        chord: float,
        kinematic_viscosity: float,
    ):
        self.__lift_coefficients = lift_coefficients
        self.__drag_coefficients = drag_coefficients
        self.__areas = areas
        self.__fluid_density = fluid_density
        self.__chord = chord
        self.__kinematic_viscosity = kinematic_viscosity

    def calculate_attack_angle(
        self, apparent_velocity: Vec2[Velocity, Body], orientation: float
    ) -> float:
        """Calculates the angle of attack formed between the orientation angle of the medium
        and the direction of the apparent velocity, bounded between -180 and 180 degrees.

        Args:
            apparent_velocity (Vec2[Velocity, Body]): The apparent relative velocity between the
                fluid and the medium, in meters per second.
            orientation (float): The orientation angle of the medium in degrees.

        Returns:
            float: The angle of attack formed between the orientation angle of the medium and
                the direction of the apparent velocity, expressed in degrees
                and bounded between -180 and 180 degrees.
        """
        velocity = apparent_velocity.data
        # Check if the apparent velocity is [0, 0]
        if np.all(velocity == 0):
            # Directly return the normalized orientation as the angle of attack
            angle_of_attack = bound_to_180(angle=orientation, isDegrees=True)
            _logger.debug(
                f"calculate_attack_angle: zero velocity, returning orientation={orientation:.2f} "
                + f"as aoa={angle_of_attack:.2f}",
            )
            return angle_of_attack

        # Calculate the angle in degrees of the apparent velocity
        angle_of_attack_raw = np.rad2deg(np.arctan2(velocity[1], velocity[0]))

        # Adjust orientation to be in the range of [-180, 180)
        orientation = bound_to_180(angle=orientation, isDegrees=True)

        # Calculate the raw angle of attack by subtracting the orientation from the velocity angle
        angle_of_attack = angle_of_attack_raw - orientation

        # Normalize the angle of attack to [-180, 180) range
        angle_of_attack = bound_to_180(angle=angle_of_attack, isDegrees=True)

        _logger.debug(
            f"calculate_attack_angle: vel={velocity} orientation={orientation:.2f} "
            + f"raw={angle_of_attack_raw:.2f} aoa={angle_of_attack:.2f}"
        )
        return angle_of_attack

    def compute(
        self, apparent_velocity: Vec2[Velocity, Body], orientation_deg: float
    ) -> Tuple[float, float, float]:
        """Computes the lift and drag forces experienced by a medium immersed in a fluid as well as
            the angle of attack to get them.

        Args:
            apparent_velocity (Vec2[Velocity, Body]): The apparent relative velocity between the
                fluid and the medium, in meters per second.
            orientation (float): The orientation angle of the medium in degrees, where 0 degrees
                corresponds to the positive x-axis, and angles increase counterclockwise.

        Returns:
            Tuple[float, float, float]: A tuple containing the lift force and drag
                force experienced by the medium, in Newtons, and the angle of
                attack.
        """

        attack_angle_deg = self.calculate_attack_angle(apparent_velocity, orientation_deg)
        velocity = apparent_velocity.data
        velocity_magnitude = float(np.linalg.norm(velocity))

        # With no relative flow there is no lift or drag (force ∝ |v|²).
        # Returning early also avoids the division by velocity_magnitude below, which
        # would otherwise produce NaN/Inf forces that propagate irreversibly through the
        # kinematics and blow up the simulation.
        if velocity_magnitude == 0:
            _logger.debug("compute: zero apparent velocity, returning zero lift/drag force")
            return 0.0, 0.0, attack_angle_deg

        lift_coefficient, drag_coefficient, area = self.interpolate(
            attack_angle_deg, velocity_magnitude
        )

        # Calculate the lift and drag forces
        lift_n = 0.5 * self.__fluid_density * lift_coefficient * area * velocity_magnitude**2
        drag_n = 0.5 * self.__fluid_density * drag_coefficient * area * velocity_magnitude**2

        _logger.debug(
            f"compute: apparent_vel={velocity} m/s orientation={orientation_deg:6.2f}° "
            f"aoa={attack_angle_deg:6.2f}° "
            f"C_l={lift_coefficient:6.3f} C_d={drag_coefficient:6.3f} "
            f"area={area:.3f} m² |v|={velocity_magnitude:6.2f} m/s "
            f"L={lift_n} N "
            f"D={drag_n} N"
        )
        return lift_n, drag_n, attack_angle_deg

    def interpolate(self, attack_angle: float, flow_speed: float) -> Tuple[float, float, float]:
        """Estimate the lift coefficient, drag coefficient, and area acting on the medium.

        The coefficients are interpolated over the angle of attack and the Reynolds number
        ``Re = flow_speed * chord / kinematic_viscosity``, so a foil's polar shifts with the flow
        speed.

            Args:
                attack_angle (float): The angle of attack formed between the orientation angle of
                    the medium and the direction of the apparent velocity, in degrees.
                flow_speed (float): The magnitude of the apparent relative velocity between the
                    fluid and the medium, in meters per second, used to compute the Reynolds
                    number.

            Returns:
                Tuple[float, float, float]: A tuple of (lift_coefficient, drag_coefficient,
                    area). Both coefficients are unitless; area is in meters squared.
        """

        reynolds = flow_speed * self.__chord / self.__kinematic_viscosity

        # The foils are symmetric, so the lookup grids only store the positive AoA branch
        abs_attack_angle = abs(attack_angle)
        lift_sign = float(np.sign(attack_angle))

        if abs_attack_angle > self.__lift_coefficients.max_angle:
            lift_coefficient = 0.0
        else:
            lift_coefficient = lift_sign * self.__lift_coefficients.interpolate(
                abs_attack_angle, reynolds
            )

        if abs_attack_angle > self.__drag_coefficients.max_angle:
            drag_coefficient = 0.0
        else:
            drag_coefficient = self.__drag_coefficients.interpolate(abs_attack_angle, reynolds)

        # The foil area is modeled as constant (independent of angle of attack).
        area = self.__areas

        return lift_coefficient, drag_coefficient, area

    @property
    def lift_coefficients(self) -> CoeffGrid:
        return self.__lift_coefficients

    @property
    def drag_coefficients(self) -> CoeffGrid:
        return self.__drag_coefficients

    @property
    def areas(self) -> float:
        return self.__areas

    @property
    def fluid_density(self) -> float:
        return self.__fluid_density

    @property
    def chord(self) -> float:
        return self.__chord

    @property
    def kinematic_viscosity(self) -> float:
        return self.__kinematic_viscosity


class HydroStaticsForceComputation:
    """Computes the hydrostatic restoring roll moment using the righting-arm formulation.

    Delegates to :func:`boat_simulator.common.hydrostatics.restoring_roll_moment`:

        K_restore = -rho * g * V * GZ(phi)

    where ``GZ(phi)`` uses either an optional heeled-hydrostatics GZ table or the wall-sided
    formula ``(GM + 0.5 * BM * tan^2(phi)) * sin(phi)`` clamped at the deck-edge immersion angle.
    """

    def __init__(self, gz_table: Optional[NDArray[np.float64]] = None):
        self.__seawater_density = WATER_DENSITY
        self.__gravity = EARTH_GRAVITY
        self.__displaced_volume = DISPLACED_VOLUME
        self.__gm = METACENTRIC_HEIGHT
        self.__bm = BM_METACENTRIC_RADIUS
        self.__deck_edge_immersion_angle_rad = DECK_EDGE_IMMERSION_ANGLE_RAD
        self.__gz_table = gz_table

    def compute(self, roll_angle_rad: float) -> Vec4[Force, Body]:
        """Computes the hydrostatic restoring force/moment vector at the given roll angle.

        Args:
            roll_angle_rad (float): The boat's current roll angle, in radians.

        Returns:
            Vec4[Force, Body]: Generalized restoring force [0, 0, K_restore, 0].
        """
        k_restore = restoring_roll_moment(
            roll_angle_rad=roll_angle_rad,
            water_density=self.__seawater_density,
            gravity=self.__gravity,
            displaced_volume=self.__displaced_volume,
            gm_m=self.__gm,
            bm_m=self.__bm,
            deck_edge_immersion_angle_rad=self.__deck_edge_immersion_angle_rad,
            gz_table=self.__gz_table,
        )
        _logger.debug(
            f"HydroStatics.compute: roll={roll_angle_rad:.4f} rad K_restore={k_restore:.2f} N·m"
        )
        if abs(roll_angle_rad) > self.__deck_edge_immersion_angle_rad:
            _logger.warning(
                "HydroStatics.compute: roll angle exceeds deck-edge immersion angle "
                f"({math.degrees(self.__deck_edge_immersion_angle_rad):.1f} deg); "
                "clamping righting arm",
                throttle_duration_sec=1.0,
            )
        return Vec4.from_xypr(0.0, 0.0, k_restore, 0.0)


class AeroDynamicsForceComputation:
    """Computes the wingsail's generalized force and moment contribution.

    Attributes:
        wing (MediumForceComputation): The main wing's lift and drag force computation.
        tab (MediumForceComputation): The trim tab's lift and drag force computation.
        chord_m (float): The main wing's mean chord length, expressed in meters.
        mast_pivot_chord_m (float): x_mast, the chordwise position of the mast pivot,
            in meters.
        boom_length_m (float): ell_tab, the distance from the mast axis to the trim tab's
            aerodynamic center, in meters.
        (x_s, z_s) (Tuple[float, float]): The wing's center of effort
            relative to the boat's center of gravity, in meters.
        air_density (float): rho_a, the density of air, in kilograms per cubic meter.
    """

    def __init__(self):
        self.__wing = MediumForceComputation(
            BOAT_PROPERTIES.sail_lift_coeffs,
            BOAT_PROPERTIES.sail_drag_coeffs,
            BOAT_PROPERTIES.sail_areas,
            AIR_DENSITY,
            WING_SAIL_CHORD,
            AIR_KINEMATIC_VISCOSITY,
        )
        self.__tab = MediumForceComputation(
            BOAT_PROPERTIES.tab_lift_coeffs,
            BOAT_PROPERTIES.tab_drag_coeffs,
            BOAT_PROPERTIES.tab_areas,
            AIR_DENSITY,
            TAB_CHORD,
            AIR_KINEMATIC_VISCOSITY,
        )

        self.__chord_m = WING_SAIL_CHORD
        self.__mast_pivot_chord_m = MAST_PIVOT_CHORD_FRACTION * self.__chord_m
        self.__boom_length_m = WINGSAIL_TO_TRIM_TAB_BOOM_LENGTH
        self.__x_s, self.__z_s = SAIL_CE_REL_TO_CG
        self.__air_density = AIR_DENSITY

    def apparent_wind(
        self,
        boat_velocity: Vec4[Velocity, Body],
        true_wind_speed: float,
        true_wind_bearing_rad: float,
        heading_rad: float,
    ) -> Tuple[float, float]:
        """Computes the apparent wind speed and angle-off-the-bow at the sail.

        Args:
            boat_velocity (Vec4[Velocity, Body]): The boat's current generalized velocity,
                 in meters per second.
            true_wind_speed (float): V_w, the true wind speed generated by the Fluid
                Simulation, in meters per second.
            true_wind_bearing_rad (float): beta_w, the NED bearing of the wind's velocity
                vector (flow-toward convention: the direction the wind blows TOWARD),
                in radians.
            heading_rad (float): psi, the boat's current heading, in radians.

        Returns:
            Tuple[float, float]: A tuple of (V_aw, theta), the apparent wind speed in meters
                per second, and the apparent wind angle off the bow in radians.
        """
        # Apparent wind = air velocity minus boat velocity in the body frame (Conventions §2.4.1).
        # w_x, w_y rotate the flow-toward true wind vector from NED into FRD body coordinates.
        u, v = boat_velocity.x, boat_velocity.y
        gamma_w = true_wind_bearing_rad - heading_rad
        w_x = true_wind_speed * math.cos(gamma_w)
        w_y = true_wind_speed * math.sin(gamma_w)
        u_aw = w_x - u
        v_aw = w_y - v
        v_aw_mag = math.hypot(u_aw, v_aw)
        theta = math.atan2(v_aw, u_aw)
        return v_aw_mag, theta

    def net_pitching_moment(self, alpha_rad: float, v_aw: float, delta_tab_rad: float) -> float:
        """Evaluates the net aerodynamic pitching moment about the mast pivot M_net(alpha).

        Positive M_net corresponds to a restoring moment that tends to reduce alpha, so a
        stable equilibrium satisfies ``M_net(alpha) = 0`` with ``dM_net/dalpha > 0``.

        Args:
            alpha_rad (float): Wing angle of attack, in radians.
            v_aw (float): Apparent wind speed, in meters per second.
            delta_tab_rad (float): Trim tab deflection, in radians.

        Returns:
            float: The net pitching moment M_net(alpha), in newton meters.
        """
        if v_aw <= 0.0:
            return 0.0

        _logger.debug("Computing wing sail net pitching moment")
        lift_n, drag_n, _ = self.__wing.compute(
            Vec2.from_xy(v_aw * math.cos(alpha_rad), v_aw * math.sin(alpha_rad)),
            0.0,
        )
        x_cop = self.__chord_m * (0.195 + 0.305 * abs(math.sin(alpha_rad)))
        n_perp = lift_n * math.cos(alpha_rad) + drag_n * math.sin(alpha_rad)
        m_wing = n_perp * (x_cop - self.__mast_pivot_chord_m)

        alpha_tab_rad = wrap_to_pi(alpha_rad - delta_tab_rad)
        lift_coefficient, _, tab_area = self.__tab.interpolate(math.degrees(alpha_tab_rad), v_aw)
        l_tab = 0.5 * self.__air_density * v_aw**2 * tab_area * lift_coefficient
        m_tab = l_tab * self.__boom_length_m
        return m_wing + m_tab

    def solve_wing_angle(
        self, v_aw: float, delta_tab_rad: float, alpha_guess_rad: float = 0.0
    ) -> float:
        """Solves for the free-rotating wing's stable equilibrium angle of attack alpha(delta_tab).

        Scans ``[-pi/2, pi/2]`` for sign changes on the stable branch (where ``M_net`` crosses
        from negative to positive, i.e. restoring slope), picks the bracket closest to
        ``alpha_guess_rad`` (warm-start), and refines with bisection.

        Args:
            v_aw (float): The apparent wind speed, in meters per second (m/s).
            delta_tab_rad (float): The trim tab deflection, in radians.
            alpha_guess_rad (float): The previous timestep's solved wing angle, in radians.

        Returns:
            float: The solved wing angle of attack alpha, in radians.
        """
        if v_aw <= 1e-9:
            return 0.0

        # Fast path: check a small bracket around the warm-start guess first (covers 99%+ of
        # consecutive timesteps where alpha changes smoothly) on the stable branch.
        half_span = 0.15  # ~8.6 deg
        guess_lo = max(-0.5 * math.pi, alpha_guess_rad - half_span)
        guess_hi = min(0.5 * math.pi, alpha_guess_rad + half_span)
        f_guess_lo = self.net_pitching_moment(guess_lo, v_aw, delta_tab_rad)
        f_guess_hi = self.net_pitching_moment(guess_hi, v_aw, delta_tab_rad)
        if f_guess_lo <= 0.0 and f_guess_hi >= 0.0 and (f_guess_lo < 0.0 or f_guess_hi > 0.0):
            low, high, f_low = guess_lo, guess_hi, f_guess_lo
        else:
            # Fallback: full scan for stable-branch brackets (M_net crosses from <= 0 to > 0).
            grid = np.linspace(-0.5 * math.pi, 0.5 * math.pi, 37)
            vals = [self.net_pitching_moment(float(a), v_aw, delta_tab_rad) for a in grid]

            stable_brackets: list[Tuple[float, float, float, float]] = []
            any_brackets: list[Tuple[float, float, float, float]] = []
            for idx in range(len(grid) - 1):
                a_lo, a_hi = float(grid[idx]), float(grid[idx + 1])
                f_lo, f_hi = vals[idx], vals[idx + 1]
                if f_lo == 0.0:
                    if idx == 0 or vals[idx - 1] < 0.0 < f_hi:
                        return a_lo
                if f_lo <= 0.0 and f_hi >= 0.0 and (f_lo < 0.0 or f_hi > 0.0):
                    stable_brackets.append((a_lo, a_hi, f_lo, f_hi))
                elif f_lo * f_hi <= 0.0 and (f_lo != 0.0 or f_hi != 0.0):
                    any_brackets.append((a_lo, a_hi, f_lo, f_hi))

            candidates = stable_brackets if stable_brackets else any_brackets
            if not candidates:
                _logger.error(
                    "solve_wing_angle: no sign change on [-90, 90] deg bracket, "
                    "returning previous alpha unchanged"
                )
                return alpha_guess_rad

            # Warm-start: pick the bracket whose midpoint is closest to the previous alpha.
            low, high, f_low, _ = min(
                candidates, key=lambda b: abs(0.5 * (b[0] + b[1]) - alpha_guess_rad)
            )

        mid = 0.5 * (low + high)
        for _ in range(50):
            mid = 0.5 * (low + high)
            f_mid = self.net_pitching_moment(mid, v_aw, delta_tab_rad)
            if f_mid == 0.0 or abs(high - low) < 1e-6:
                break
            if f_low * f_mid <= 0.0:
                high = mid
            else:
                low, f_low = mid, f_mid
        return mid

    def compute(
        self,
        roll_rad: float,
        aw_vel_mps: float,
        aw_angle_rad: float,
        wing_angle_of_attack_rad: float,
    ) -> Vec4[Force, Body]:
        """Computes the wingsail's generalized force and moment vector in the body frame.

        Args:
            roll_rad (float): phi, the boat's current roll angle, in radians.
            aw_vel_mps (float): V_aw, the apparent wind speed at the sail, in meters per second.
            aw_angle_rad (float): theta, the apparent wind flow direction off the bow
                (``atan2(v_aw, u_aw)`` where ``theta = 0`` flows stern->bow), in radians.
            wing_angle_of_attack_rad (float): alpha, the free-rotating wing's equilibrium angle
                of attack relative to the apparent wind, in radians.

        Returns:
            Vec4[Force, Body]: Surge force, sway force, roll moment, and yaw moment
            in newtons for the first two and newton meters for the last two.
        """
        if aw_vel_mps <= 0.0:
            return Vec4.from_xypr(0.0, 0.0, 0.0, 0.0)

        _logger.debug("Computing wingsail force")
        # Evaluate the NACA 0018 polar at the wing's solved angle of attack alpha (NOT theta).
        lift_n, drag_n, _ = self.__wing.compute(
            Vec2.from_xy(
                aw_vel_mps * math.cos(wing_angle_of_attack_rad),
                aw_vel_mps * math.sin(wing_angle_of_attack_rad),
            ),
            0.0,
        )

        # Drag acts along the apparent airflow direction (cos theta, sin theta).
        # Lift acts perpendicular to the apparent airflow (-sin theta, cos theta):
        #   - Starboard beam wind (theta = -pi/2) with positive alpha -> +x forward thrust,
        #     -y portward (leeward) drag/side force, negative roll (heel to port).
        #   - Running dead downwind (theta = 0) -> +D forward thrust.
        #   - Dead into wind (theta = pi) -> -D aft drag.
        # Horizontal aero side force attenuates by cos(roll) on the heeled wing; K = -z_s * Y_s
        # with z_s < 0 (CE above CG in FRD z-down) heels the boat away from the wind.
        cos_roll = math.cos(roll_rad)
        x_s = -lift_n * math.sin(aw_angle_rad) + drag_n * math.cos(aw_angle_rad)
        f_y = lift_n * math.cos(aw_angle_rad) + drag_n * math.sin(aw_angle_rad)
        y_s = f_y * cos_roll
        k_s = -f_y * self.__z_s * cos_roll
        n_s = f_y * self.__x_s * cos_roll
        return Vec4.from_xypr(x_s, y_s, k_s, n_s)


class HydroDynamicsForceComputation:
    """Computes the hydrodynamic forces acting on the boat.

    Attributes:
        rudder (MediumForceComputation): The rudder's lift and drag force computation.
        keel (MediumForceComputation): The keel's lift and drag force computation.
        rudder_effort (Tuple[float, float]): (x_r, z_r), the rudder's center of effort relative to
            the boat's center of gravity, in meters.
        keel_effort (Tuple[float, float]): (x_k, z_k), the keel's center of effort relative to the
            boat's center of gravity, in meters.
        hull_effort (Tuple[float, float, float]): (x_h, y_h, z_h), the hull's center of effort
            relative to the boat's center of gravity, in meters.
        hull_r1 (float): The hull's quadratic drag coefficient.
        hull_r2 (float): The hull's linear drag coefficient.
        m_a (Mat4): The added mass matrix.
        d (Mat4): The linear damping matrix.
        water_density (float): The density of water, in kilograms per cubic meter.
    """

    def __init__(self):
        self.__rudder = MediumForceComputation(
            BOAT_PROPERTIES.rudder_lift_coeffs,
            BOAT_PROPERTIES.rudder_drag_coeffs,
            BOAT_PROPERTIES.rudder_areas,
            WATER_DENSITY,
            RUDDER_CHORD,
            WATER_KINEMATIC_VISCOSITY,
        )

        self.__keel = MediumForceComputation(
            BOAT_PROPERTIES.keel_lift_coeffs,
            BOAT_PROPERTIES.keel_drag_coeffs,
            BOAT_PROPERTIES.keel_areas,
            WATER_DENSITY,
            KEEL_CHORD,
            WATER_KINEMATIC_VISCOSITY,
        )
        self.__x_r, self.__z_r = RUDDER_CE_REL_TO_CG
        self.__x_k, self.__z_k = KEEL_CE_REL_TO_CG
        self.__x_h, self.__y_h, self.__z_h = HULL_CE_REL_TO_CG
        self.__hull_r1 = BOAT_PROPERTIES.hull_drag_factor
        self.__hull_r2 = HULL_LINEAR_DRAG
        self.__m_a = BOAT_PROPERTIES.M_A
        self.__d = BOAT_PROPERTIES.D

    def relative_velocity(
        self,
        nu: Vec4[Velocity, Body],
        current_speed: float,
        current_bearing_rad: float,
        heading_rad: float,
    ) -> Vec4[Velocity, Body]:
        """Computes v_r = nu - v_c, the boat's velocity relative to the water.

        Args:
            nu (Vec4[Velocity, Body]): the boat's generalized velocity [u, v, p, r].
            current_speed (float): V_c, ocean current speed, in meters per second.
            current_bearing_rad (float): beta_c, the NED bearing of the current's velocity
                vector (flow-toward convention: the direction the current flows TOWARD),
                in radians.
            heading_rad (float): psi, the boat's current heading in radians.

        Returns:
            Vec4[Velocity, Body]: v_r = [u_r, v_r, p, r], the relative water velocity.
        """
        # gamma_c is the current's flow direction in the body frame. Equivalent to van
        # Tonder's gamma_c = psi - beta_c - pi with u_c = -V_c*cos, but written directly
        # in the simulator's flow-toward bearing convention.
        gamma_c = current_bearing_rad - heading_rad
        u_c = current_speed * math.cos(gamma_c)
        v_c = current_speed * math.sin(gamma_c)
        return Vec4.from_xypr(nu.x - u_c, nu.y - v_c, nu.p, nu.r)

    def added_mass_coriolis_matrix(self, v_r: Vec4[Velocity, Body]) -> NDArray[np.float64]:
        """Builds C_A, the added-mass Coriolis-centripetal matrix, from M_A via Fossen's
        construction, so it is skew-symmetric by construction for any M_A.

        This deliberately deviates from van Tonder Eq. 17, which is not skew-symmetric
        (nonzero K_ṗ·p diagonal entry, unbalanced sway-yaw pair) and therefore injects
        energy into the system — the K_ṗ·p entry in particular drives roll unstable.
        A Coriolis matrix only redirects momentum; skew-symmetry (νᵀ·C_A·ν = 0) is what
        guarantees it does no work. Deriving C_A from Kirchhoff's equations (Fossen's
        standard form) with h = M_A·v_r the generalized added momentum gives::

            C_A(v_r) = ⎡  0    0   0  −h₁ ⎤
                       ⎢  0    0   0   h₀ ⎥
                       ⎢  0    0   0   0  ⎥
                       ⎣  h₁  −h₀  0   0  ⎦

        mirroring C_RB. The K_ṗ terms land in the pitch equation, which the 4-DOF model
        discards, so the roll row and column are zero.

        Args:
            v_r (Vec4[Velocity, Body]): relative-to-water velocity [u, v, p, r].

        Returns:
            NDArray[np.float64]: the 4x4 C_A(v_r) matrix.
        """
        h = self.__m_a.data @ v_r.data
        c_a = np.zeros((4, 4))
        c_a[0, 3] = -h[1]
        c_a[1, 3] = h[0]
        c_a[3, 0] = h[1]
        c_a[3, 1] = -h[0]
        return c_a

    def hull_force(self, v_r: Vec4[Velocity, Body], roll_rad: float) -> Vec4[Force, Body]:
        """Calculates hydrodynamic drag forces and moments on the hull.

        Drag always acts in the direction of the water flow relative to the hull (opposing the
        hull's velocity through the water), and moments follow ``r_h x F_h`` in FRD so hull drag
        is strictly dissipative (``tau_h · v_r <= 0`` for all velocities and roll angles).

        Args:
            v_r (Vec4[Velocity, Body]): relative water velocity.
            roll_rad (float): roll angle in radians.

        Returns:
            Vec4[Force, Body]: hull forces and moments [X, Y, K, N].
        """
        u, v, p, r = v_r.x, v_r.y, v_r.p, v_r.r

        cos_roll = math.cos(roll_rad)
        if abs(cos_roll) < MIN_HULL_COS_ROLL:
            _logger.fatal(
                f"hull_force: roll = {math.degrees(roll_rad):.1f} deg puts cos(roll) = "
                f"{cos_roll:.4f} near zero; clamping to ±{MIN_HULL_COS_ROLL} to avoid a "
                "division blow-up. The hull model is not valid this close to 90 deg heel.",
                throttle_duration_sec=0.5,
            )
            cos_roll = math.copysign(MIN_HULL_COS_ROLL, cos_roll)

        # Water velocity relative to the hull CE (negative of CE velocity through water).
        u_h = -u + r * self.__y_h
        v_h = (-v - r * self.__x_h + p * self.__z_h) / cos_roll

        water_speed_rel_to_hull = math.hypot(u_h, v_h)
        if water_speed_rel_to_hull == 0.0:
            return Vec4.from_xypr(0.0, 0.0, 0.0, 0.0)

        h_d = self.__hull_r1 * water_speed_rel_to_hull**2 + self.__hull_r2

        _logger.debug(f"water_speed_rel_to_hull={water_speed_rel_to_hull} h_d={h_d} u={v_r.x}")

        # Drag acts along the relative water flow (u_h, v_h); moments follow r_h x F_h in FRD:
        #   K = -z_h * Y,  N = x_h * Y - y_h * X.
        x = h_d * (u_h / water_speed_rel_to_hull)
        y = h_d * (v_h / water_speed_rel_to_hull) * math.cos(roll_rad)
        k = -y * self.__z_h
        n = y * self.__x_h - x * self.__y_h
        return Vec4.from_xypr(x, y, k, n)

    @staticmethod
    def _fold_symmetric_foil_aoa(alpha_rad: float) -> float:
        """Folds an angle of attack in ``[-pi, pi]`` into ``[-pi/2, pi/2]`` using symmetric-foil
        rear-quadrant symmetry ``Cl(pi - a) = -Cl(a)``, ``Cd(pi - a) = Cd(a)`` so the rudder and
        keel remain physically active when moving slowly with large leeway or backing astern.
        """
        wrapped = wrap_to_pi(alpha_rad)
        if abs(wrapped) <= 0.5 * math.pi:
            return wrapped
        return math.copysign(math.pi - abs(wrapped), -wrapped)

    def rudder_force(
        self, v_r: Vec4[Velocity, Body], roll_rad: float, delta_r_rad: float
    ) -> Vec4[Force, Body]:
        """Calculates rudder hydrodynamic forces and moments.

        Positive ``delta_r_rad`` (CCW looking from above, trailing edge to starboard) generates a
        portward lift force at the stern (``x_r < 0``), producing a positive (CW / starboard) yaw
        moment when moving forward. Lift and drag are resolved relative to the local inflow angle
        ``beta_r`` so lift does zero net work and drag always opposes motion.

        Args:
            v_r (Vec4[Velocity, Body]): relative water velocity.
            roll_rad (float): roll angle in radians.
            delta_r_rad (float): rudder deflection in radians.

        Returns:
            Vec4[Force, Body]: rudder forces and moments [X, Y, K, N].
        """
        u, v, p, r = v_r.x, v_r.y, v_r.p, v_r.r
        cos_roll = math.cos(roll_rad)
        # Normal velocity of the rudder CE through the water in the tilted foil plane.
        u_ce = u
        v_ce = (v + r * self.__x_r) * cos_roll - p * self.__z_r
        u_w = -u_ce
        v_w = -v_ce
        water_speed_rel_to_rudder = math.hypot(u_w, v_w)
        if water_speed_rel_to_rudder == 0.0:
            return Vec4.from_xypr(0.0, 0.0, 0.0, 0.0)

        # Flow sideslip angle relative to boat centerline (0 when moving straight forward,
        # negative when slipping starboard).
        beta_r = math.atan2(v_w, -u_w)
        alpha_r = self._fold_symmetric_foil_aoa(beta_r - delta_r_rad)

        _logger.debug("Computing rudder force")
        lift_n, drag_n, _ = self.__rudder.compute(
            Vec2.from_xy(
                water_speed_rel_to_rudder * math.cos(alpha_r),
                water_speed_rel_to_rudder * math.sin(alpha_r),
            ),
            0.0,
        )

        # Resolve lift (perpendicular to local flow beta_r) and drag (parallel to local flow).
        x = lift_n * math.sin(beta_r) - drag_n * math.cos(beta_r)
        f_y = lift_n * math.cos(beta_r) + drag_n * math.sin(beta_r)
        y = f_y * cos_roll
        k = -f_y * self.__z_r
        n = f_y * self.__x_r * cos_roll
        return Vec4.from_xypr(x, y, k, n)

    def keel_force(self, v_r: Vec4[Velocity, Body], roll_rad: float) -> Vec4[Force, Body]:
        """Calculates keel hydrodynamic forces and moments.

        The keel is a fixed symmetric hydrofoil (zero deflection) at ``(x_k, 0, z_k)`` with
        ``z_k > 0`` (below the CG in FRD). Its inflow velocity is projected into the heeled foil
        plane so the generalized force mapping is the exact transpose of the velocity mapping,
        guaranteeing lift does zero net work and drag always dissipates energy
        (``tau_k · v_r = -V_k * D_k <= 0``).

        Args:
            v_r (Vec4[Velocity, Body]): relative water velocity.
            roll_rad (float): roll angle in radians.

        Returns:
            Vec4[Force, Body]: keel forces and moments [X, Y, K, N].
        """
        u, v, p, r = v_r.x, v_r.y, v_r.p, v_r.r
        cos_roll = math.cos(roll_rad)
        u_ce = u
        v_ce = (v + r * self.__x_k) * cos_roll - p * self.__z_k
        u_w = -u_ce
        v_w = -v_ce
        water_speed_rel_to_keel = math.hypot(u_w, v_w)
        if water_speed_rel_to_keel == 0.0:
            return Vec4.from_xypr(0.0, 0.0, 0.0, 0.0)

        beta_k = math.atan2(v_w, -u_w)
        alpha_k = self._fold_symmetric_foil_aoa(beta_k)

        _logger.debug("Computing keel force")
        lift_n, drag_n, _ = self.__keel.compute(
            Vec2.from_xy(
                water_speed_rel_to_keel * math.cos(alpha_k),
                water_speed_rel_to_keel * math.sin(alpha_k),
            ),
            0.0,
        )

        x = lift_n * math.sin(beta_k) - drag_n * math.cos(beta_k)
        f_y = lift_n * math.cos(beta_k) + drag_n * math.sin(beta_k)
        y = f_y * cos_roll
        k = -f_y * self.__z_k
        n = f_y * self.__x_k * cos_roll
        return Vec4.from_xypr(x, y, k, n)

    def compute(
        self,
        v_r: Vec4[Velocity, Body],
        roll_rad: float,
        delta_r_rad: float,
    ) -> Vec4[Force, Body]:
        """Calculates the total hydrodynamic generalized force acting on the boat.

        The added-mass inertia force −M_A·ν̇ is deliberately NOT part of this force:
        applying it explicitly with the previous timestep's acceleration is numerically
        unstable when M_A is comparable to M_RB (as it is in water). Instead M_A is
        folded into the mass matrix on the left-hand side of the equations of motion,
        which `BoatKinematics` solves as ν̇ = (M_RB + M_A)⁻¹·(τ_RB − C_RB·ν).

        Args:
            v_r (Vec4[Velocity, Body]): The boat's velocity relative to the water.
            roll_rad (float): The boat's current roll angle in radians.
            delta_r_rad (float): The rudder deflection angle in radians.

        Returns:
            Vec4[Force, Body]: [X, Y, K, N] total hydrodynamic contribution.
        """
        tau_h = self.hull_force(v_r, roll_rad)
        tau_r = self.rudder_force(v_r, roll_rad, delta_r_rad)
        tau_k = self.keel_force(v_r, roll_rad)

        c_a = self.added_mass_coriolis_matrix(v_r)
        coriolis_term = c_a @ v_r.data
        damping_term = self.__d.data @ v_r.data

        total = tau_h.data + tau_r.data + tau_k.data - coriolis_term - damping_term

        _logger.debug(
            f"tau_h={tau_h} tau_r={tau_r} tau_k={tau_k} "
            f"coriolis_term={coriolis_term} damping_term={damping_term}"
        )

        return Vec4(total)
