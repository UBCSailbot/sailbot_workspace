"""Physics-invariant tests for boat_simulator/nodes/physics_engine/fluid_forces.py.

These tests assert properties that must hold no matter what the parameter values are, so
they catch whole classes of physics transcription errors (sign flips, non-skew Coriolis
matrices, energy-injecting "drag") without requiring the reference derivations:

1. Coriolis matrices (C_A, C_RB) are skew-symmetric — they redirect momentum but can
   never do work on the boat (nuᵀ·C·nu == 0).
2. The damping matrix D is positive semi-definite — damping only removes energy.
3. The total mass matrix M_RB + M_A is positive-definite — a negative or singular
   generalized mass produces instant divergence.
4. Rest stays at rest — zero state and zero input produce (near-)zero force.
5. Dissipative surfaces oppose motion — hull drag power is never positive.
6. The master energy test — coasting with no wind, current, or actuation, total
   mechanical energy must never increase on any timestep. Any term that injects
   energy (the class of bug that makes the sim explode) fails this immediately.
"""

import math

import numpy as np
import pytest

from boat_simulator.common.constants import (
    BM_METACENTRIC_RADIUS,
    BOAT_PROPERTIES,
    DECK_EDGE_IMMERSION_ANGLE_RAD,
    DISPLACED_VOLUME,
    EARTH_GRAVITY,
    METACENTRIC_HEIGHT,
    WATER_DENSITY,
)
from boat_simulator.common.conventions import Body, Velocity
from boat_simulator.common.hydrostatics import (
    compute_bm,
    compute_upright_gm,
    restoring_potential_energy,
    righting_arm,
    roll_stiffness_small_angle,
)
from boat_simulator.common.types import Vec4
from boat_simulator.common.utils import sensor_direction_deg_to_apparent_wind_angle_rad
from boat_simulator.nodes.physics_engine.fluid_forces import (
    AeroDynamicsForceComputation,
    HydroDynamicsForceComputation,
    HydroStaticsForceComputation,
)
from boat_simulator.nodes.physics_engine.kinematics_computation import BoatKinematics
from boat_simulator.nodes.physics_engine.kinetics_computation import (
    TotalForceComputation,
)

M_TOTAL = BOAT_PROPERTIES.inertia.data + BOAT_PROPERTIES.M_A.data


def random_velocities(count: int = 50, seed: int = 0) -> np.ndarray:
    return np.random.default_rng(seed).uniform(-5.0, 5.0, size=(count, 4))


# --- Coriolis matrices do no work (skew-symmetry) -----------------------------


def test_added_mass_coriolis_matrix_is_skew_symmetric() -> None:
    hydro = HydroDynamicsForceComputation()

    for nu in random_velocities():
        c_a = hydro.added_mass_coriolis_matrix(Vec4(nu))
        np.testing.assert_allclose(c_a, -c_a.T, atol=1e-12)


def test_added_mass_coriolis_matrix_does_no_work() -> None:
    hydro = HydroDynamicsForceComputation()

    for nu in random_velocities(seed=1):
        c_a = hydro.added_mass_coriolis_matrix(Vec4(nu))
        assert abs(nu @ c_a @ nu) == pytest.approx(0.0, abs=1e-9)


def test_rigid_body_coriolis_matrix_is_skew_symmetric() -> None:
    kinematics = BoatKinematics(timestep=0.1)

    for nu in random_velocities(seed=2):
        c_rb = kinematics.rigid_body_coriolis_matrix(Vec4(nu))
        np.testing.assert_allclose(c_rb, -c_rb.T, atol=1e-12)


# --- Damping only removes energy ----------------------------------------------


def test_damping_matrix_is_positive_semi_definite() -> None:
    d_sym = 0.5 * (BOAT_PROPERTIES.D.data + BOAT_PROPERTIES.D.data.T)

    assert np.all(np.linalg.eigvalsh(d_sym) >= 0.0)
    for nu in random_velocities(seed=3):
        assert nu @ BOAT_PROPERTIES.D.data @ nu >= 0.0


# --- The mass matrix is a valid generalized mass -------------------------------


def test_total_mass_matrix_is_positive_definite() -> None:
    m_sym = 0.5 * (M_TOTAL + M_TOTAL.T)

    assert np.all(np.linalg.eigvalsh(m_sym) > 0.0)


# --- Rest stays at rest ---------------------------------------------------------


def test_rest_stays_at_rest() -> None:
    kinematics = BoatKinematics(timestep=0.1)
    forces = TotalForceComputation()

    for _ in range(10):
        tau = forces.compute_total_force(
            kinematics,
            true_wind_speed_mps=0.0,
            true_wind_bearing_rad=0.0,
            ocean_current_speed_mps=0.0,
            ocean_current_bearing_rad=0.0,
            delta_r_rad=0.0,
            delta_tab_rad=0.0,
        )

        np.testing.assert_allclose(tau.data, np.zeros(4), atol=1e-9)
        kinematics.step(kinematics.nu, tau)
        np.testing.assert_allclose(kinematics.nu.data, np.zeros(4), atol=1e-9)


# --- Dissipative surfaces oppose motion -----------------------------------------


@pytest.mark.parametrize("roll_rad", [0.0, 0.25, -0.4])
def test_hull_drag_power_is_never_positive(roll_rad: float) -> None:
    hydro = HydroDynamicsForceComputation()

    for nu in random_velocities(seed=4):
        force = hydro.hull_force(Vec4(nu), roll_rad=roll_rad)
        # Power delivered to the boat by a purely dissipative surface must be <= 0.
        power = float(force.data @ nu)
        assert power <= 1e-9, f"hull injects energy: roll={roll_rad} nu={nu} force={force.data}"


@pytest.mark.parametrize("roll_rad", [0.0, 0.25, -0.4])
def test_keel_and_neutral_rudder_power_is_never_positive(roll_rad: float) -> None:
    hydro = HydroDynamicsForceComputation()

    for nu in random_velocities(seed=5):
        keel_f = hydro.keel_force(Vec4(nu), roll_rad=roll_rad)
        rudder_f = hydro.rudder_force(Vec4(nu), roll_rad=roll_rad, delta_r_rad=0.0)
        assert float(keel_f.data @ nu) <= 1e-9
        assert float(rudder_f.data @ nu) <= 1e-9


# --- Physical force sign & convention tests -------------------------------------


def test_rudder_positive_deflection_produces_positive_cw_yaw_moment() -> None:
    hydro = HydroDynamicsForceComputation()
    nu_fwd: Vec4[Velocity, Body] = Vec4.from_xypr(2.0, 0.0, 0.0, 0.0)

    tau_pos = hydro.rudder_force(nu_fwd, roll_rad=0.0, delta_r_rad=math.radians(15.0))
    tau_neg = hydro.rudder_force(nu_fwd, roll_rad=0.0, delta_r_rad=math.radians(-15.0))

    assert tau_pos.x < 0.0  # drag slows the boat
    assert tau_pos.r > 0.0  # positive deflection -> positive CW yaw moment (starboard turn)
    assert tau_neg.r < 0.0  # symmetric CCW yaw moment (port turn)
    assert tau_pos.r == pytest.approx(-tau_neg.r, rel=1e-6)


def test_keel_resists_leeway_and_damps_roll() -> None:
    hydro = HydroDynamicsForceComputation()

    # Forward motion with starboard leeway -> keel pushes port (-y).
    tau_leeway = hydro.keel_force(Vec4.from_xypr(2.0, 0.4, 0.0, 0.0), roll_rad=0.0)
    assert tau_leeway.y < 0.0

    # Forward motion with positive (starboard) roll rate -> keel opposes roll (K < 0).
    tau_roll = hydro.keel_force(Vec4.from_xypr(2.0, 0.0, 0.5, 0.0), roll_rad=0.0)
    assert tau_roll.p < 0.0


def test_wingsail_conventions_sanity_starboard_beam_and_close_hauled() -> None:
    """Conventions §2.4.1.3 sanity test: wind off starboard (WindSensor.direction = +90 deg)
    with positive trim tab drives the boat forward (+X), pushes leeward to port (-Y), and
    heels to port (-K).
    """
    aero = AeroDynamicsForceComputation()
    theta_beam = sensor_direction_deg_to_apparent_wind_angle_rad(90.0)
    assert theta_beam == pytest.approx(-math.pi / 2)

    alpha = aero.solve_wing_angle(8.0, math.radians(7.0))
    assert alpha > 0.0
    assert aero.solve_wing_angle(0.0, 0.0) == pytest.approx(0.0)
    assert aero.solve_wing_angle(8.0, math.radians(-7.0)) == pytest.approx(-alpha, abs=1e-5)

    tau_beam = aero.compute(0.0, 8.0, theta_beam, alpha)
    assert tau_beam.x > 0.0  # forward thrust
    assert tau_beam.y < 0.0  # leeward (port) side force
    assert tau_beam.p < 0.0  # heels to port (away from starboard wind)

    # Close-hauled on starboard tack (wind 45 deg off starboard bow -> direction = +45 deg)
    theta_upwind = sensor_direction_deg_to_apparent_wind_angle_rad(45.0)
    tau_upwind = aero.compute(0.0, 8.0, theta_upwind, alpha)
    assert tau_upwind.x > 0.0  # sails upwind
    assert tau_upwind.y < 0.0  # leeway to port
    assert tau_upwind.p < 0.0  # heels to port


def test_hydrostatics_righting_arm_and_metacentric_helpers() -> None:
    static = HydroStaticsForceComputation()

    assert static.compute(0.0).p == pytest.approx(0.0)
    # Positive roll -> negative restoring moment; odd-symmetric.
    k_pos = static.compute(math.radians(10.0)).p
    k_neg = static.compute(math.radians(-10.0)).p
    assert k_pos < 0.0
    assert k_neg == pytest.approx(-k_pos)

    # Small-angle slope matches rho * g * V * GM.
    eps = 1e-4
    slope = -static.compute(eps).p / eps
    expected_stiffness = roll_stiffness_small_angle(
        WATER_DENSITY, EARTH_GRAVITY, DISPLACED_VOLUME, METACENTRIC_HEIGHT
    )
    assert slope == pytest.approx(expected_stiffness, rel=1e-4)

    # Wall-sided GZ clamps past deck-edge immersion angle.
    gz_edge = righting_arm(
        DECK_EDGE_IMMERSION_ANGLE_RAD,
        METACENTRIC_HEIGHT,
        BM_METACENTRIC_RADIUS,
        DECK_EDGE_IMMERSION_ANGLE_RAD,
    )
    gz_past = righting_arm(
        DECK_EDGE_IMMERSION_ANGLE_RAD + 0.3,
        METACENTRIC_HEIGHT,
        BM_METACENTRIC_RADIUS,
        DECK_EDGE_IMMERSION_ANGLE_RAD,
    )
    assert gz_past == pytest.approx(gz_edge)

    assert compute_bm(0.24, 0.27) == pytest.approx(0.24 / 0.27)
    assert compute_upright_gm(0.2, 0.9, 0.8) == pytest.approx(0.3)


# --- The master energy test ------------------------------------------------------


def total_mechanical_energy(kinematics: BoatKinematics) -> float:
    """Kinetic energy with the total (rigid-body + added) mass, plus the roll potential
    energy stored against the wall-sided hydrostatic restoring moment K = -rho*g*V*GZ(roll)."""
    nu = kinematics.nu.data
    kinetic = 0.5 * nu @ M_TOTAL @ nu
    potential = (
        WATER_DENSITY
        * EARTH_GRAVITY
        * DISPLACED_VOLUME
        * restoring_potential_energy(
            kinematics.pose.p,
            METACENTRIC_HEIGHT,
            BM_METACENTRIC_RADIUS,
            DECK_EDGE_IMMERSION_ANGLE_RAD,
        )
    )
    return float(kinetic + potential)


def test_coasting_boat_never_gains_energy() -> None:
    """With no wind, no current, and no actuation, a moving boat can only coast and slow
    down. If total mechanical energy increases on any timestep, some force term is
    injecting energy — the exact failure mode that makes the simulation diverge.
    """
    kinematics = BoatKinematics(timestep=0.01)
    kinematics.kinematics.nu = Vec4.from_xypr(1.0, 0.3, 0.2, 0.1)
    forces = TotalForceComputation()

    energy = total_mechanical_energy(kinematics)
    initial_energy = energy
    for step in range(2000):  # 20 seconds of sim time
        tau = forces.compute_total_force(
            kinematics,
            true_wind_speed_mps=0.0,
            true_wind_bearing_rad=0.0,
            ocean_current_speed_mps=0.0,
            ocean_current_bearing_rad=0.0,
            delta_r_rad=0.0,
            delta_tab_rad=0.0,
        )
        kinematics.step(kinematics.nu, tau)

        assert np.all(np.isfinite(kinematics.nu.data)), f"non-finite state at step {step}"
        next_energy = total_mechanical_energy(kinematics)
        assert next_energy <= energy * (1.0 + 1e-9) + 1e-9, (
            f"energy increased at step {step}: {energy:.6f} -> {next_energy:.6f} J "
            f"(nu={kinematics.nu.data})"
        )
        energy = next_energy

    # And it must actually dissipate, not just hold steady.
    assert energy < initial_energy


# --- Open-loop acceptance tests (van Tonder validation gate) ---------------------


def test_open_loop_roll_decay_oscillates_and_damps() -> None:
    """Releasing the boat from an initial 20 deg heel in calm water should restore toward
    upright with damped oscillations.
    """
    kinematics = BoatKinematics(timestep=0.02)
    kinematics.kinematics.pose = Vec4.from_xypr(0.0, 0.0, math.radians(20.0), 0.0)
    forces = TotalForceComputation()

    rolls = []
    for _ in range(1000):  # 20 s
        tau = forces.compute_total_force(kinematics, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        kinematics.step(kinematics.nu, tau)
        rolls.append(kinematics.pose.p)

    # Restoring moment brings roll past zero (oscillatory) and damps well below initial heel.
    assert min(rolls) < 0.0
    assert abs(rolls[-1]) < math.radians(2.0)


def test_open_loop_yaw_step_response_turns_with_rudder() -> None:
    """With forward speed and positive rudder deflection, the boat must turn clockwise."""
    kinematics = BoatKinematics(timestep=0.02)
    kinematics.kinematics.nu = Vec4.from_xypr(2.0, 0.0, 0.0, 0.0)
    forces = TotalForceComputation()

    for _ in range(150):  # 3 s
        tau = forces.compute_total_force(
            kinematics, 0.0, 0.0, 0.0, 0.0, math.radians(15.0), 0.0
        )
        kinematics.step(kinematics.nu, tau)

    assert kinematics.pose.r > math.radians(10.0)
