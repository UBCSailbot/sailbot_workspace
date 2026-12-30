"""Hydrostatic roll-stability calculations for the 4-DOF boat simulator.

Implements the righting-arm formulation specified on the Polaris Metacentric Stability
Confluence page:

    K_restore = -rho * g * V * GZ(phi)

Supports either a tabulated GZ curve (from heeled hydrostatics such as FreeShip/Orca3D)
or the wall-sided formula clamped at the deck-edge immersion angle:

    GZ(phi) = (GM + 0.5 * BM * tan^2(phi)) * sin(phi)

with odd extension GZ(-phi) = -GZ(phi) for symmetric hulls.
"""

from __future__ import annotations

import math
from typing import Optional

import numpy as np
from numpy.typing import NDArray


def compute_bm(waterplane_inertia_m4: float, displaced_volume_m3: float) -> float:
    """Computes the transverse metacentric radius BM = I_wp / V.

    Args:
        waterplane_inertia_m4: Second moment of the waterplane area about the
            longitudinal centerline (m^4).
        displaced_volume_m3: Displaced volume at floating equilibrium (m^3). Must be > 0.

    Returns:
        Transverse metacentric radius BM in meters.
    """
    if displaced_volume_m3 <= 0.0:
        raise ValueError(
            f"displaced_volume_m3 must be positive, got {displaced_volume_m3}"
        )
    return waterplane_inertia_m4 / displaced_volume_m3


def compute_upright_gm(kb_m: float, bm_m: float, kg_m: float) -> float:
    """Computes the upright transverse metacentric height GM = KB + BM - KG.

    Args:
        kb_m: Height of the center of buoyancy above the keel datum (m).
        bm_m: Transverse metacentric radius (m).
        kg_m: Height of the center of gravity above the keel datum (m).

    Returns:
        Upright metacentric height GM in meters.
    """
    return kb_m + bm_m - kg_m


def righting_arm(
    roll_angle_rad: float,
    gm_m: float,
    bm_m: float,
    deck_edge_immersion_angle_rad: float,
    gz_table: Optional[NDArray[np.float64]] = None,
) -> float:
    """Computes the hydrostatic righting arm GZ(phi) in meters.

    Uses ``gz_table`` when provided; otherwise uses the wall-sided formula clamped at
    ``deck_edge_immersion_angle_rad``. Both paths are odd-extended so GZ(-phi) = -GZ(phi).

    Args:
        roll_angle_rad: Heel (roll) angle phi in radians (positive = heel to starboard).
        gm_m: Upright metacentric height GM in meters.
        bm_m: Transverse metacentric radius BM in meters.
        deck_edge_immersion_angle_rad: Heel angle (rad) beyond which the wall-sided
            formula is held constant at its deck-edge value.
        gz_table: Optional (N, 2) array of [heel_angle_rad, gz_m] for phi >= 0.

    Returns:
        Signed righting arm GZ(phi) in meters.
    """
    if roll_angle_rad == 0.0:
        return 0.0

    sign = math.copysign(1.0, roll_angle_rad)
    abs_phi = abs(roll_angle_rad)

    if gz_table is not None:
        gz_mag = float(np.interp(abs_phi, gz_table[:, 0], gz_table[:, 1]))
        return sign * gz_mag

    clamped_phi = min(abs_phi, deck_edge_immersion_angle_rad)
    tan_phi = math.tan(clamped_phi)
    gz_mag = (gm_m + 0.5 * bm_m * tan_phi * tan_phi) * math.sin(clamped_phi)
    return sign * gz_mag


def restoring_roll_moment(
    roll_angle_rad: float,
    water_density: float,
    gravity: float,
    displaced_volume: float,
    gm_m: float,
    bm_m: float,
    deck_edge_immersion_angle_rad: float,
    gz_table: Optional[NDArray[np.float64]] = None,
) -> float:
    """Computes the hydrostatic restoring roll moment K_restore = -rho * g * V * GZ(phi).

    Args:
        roll_angle_rad: Heel (roll) angle phi in radians.
        water_density: Seawater density rho in kg/m^3.
        gravity: Gravitational acceleration g in m/s^2.
        displaced_volume: Displaced volume V in m^3.
        gm_m: Upright metacentric height GM in meters.
        bm_m: Transverse metacentric radius BM in meters.
        deck_edge_immersion_angle_rad: Deck-edge immersion angle in radians.
        gz_table: Optional (N, 2) array of [heel_angle_rad, gz_m] for phi >= 0.

    Returns:
        Hydrostatic restoring roll moment K_restore in N*m (opposes positive roll).
    """
    gz = righting_arm(
        roll_angle_rad=roll_angle_rad,
        gm_m=gm_m,
        bm_m=bm_m,
        deck_edge_immersion_angle_rad=deck_edge_immersion_angle_rad,
        gz_table=gz_table,
    )
    return -water_density * gravity * displaced_volume * gz


def restoring_potential_energy(
    roll_angle_rad: float,
    gm_m: float,
    bm_m: float,
    deck_edge_immersion_angle_rad: float,
    gz_table: Optional[NDArray[np.float64]] = None,
    steps: int = 200,
) -> float:
    """Returns the normalized roll potential energy integral_0^|phi| GZ(t) dt (in m*rad).

    Multiply by ``rho * g * V`` to obtain roll potential energy in Joules.
    Evaluated numerically via trapezoidal integration so it stays exact for both the
    wall-sided formula and any tabulated GZ curve.
    """
    abs_phi = abs(roll_angle_rad)
    if abs_phi == 0.0:
        return 0.0

    angles = np.linspace(0.0, abs_phi, steps + 1)
    gz_values = np.array(
        [
            righting_arm(
                roll_angle_rad=float(a),
                gm_m=gm_m,
                bm_m=bm_m,
                deck_edge_immersion_angle_rad=deck_edge_immersion_angle_rad,
                gz_table=gz_table,
            )
            for a in angles
        ],
        dtype=float,
    )
    return float(np.sum(0.5 * (gz_values[:-1] + gz_values[1:]) * np.diff(angles)))


def roll_stiffness_small_angle(
    water_density: float,
    gravity: float,
    displaced_volume: float,
    gm_m: float,
) -> float:
    """Returns the linearized roll stiffness d(-K_restore)/dphi|_0 = rho * g * V * GM (N*m/rad)."""
    return water_density * gravity * displaced_volume * gm_m
