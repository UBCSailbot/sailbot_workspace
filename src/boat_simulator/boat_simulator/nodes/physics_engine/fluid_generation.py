"""This module provides a generator for fluid vectors used within the physics engine."""

import math

import numpy as np
from numpy.typing import NDArray
from rclpy.logging import get_logger

from boat_simulator.common.angle_conventions import clamp, wrap_to_pi
from boat_simulator.common.conventions import NED, Velocity
from boat_simulator.common.generators import VectorGenerator
from boat_simulator.common.types import Vec2
from boat_simulator.common.utils import bound_to_180, rad_to_degrees

_logger = get_logger(__name__)


class GaussMarkovWindGenerator(VectorGenerator):
    """Generates true wind vectors in NED using the van Tonder / Fossen stochastic model
    specified on the Polaris Fluid Simulation Confluence page:

        V_w    = max(0, V_const + V_gust)
        V_gust : first-order Gauss-Markov AR(1), a = exp(-mu_w * dt)
        beta_w = beta_const + gamma_gust
        gamma  : random walk, gamma_{k+1} = gamma_k + sqrt(q_beta * dt) * N(0, 1)

    Set ``q_w = 0`` and ``q_beta = 0`` for steady (constant) wind mode.
    """

    def __init__(
        self,
        base_speed_mps: float,
        base_bearing_rad: float,
        dt: float = 1.0,
        mu_w: float = 0.2,
        q_w: float = 0.0,
        q_beta: float = 0.0,
        seed: int = 0,
    ) -> None:
        super().__init__(seed=seed)
        self.__base_speed_mps = max(0.0, float(base_speed_mps))
        self.__base_bearing_rad = wrap_to_pi(float(base_bearing_rad))
        self.__dt = float(dt)
        self.__mu_w = float(mu_w)
        self.__q_w = max(0.0, float(q_w))
        self.__q_beta = max(0.0, float(q_beta))
        self.__gust_speed = 0.0
        self.__gust_bearing = 0.0
        self.__value: NDArray[np.float64] = self._to_vector()

    def _to_vector(self) -> NDArray[np.float64]:
        speed = max(0.0, self.__base_speed_mps + self.__gust_speed)
        bearing = wrap_to_pi(self.__base_bearing_rad + self.__gust_bearing)
        return np.array([speed * math.cos(bearing), speed * math.sin(bearing)], dtype=float)

    def _next(self) -> NDArray[np.float64]:
        if self.__q_w > 0.0 and self.__dt > 0.0:
            if self.__mu_w > 0.0:
                a = math.exp(-self.__mu_w * self.__dt)
                sigma_sq = self.__q_w / (2.0 * self.__mu_w)
                std = math.sqrt(sigma_sq * max(0.0, 1.0 - a * a))
                self.__gust_speed = a * self.__gust_speed + std * float(self.rng.normal())
            else:
                self.__gust_speed += math.sqrt(self.__q_w * self.__dt) * float(self.rng.normal())

        if self.__q_beta > 0.0 and self.__dt > 0.0:
            self.__gust_bearing += math.sqrt(self.__q_beta * self.__dt) * float(self.rng.normal())

        self.__value = self._to_vector()
        return self.__value

    @property
    def value(self) -> NDArray[np.float64]:
        return self.__value


class GaussMarkovCurrentGenerator(VectorGenerator):
    """Generates horizontal 2-D ocean current vectors in NED using a mean-reverting
    first-order Gauss-Markov speed process clamped to ``[v_min_mps, v_max_mps]`` with a
    fixed direction ``bearing_rad`` (Polaris Fluid Simulation Design Spec §3–4).
    """

    def __init__(
        self,
        base_speed_mps: float,
        bearing_rad: float,
        v_min_mps: float = 0.0,
        v_max_mps: float = 2.0,
        dt: float = 1.0,
        mu_c: float = 0.05,
        q_c: float = 0.0,
        seed: int = 0,
    ) -> None:
        super().__init__(seed=seed)
        self.__v_min = float(v_min_mps)
        self.__v_max = float(v_max_mps)
        self.__base_speed = clamp(float(base_speed_mps), self.__v_min, self.__v_max)
        self.__bearing_rad = wrap_to_pi(float(bearing_rad))
        self.__dt = float(dt)
        self.__mu_c = float(mu_c)
        self.__q_c = max(0.0, float(q_c))
        self.__speed_offset = 0.0
        self.__value: NDArray[np.float64] = self._to_vector()

    def _to_vector(self) -> NDArray[np.float64]:
        speed = clamp(self.__base_speed + self.__speed_offset, self.__v_min, self.__v_max)
        return np.array(
            [speed * math.cos(self.__bearing_rad), speed * math.sin(self.__bearing_rad)],
            dtype=float,
        )

    def _next(self) -> NDArray[np.float64]:
        if self.__q_c > 0.0 and self.__dt > 0.0:
            if self.__mu_c > 0.0:
                a = math.exp(-self.__mu_c * self.__dt)
                sigma_sq = self.__q_c / (2.0 * self.__mu_c)
                std = math.sqrt(sigma_sq * max(0.0, 1.0 - a * a))
                self.__speed_offset = a * self.__speed_offset + std * float(self.rng.normal())
            else:
                self.__speed_offset += math.sqrt(self.__q_c * self.__dt) * float(self.rng.normal())
            clamped_speed = clamp(
                self.__base_speed + self.__speed_offset, self.__v_min, self.__v_max
            )
            self.__speed_offset = clamped_speed - self.__base_speed

        self.__value = self._to_vector()
        return self.__value

    @property
    def value(self) -> NDArray[np.float64]:
        return self.__value


class FluidGenerator:
    """This class provides functionality to generate velocity vectors representing fluid movements.

    Attributes:
        `generator` (VectorGenerator): The vector generator used to generate 2D fluid velocities.
        `velocity` (Vec2[Velocity, NED]): The most recently generated fluid velocity vector,
            expressed in meters per second (m/s).
    """

    def __init__(self, generator: VectorGenerator):
        self.__generator = generator
        self.__velocity: Vec2[Velocity, NED] = Vec2(self.__generator.next())

    def next(self) -> Vec2[Velocity, NED]:
        """Generates the next velocity vector for the fluid simulation.

        Returns:
            Vec2[Velocity, NED]: The updated fluid velocity vector in m/s.
        """
        self.__velocity = Vec2(self.__generator.next())
        _logger.debug(
            f"next: velocity={self.__velocity} speed={self.speed} direction={self.direction}"
        )
        return self.__velocity

    @property
    def velocity(self) -> Vec2[Velocity, NED]:
        """Returns the fluid's current velocity vector.

        Returns:
            Vec2[Velocity, NED]: The velocity vector of the fluid, expressed in
                meters per second (m/s) and ranging from negative infinity to positive infinity.
        """
        return self.__velocity

    @property
    def speed(self) -> float:
        """Calculates the current speed of the fluid.

        Returns:
            float: The speed of the fluid, expressed in meters per second (m/s) and within the
                range of 0 to positive infinity.
        """
        return float(np.linalg.norm(self.__velocity.data))

    @property
    def direction(self) -> float:
        """Calculates the current direction of the fluid.

        Returns:
            float: The direction of the fluid, expressed in degrees and bounded between
                [-180, 180).
        """
        angle_rad = np.arctan2(self.__velocity.data[1], self.__velocity.data[0])
        angle_deg = rad_to_degrees(angle_rad)
        return bound_to_180(angle_deg)
