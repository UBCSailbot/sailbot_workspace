"""Tests classes and functions in boat_simulator/nodes/physics_engine/fluids.py"""

import math

import numpy as np
import pytest

from boat_simulator.common.generators import ConstantGenerator, MVGaussianGenerator
from boat_simulator.nodes.physics_engine.fluid_generation import (
    FluidGenerator,
    GaussMarkovCurrentGenerator,
    GaussMarkovWindGenerator,
)


class TestFluidGenerator:
    @pytest.mark.parametrize(
        "vector",
        [
            (np.array([1, 0])),
            (np.array([0, 1])),
            (np.array([1, 0])),
        ],
    )
    def test_velocity_constant(self, vector):
        vector_generator = ConstantGenerator(constant=vector)
        fluid_generator = FluidGenerator(generator=vector_generator)
        first_fluid_vector = fluid_generator.velocity
        np.testing.assert_array_equal(first_fluid_vector.data, vector)
        assert first_fluid_vector == fluid_generator.next()

    @pytest.mark.parametrize(
        "mean, cov",
        [
            (np.array([1, 2]), np.array([[2, 1], [1, 2]])),
            (np.array([4, 5]), np.array([[3, 1], [1, 3]])),
            (np.array([100, 50]), np.array([[10, 5], [5, 10]])),
            (np.array([120, 130]), np.array([[10, 5], [5, 10]])),
        ],
    )
    def test_velocity_random(self, mean, cov):
        vector_generator = MVGaussianGenerator(mean=mean, cov=cov)
        fluid_generator = FluidGenerator(vector_generator)
        first_fluid_vector = fluid_generator.velocity
        next_fluid_vector = fluid_generator.next()
        assert next_fluid_vector != first_fluid_vector

    @pytest.mark.parametrize(
        "vector",
        [
            (np.array([1, 0])),
            (np.array([0, 1])),
            (np.array([-1, 0])),
            (np.array([0, -1])),
            (np.array([1, 1])),
            (np.array([-1, -1])),
        ],
    )
    def test_speed(self, vector):
        vector_generator = ConstantGenerator(constant=vector)
        fluid_generator = FluidGenerator(generator=vector_generator)
        generated_fluid_vector = fluid_generator.next()
        np.testing.assert_array_equal(vector, generated_fluid_vector.data)
        assert np.linalg.norm(vector) == fluid_generator.speed

    @pytest.mark.parametrize(
        "vector, expected_direction",
        [
            (np.array([1, 0]), 0),
            (np.array([0, 1]), 90),
            (np.array([-1, 0]), -180),
            (np.array([0, -1]), -90),
            (np.array([1, 1]), 45),
            (np.array([-1, -1]), -135),
        ],
    )
    def test_direction(self, vector, expected_direction):
        vector_generator = ConstantGenerator(constant=vector)
        fluid_generator = FluidGenerator(generator=vector_generator)
        calculated_direction = fluid_generator.direction
        assert np.isclose(calculated_direction, expected_direction, atol=1e-7)


class TestGaussMarkovFluidGenerators:
    def test_wind_steady_mode_is_constant(self):
        gen = GaussMarkovWindGenerator(
            base_speed_mps=6.0, base_bearing_rad=math.pi / 4, dt=0.5, q_w=0.0, q_beta=0.0
        )
        fg = FluidGenerator(gen)
        v0 = fg.velocity
        for _ in range(20):
            assert fg.next() == v0
        assert fg.speed == pytest.approx(6.0)
        assert fg.direction == pytest.approx(45.0)

    def test_wind_seeded_reproducibility(self):
        fg1 = FluidGenerator(
            GaussMarkovWindGenerator(
                base_speed_mps=7.0, base_bearing_rad=0.2, dt=0.5, mu_w=0.2, q_w=0.5, q_beta=0.02,
                seed=42,
            )
        )
        fg2 = FluidGenerator(
            GaussMarkovWindGenerator(
                base_speed_mps=7.0, base_bearing_rad=0.2, dt=0.5, mu_w=0.2, q_w=0.5, q_beta=0.02,
                seed=42,
            )
        )
        for _ in range(25):
            assert fg1.next() == fg2.next()

    def test_current_clamped_and_fixed_direction(self):
        bearing = math.radians(-60.0)
        fg = FluidGenerator(
            GaussMarkovCurrentGenerator(
                base_speed_mps=0.5,
                bearing_rad=bearing,
                v_min_mps=0.1,
                v_max_mps=1.2,
                dt=1.0,
                mu_c=0.1,
                q_c=0.4,
                seed=7,
            )
        )
        for _ in range(100):
            fg.next()
            assert 0.1 - 1e-9 <= fg.speed <= 1.2 + 1e-9
            assert fg.direction == pytest.approx(-60.0, abs=1e-6)
