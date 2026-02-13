import numpy as np

from sj_controller.controller_node import clamp_rotor_command


def test_clamp_rotor_command_uses_zero_fallback_on_solver_failure():
    thrust, delta = clamp_rotor_command(
        np.array([12.0, -0.2], dtype=float),
        status=3,
        thrust_min=-40.0,
        thrust_max=40.0,
        delta_min=-0.6,
        delta_max=0.6,
    )
    assert thrust == 0.0
    assert delta == 0.0


def test_clamp_rotor_command_clamps_finite_successful_solution():
    thrust, delta = clamp_rotor_command(
        np.array([80.0, -2.0], dtype=float),
        status=0,
        thrust_min=-40.0,
        thrust_max=40.0,
        delta_min=-0.6,
        delta_max=0.6,
    )
    assert thrust == 40.0
    assert delta == -0.6


def test_clamp_rotor_command_rejects_non_finite_commands():
    thrust, delta = clamp_rotor_command(
        np.array([np.nan, 0.1], dtype=float),
        status=0,
        thrust_min=-40.0,
        thrust_max=40.0,
        delta_min=-0.6,
        delta_max=0.6,
    )
    assert thrust == 0.0
    assert delta == 0.0
