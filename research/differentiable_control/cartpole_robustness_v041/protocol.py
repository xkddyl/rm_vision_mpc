"""Paired test conditions and rollouts using the V0.4 controller and loss."""
from dataclasses import dataclass
from functools import partial

import jax
import jax.numpy as jnp
import numpy as np

from cartpole_hier_v04 import benchmark as v04
from cartpole_lab import environment as env

SEEDS = (7, 17, 27)
REPLAY_KEY = 874213
TEST_KEY = 41041
PULSE_SIGN_KEY = 41042
BOOTSTRAP_KEY = 41043
REPLAY_COUNT = 128
TEST_COUNT = 256
BOOTSTRAP_DRAWS = 10000
ANGLE_LIMIT = 0.25  # rad
RAIL_LIMIT = 2.4  # m, evaluation threshold
BASE_BOUNDS = (0.15, 0.10, 0.10, 0.15)
WIDE_BOUNDS = (0.45, 0.60, 0.23, 0.55)


@dataclass(frozen=True)
class Scenario:
    name: str
    decisions: int = 20
    cart_mass: float = env.M
    pole_mass: float = env.m
    bounds: tuple = BASE_BOUNDS
    pulses: tuple = ()  # first step, exclusive last step, signed amplitude in N
    replay: bool = False


SCENARIOS = (
    Scenario("v04_replay", replay=True),
    Scenario("nominal"),
    Scenario("wide_initial", bounds=WIDE_BOUNDS),
    Scenario("light_pole", pole_mass=0.05),
    Scenario("heavy_pole", pole_mass=0.20),
    Scenario("heavy_cart", cart_mass=1.50),
    Scenario("cart_pulse", pulses=((30, 40, 5.0),)),
    Scenario("long_nominal", decisions=200),
    Scenario("long_repeated_pulses", decisions=200,
             pulses=((100, 110, 5.0), (350, 360, -5.0), (650, 660, 5.0), (900, 910, -5.0))),
    Scenario("long_combined", decisions=200, cart_mass=1.50, pole_mass=0.20, bounds=WIDE_BOUNDS,
             pulses=((100, 115, 8.0), (350, 365, -8.0), (650, 665, 8.0), (900, 915, -8.0))),
)


def tasks(scenario):
    if scenario.replay:
        states, goals = v04.sample_tasks(jax.random.PRNGKey(REPLAY_KEY), REPLAY_COUNT)
    else:
        state_key, goal_key = jax.random.split(jax.random.PRNGKey(TEST_KEY))
        states = jax.random.uniform(state_key, (TEST_COUNT, 4), minval=-1., maxval=1.)
        states *= jnp.asarray(scenario.bounds)
        goals = jax.random.uniform(goal_key, (TEST_COUNT,), minval=-v04.GOAL_LIMIT, maxval=v04.GOAL_LIMIT)
    signs = np.random.default_rng(PULSE_SIGN_KEY).choice([-1, 1], size=len(goals))
    disturbance = np.zeros((len(goals), scenario.decisions * v04.HOLD), dtype=np.float32)
    for start, stop, amplitude in scenario.pulses:
        disturbance[:, start:stop] += signs[:, None] * amplitude
    return states, goals, jnp.asarray(disturbance), signs


def plant_step(state, force, cart_mass, pole_mass):
    # The V0.4 point-mass equations with independently controlled plant masses.
    def derivative(s):
        _, v, theta, w = s
        sn, cs = jnp.sin(theta), jnp.cos(theta)
        a = (force + pole_mass*env.l*sn*w*w - pole_mass*env.g*sn*cs) / (cart_mass + pole_mass*sn*sn)
        alpha = (env.g*sn - cs*a) / env.l
        return jnp.stack([v, a, w, alpha])

    k1 = derivative(state)
    k2 = derivative(state + env.DT*k1/2)
    k3 = derivative(state + env.DT*k2/2)
    k4 = derivative(state + env.DT*k3)
    return state + env.DT*(k1 + 2*k2 + 2*k3 + k4)/6


def rollout(params, gain, initial, goal, disturbance, cart_mass, pole_mass, learned):
    params = jax.tree.map(jax.lax.stop_gradient, params)
    goal_state = jnp.array([goal, 0., 0., 0.])

    def decision(state, pulses):
        reference = v04.cart_reference(params, state, goal) if learned else goal

        def integrate(s, pulse):
            command = v04.low_level(gain, s, reference)
            nxt = plant_step(s, command + pulse, cart_mass, pole_mass)
            return nxt, (nxt, env.cost(s - goal_state, command), command)

        return jax.lax.scan(integrate, state, pulses)

    final, (states, costs, commands) = jax.lax.scan(
        decision, initial, disturbance.reshape(-1, v04.HOLD)
    )
    loss = jnp.mean(costs) + env.cost(final - goal_state, 0.) / disturbance.size
    states = jnp.concatenate((initial[None], states.reshape(-1, 4)))
    return states, loss, commands.ravel()


@partial(jax.jit, static_argnames=("learned",))
def batch_rollout(params, gain, states, goals, disturbance, cart_mass, pole_mass, *, learned):
    return jax.vmap(lambda s, goal, pulse: rollout(
        params, gain, s, goal, pulse, cart_mass, pole_mass, learned
    ))(states, goals, disturbance)
