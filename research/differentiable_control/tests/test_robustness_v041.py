import jax
import jax.numpy as jnp
import numpy as np
import pytest

from cartpole_hier_v04 import benchmark as v04
from cartpole_lab import environment as env, lqr
from cartpole_robustness_v041 import protocol as p, results
from cartpole_robustness_v041.evaluate import load_policy


def test_nominal_rk4_matches_v04_and_mass_perturbs_plant():
    for state, force in ((jnp.zeros(4), 1.0), (jnp.array([.1, -.2, .2, .3]), -2.0)):
        nominal = p.plant_step(state, force, env.M, env.m)
        np.testing.assert_array_equal(nominal, env.step(state, force))
        assert not np.allclose(p.plant_step(state, force, 1.5, env.m), nominal)
    state = jnp.array([.1, -.2, .2, .3])
    assert not np.allclose(p.plant_step(state, -2.0, env.M, .2), env.step(state, -2.0))


@pytest.mark.parametrize("learned", [False, True])
def test_rollout_score_and_terminal_state_match_v04(learned):
    params = v04.initialize(jax.random.PRNGKey(7))
    params["b2"] = jnp.asarray(.25)
    gain = lqr.gain()
    state, goal = jnp.array([.12, -.08, .06, .04]), jnp.asarray(-.33)
    old = v04.rollout(params, gain, state, goal, 20, learned=learned)
    states, loss, commands = p.rollout(params, gain, state, goal, jnp.zeros(100), env.M, env.m, learned)
    np.testing.assert_allclose([loss, abs(states[-1, 0] - goal)], old[:2], rtol=1e-6, atol=1e-7)
    np.testing.assert_array_equal(states[0], state)
    assert commands.shape == (100,)


def test_matched_tasks_and_pulse_timing():
    nominal = p.tasks(p.SCENARIOS[1])
    scenario = next(s for s in p.SCENARIOS if s.name == "cart_pulse")
    states, goals, disturbance, signs = p.tasks(scenario)
    np.testing.assert_array_equal(states, nominal[0])
    np.testing.assert_array_equal(goals, nominal[1])
    np.testing.assert_array_equal(disturbance[:, 30:40], np.repeat(5 * signs[:, None], 10, axis=1))
    assert not np.any(disturbance[:, :30]) and not np.any(disturbance[:, 40:])

    gain = lqr.gain()
    params = v04.initialize(jax.random.PRNGKey(7))
    states, _, commands = p.rollout(params, gain, jnp.zeros(4), jnp.asarray(0.),
                                    jnp.array([0., 5., 0., 0., 0.]), env.M, env.m, False)
    np.testing.assert_array_equal(states[1], np.zeros(4))
    assert commands[1] == 0
    np.testing.assert_allclose(states[2], env.step(states[1], 5.), atol=1e-7)


def test_evaluation_freezes_policy_and_lqr():
    params = v04.initialize(jax.random.PRNGKey(7))
    gain = lqr.gain()
    def score(policy, k):
        return p.rollout(policy, k, jnp.array([.1, .02, .03, .01]), jnp.asarray(.25),
                         jnp.zeros(p.v04.HOLD), env.M, env.m, True)[1]
    gradients = jax.grad(score, argnums=(0, 1))(params, gain)
    assert all(np.count_nonzero(np.asarray(g)) == 0 for g in jax.tree.leaves(gradients))


def test_failure_includes_initial_and_nonfinite_and_keeps_finite_losses():
    states = np.zeros((4, 3, 4))
    states[0, 0, 2] = .26
    states[1, 1, 0] = 2.5
    states[2, 2, 1] = np.nan
    metrics = results.episode_metrics((states, np.array([1., 1., np.nan, 1.]), np.zeros((4, 2))), np.zeros(4))
    np.testing.assert_array_equal(metrics["first_failure_step"], [0, 1, 2, -1])
    np.testing.assert_array_equal(metrics["nonfinite"], [False, False, True, False])
    np.testing.assert_array_equal(np.isfinite(metrics["loss"]), [True, True, False, True])
    np.testing.assert_allclose(results.curve(states, np.zeros(4), metrics)["cumulative_failure_rate"], [.25, .5, .75])


def test_bootstrap_resamples_matched_tasks_and_reports_missing_pairs():
    delta = np.array([[1., 2., 3., np.nan], [-1., -2., -3., 4.]])
    stats = results.paired_bootstrap(delta)
    assert stats == {"mean": 0., "ci95": [0., 0.], "complete_tasks": 3, "excluded_tasks": 1}
    varied = results.paired_bootstrap(delta[:1])
    assert varied["mean"] == 2. and varied["ci95"][0] < 2. < varied["ci95"][1]


def test_checkpoint_rejects_wrong_shape_or_nonfinite_values(tmp_path):
    file = tmp_path / "policy.npz"
    params = v04.initialize(jax.random.PRNGKey(7))
    np.savez(file, **params)
    for key, value in load_policy(file).items():
        np.testing.assert_array_equal(value, params[key])
    np.savez(file, **{**params, "b2": np.array([0.], dtype=np.float32)})
    with pytest.raises(ValueError, match="invalid b2"):
        load_policy(file)
    np.savez(file, **{**params, "b2": np.array(np.nan, dtype=np.float32)})
    with pytest.raises(ValueError, match="invalid b2"):
        load_policy(file)
