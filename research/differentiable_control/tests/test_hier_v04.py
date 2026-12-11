import jax
import jax.numpy as jnp
import numpy as np
from cartpole_lab import lqr
from cartpole_hier_v04 import benchmark as b


def test_goal_equilibrium():
    goal = jnp.asarray(.2)
    s = jnp.array([goal, 0., 0., 0.])
    k = lqr.gain()
    p = b.initialize(jax.random.PRNGKey(1))
    assert abs(float(b.low_level(k, s, goal))) < 1e-7
    assert float(b.rollout(p, k, s, goal, 4)[0]) < 1e-7


def test_initial_policy_matches_baseline():
    k = lqr.gain()
    p = b.initialize(jax.random.PRNGKey(2))
    t = b.sample_tasks(jax.random.PRNGKey(3), 6)
    for learned, fixed in zip(b.batch_metrics(p,k,t,4), b.batch_metrics(p,k,t,4,False)):
        np.testing.assert_allclose(learned, fixed, atol=1e-6, rtol=1e-6)


def test_reference_offset_bound():
    p = b.initialize(jax.random.PRNGKey(4))
    p["w2"] = jnp.full_like(p["w2"], 100.)
    s, goals = b.sample_tasks(jax.random.PRNGKey(5), 16)
    refs = jax.vmap(lambda x,g: b.cart_reference(p,x,g))(s,goals)
    assert np.max(np.abs(np.asarray(refs-goals))) <= b.REFERENCE_OFFSET+1e-6


def test_gradient_through_fixed_lqr():
    k = lqr.gain()
    p = b.initialize(jax.random.PRNGKey(6))
    s = jnp.array([.02,.01,.03,.01]); goal = jnp.asarray(.3)
    def f(x):
        return b.rollout({**p,"b2":x}, k,s,goal,5)[0]
    x = jnp.asarray(.03)
    exact = float(jax.grad(f)(x))
    eps = .001
    diff = float((f(x+eps)-f(x-eps))/(2*eps))
    assert np.isfinite(exact) and abs(exact)>1e-5
    np.testing.assert_allclose(exact,diff,rtol=.03,atol=1e-5)
    assert np.all(np.asarray(jax.grad(lambda gain: b.rollout(p,gain,s,goal,4)[0])(k)) == 0)


def test_seed_reproducibility():
    key = jax.random.PRNGKey(99)
    for a,c in zip(b.sample_tasks(key,8),b.sample_tasks(key,8)):
        np.testing.assert_array_equal(a,c)
