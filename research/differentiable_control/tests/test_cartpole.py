import jax
import jax.numpy as jnp
import numpy as np
from cartpole_lab.environment import step, initial_states
from cartpole_lab import lqr, policy
from cartpole_lab.experiment import objective


def test_equilibrium():
    np.testing.assert_allclose(step(jnp.zeros(4),0.),0.,atol=1e-7)


def test_gradient_finite_difference():
    state=jnp.asarray([.1,.03,.04,.01]);u=jnp.asarray(.3);eps=.001
    f=lambda a:jnp.sum(step(state,a)**2)
    analytic=float(jax.grad(f)(u));numerical=float((f(u+eps)-f(u-eps))/(2*eps))
    np.testing.assert_allclose(analytic,numerical,rtol=.02,atol=1e-5)


def test_lqr_local_stability():
    a,b=jax.jacfwd(step,argnums=(0,1))(jnp.zeros(4),jnp.asarray(0.))
    k=lqr.gain()
    assert max(abs(np.linalg.eigvals(np.asarray(a)-np.outer(np.asarray(b),np.asarray(k)))))<1


def test_policy_gradient():
    params=policy.initialize(jax.random.PRNGKey(0))
    states=initial_states(jax.random.PRNGKey(1),4)
    g=jax.grad(lambda p:objective(p,states,12))(params)
    assert all(np.isfinite(np.asarray(x)).all() for x in jax.tree.leaves(g))
    assert sum(float(jnp.sum(x*x)) for x in jax.tree.leaves(g))>0
