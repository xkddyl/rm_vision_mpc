"""Fixed local LQR baseline for the teaching cart-pole."""
import jax
import jax.numpy as jnp
import numpy as np
from scipy.linalg import solve_discrete_are
from .environment import step, FORCE_MAX


def gain():
    a, b = jax.jacfwd(step, argnums=(0, 1))(jnp.zeros(4), jnp.asarray(0.))
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float).reshape(4, 1)
    q, r = np.diag([1., .2, 12., .4]), np.array([[.01]])
    p = solve_discrete_are(a, b, q, r)
    k = np.linalg.solve(r+b.T@p@b, b.T@p@a)
    return jnp.asarray(k.ravel())


def action(k, state):
    return jnp.clip(-jnp.dot(k, state), -FORCE_MAX, FORCE_MAX)
