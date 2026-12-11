"""Tiny differentiable policy for cart-pole balancing only."""
import jax
import jax.numpy as jnp
from .environment import FORCE_MAX


def initialize(key):
    k1, k2 = jax.random.split(key)
    return dict(w1=jax.random.normal(k1, (4, 32))*0.15,
                b1=jnp.zeros(32), w2=jax.random.normal(k2, (32,))*0.15,
                b2=jnp.asarray(0.))


def action(params, state):
    hidden = jnp.tanh(state @ params['w1'] + params['b1'])
    return FORCE_MAX*jnp.tanh(hidden @ params['w2'] + params['b2'])
