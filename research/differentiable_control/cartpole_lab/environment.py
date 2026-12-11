"""Toy cart-pole, SI units, angle zero = upright. No hardware or ROS interfaces."""
import jax
import jax.numpy as jnp

DT = 0.02
FORCE_MAX = 10.0
# Teaching example parameters, not taken from any robot.
M, m, l, g = 1.0, 0.1, 0.5, 9.81


def derivative(s, force):
    x, v, theta, w = s
    sn, cs = jnp.sin(theta), jnp.cos(theta)
    a = (force + m*l*sn*w*w - m*g*sn*cs)/(M + m*sn*sn)
    alpha = (g*sn - cs*a)/l
    return jnp.stack([v, a, w, alpha])


def step(s, force):
    k1 = derivative(s, force)
    k2 = derivative(s + DT*k1/2, force)
    k3 = derivative(s + DT*k2/2, force)
    k4 = derivative(s + DT*k3, force)
    return s + DT*(k1 + 2*k2 + 2*k3 + k4)/6


def cost(s, force):
    return jnp.sum(jnp.asarray([1.0, 0.2, 12.0, 0.4])*s*s) + 0.01*force**2


def initial_states(key, count):
    return jax.random.uniform(key, (count, 4), minval=-1., maxval=1.) * jnp.asarray([0.15, 0.1, 0.10, 0.15])
