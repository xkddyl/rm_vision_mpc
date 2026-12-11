"""BPTT teaching experiment. Simulation-only policy; fixed LQR comparison."""
import argparse
import json
from pathlib import Path
import time
import jax
import jax.numpy as jnp
import numpy as np
from .environment import step, cost, initial_states
from . import policy, lqr


def rollout(action, initial, horizon):
    def body(s, _):
        u = action(s)
        return step(s, u), cost(s, u)
    last, costs = jax.lax.scan(body, initial, None, length=horizon)
    return jnp.mean(costs) + cost(last, 0.)/horizon


def objective(params, states, horizon):
    return jnp.mean(jax.vmap(lambda s: rollout(lambda x: policy.action(params, x), s, horizon))(states))


def optimize(cfg):
    seed, batch, horizon, epochs = (int(cfg[k]) for k in ('seed','batch','horizon','epochs'))
    lr = float(cfg['learning_rate'])
    if min(batch, horizon, epochs) <= 0 or lr <= 0:
        raise ValueError('positive configuration required')
    key = jax.random.PRNGKey(seed)
    key, init_key, val_key = jax.random.split(key, 3)
    params = policy.initialize(init_key)
    # Pure JAX Adam; no dependency on Flax or Optax in this version.
    m = jax.tree.map(jnp.zeros_like, params)
    v = jax.tree.map(jnp.zeros_like, params)
    validation = initial_states(val_key, 64)
    loss = jax.jit(lambda p, s: objective(p, s, horizon))
    grad = jax.jit(jax.value_and_grad(lambda p, s: objective(p, s, horizon)))
    initial = float(loss(params, validation))
    history = []
    best, best_loss = params, initial
    started = time.monotonic()
    for i in range(1, epochs+1):
        key, sample_key = jax.random.split(key)
        value, grads = grad(params, initial_states(sample_key, batch))
        if not np.isfinite(float(value)) or not all(np.all(np.isfinite(np.asarray(x))) for x in jax.tree.leaves(grads)):
            raise FloatingPointError('non-finite loss/gradient')
        norm = jnp.sqrt(sum(jnp.sum(x*x) for x in jax.tree.leaves(grads)))
        grads = jax.tree.map(lambda x: x*jnp.minimum(1., 1./(norm+1e-8)), grads)
        m = jax.tree.map(lambda a, b: .9*a+.1*b, m, grads)
        v = jax.tree.map(lambda a, b: .999*a+.001*b*b, v, grads)
        params = jax.tree.map(lambda p,a,b: p-lr*(a/(1-.9**i))/(jnp.sqrt(b/(1-.999**i))+1e-8), params,m,v)
        score = float(loss(params, validation))
        if not np.isfinite(score):
            raise FloatingPointError('non-finite validation loss')
        history.append({'epoch':i, 'train_loss':float(value), 'validation_loss':score})
        if score < best_loss:
            best,best_loss=params,score
    k = lqr.gain()
    baseline = float(jax.jit(lambda s: jnp.mean(jax.vmap(lambda x: rollout(lambda y: lqr.action(k,y),x,horizon))(s)))(validation))
    return best, history, {'initial_loss':initial,'best_validation_loss':best_loss,'lqr_validation_loss':baseline,'elapsed_s':time.monotonic()-started,'device':str(jax.devices()[0]),'config':cfg}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    cfg = json.loads(args.config.read_text())
    args.output.mkdir(parents=True, exist_ok=False)
    params, history, report = optimize(cfg)
    checkpoint = args.output/'policy.npz'
    np.savez(checkpoint, **{k:np.asarray(v) for k,v in params.items()})
    with np.load(checkpoint, allow_pickle=False) as data:
        restored = {k:jnp.asarray(data[k]) for k in params}
    report['checkpoint_roundtrip'] = bool(all(np.array_equal(np.asarray(params[k]),np.asarray(restored[k])) for k in params))
    (args.output/'metrics.json').write_text(json.dumps(report,indent=2)+'\n')
    (args.output/'history.json').write_text(json.dumps(history,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    if not report['checkpoint_roundtrip']:
        raise SystemExit('checkpoint verification failed')

if __name__ == '__main__':
    main()
