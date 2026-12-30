"""Isaac adapter for robot-inference. No hardware or DAgger session imports."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from time import perf_counter
import os
import sys

import numpy as np


def load_control(hz):
    """Load the same model-rate-specific loop as the resident inference process."""
    root = Path(os.environ.get('ROBOT_INFERENCE_ROOT', '~/robot-inference')).expanduser().resolve()
    if not (root / 'control/loop.py').is_file():
        raise RuntimeError(f'Missing {root}/control/loop.py. Set ROBOT_INFERENCE_ROOT to your robot-inference checkout.')
    for key in ('config', 'control'):
        mod = sys.modules.get(key)
        if mod is not None and Path(getattr(mod, '__file__', '') or '.').resolve().parent != root / key:
            raise RuntimeError(f'Conflicting module {key} loaded before robot-inference')
    previous = os.environ.get('ROBOT_ACTION_HZ')
    os.environ['ROBOT_ACTION_HZ'] = str(hz)
    sys.path.insert(0, str(root))
    try:
        from control import loop, rtc
    finally:
        sys.path.pop(0)
        if previous is None:
            del os.environ['ROBOT_ACTION_HZ']
        else:
            os.environ['ROBOT_ACTION_HZ'] = previous
    if loop.CONTROL_HZ != hz or loop.HARDWARE_HZ != hz * loop.HARDWARE_STEPS:
        raise RuntimeError('Incompatible control clock. Restart the simulation for this model rate.')
    return loop, rtc


def split(q):
    q = np.asarray(q, dtype=np.float64)
    return dict(right_arm=np.rad2deg(q[..., :7]), right_hand=q[..., 7:].copy())


def radians(data):
    return np.concatenate((np.deg2rad(data['right_arm']), data['right_hand']), axis=-1)


class SimClock:
    """Each completed dispatch advances the physics timeline by one period."""
    def __init__(self, hz):
        self.writes = 0
        self.hz = hz

    def monotonic(self):
        return self.writes / self.hz

    def sleep(self, seconds):
        if seconds > 1e-8:
            raise RuntimeError('Unexpected gap in the physics dispatch clock')


def run_shared(*, args, limits, first_obs, observe, measure, infer, dispatch,
               record, hz, close_pending):
    loop, rtc = load_control(hz)
    clock = SimClock(loop.HARDWARE_HZ)
    stats = loop.ControlStats()
    bounds = dict(right_arm=np.rad2deg(limits[:7].astype(float)),
                  right_hand=limits[7:].astype(float))
    initial = split(first_obs['observation/state'])
    # PhysX can report a small solver overshoot just outside the joint stops.
    for key in initial:
        initial[key] = np.clip(initial[key], *bounds[key].T)
    enabled = not args.no_rtc
    plan = split(infer(first_obs, 0, 'initial'))
    if not args.steps:
        return stats

    def payload(obs, projected, frame, delay):
        if not enabled:
            return obs
        guide = rtc.prefix_for(radians(projected), frame, args.freeze or delay)
        guide['weights'] **= args.curve
        return dict(obs, rtc=guide)

    if enabled and args.steps > 1:
        prior = loop.project_remaining(plan, 0, initial, bounds, {})
        infer(payload(first_obs, prior, 0, loop.INITIAL_DELAY_TICKS), 0, 'warmup')

    def predict(obs, projected, frame, delay, chunk, stamp):
        start = perf_counter()
        result = infer(payload(obs, projected, frame, delay), round(stamp * hz),
                       'rtc' if enabled else 'replan')
        return split(result), perf_counter() - start

    def write(command):
        dispatch(radians(command), 1 / clock.hz)
        clock.writes += 1

    pending = None
    with ThreadPoolExecutor(max_workers=1) as pool:
        def submit(fn, policy, measured, *params):
            nonlocal pending
            # Only the main thread touches Isaac. Freeze the capture time for
            # request_next even if its worker starts after another dispatch.
            stamp = clock.monotonic()
            images = observe()
            snapshot = replace(policy, observation=lambda _: (images, (stamp, stamp)))
            frozen = SimpleNamespace(monotonic=lambda: stamp)
            pending = pool.submit(fn, snapshot, measured, *params[:-1], frozen)
            return pending

        def after_tick(step, _):
            # Trace indices include the optional warmup, loop plans start at 1.
            index = step.plan - 1 + int(enabled and step.plan > 1)
            record(step.index, index, step.frame, radians(step.target), radians(step.command))

        try:
            loop.run_control_loop(
                args.steps, initial, plan, (0., 0.), bounds,
                loop.Robot(lambda: split(measure()), lambda: None, lambda *_: None, write),
                stats, policy=loop.Policy(submit, observe, predict),
                # Guard against rounding at integral multiples of 100 ms.
                replan_seconds=args.replan_ms / 1000 - 1e-12,
                after_tick=after_tick, clock=clock)
            if pending is not None:
                pending.result()
        except BaseException:
            if pending is not None and not pending.done():
                close_pending()
            raise
    return stats
