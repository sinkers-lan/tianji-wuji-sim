"""Align absolute-radian action chunks using the Wuji deployment RTC protocol."""

import numpy as np


def rtc_observation(observation, old_actions, elapsed, delay):
    """Express the remaining plan relative to the new observation's tick."""
    horizon = len(old_actions)
    if not 0 <= elapsed < horizon or not 0 <= delay < horizon - elapsed:
        raise ValueError("Previous chunk cannot cover the inference delay")
    overlap = horizon - elapsed
    prefix = np.zeros_like(old_actions)
    prefix[:overlap] = old_actions[elapsed:]
    weights = np.zeros(horizon, dtype=np.float32)
    weights[:delay] = 1
    weights[delay:overlap] = np.linspace(1, 0, overlap - delay + 1)[1:]
    return {**observation, "rtc": {"prefix": prefix, "weights": weights}}


def handoff(old_actions, new_actions, elapsed, arrival):
    """Keep committed ticks and blend into the new plan over three ticks."""
    old = old_actions[elapsed:]
    new = new_actions.copy()
    if not 0 <= arrival <= len(old) or arrival >= len(new):
        raise ValueError("Expired action chunk")
    new[:arrival] = old[:arrival]
    count = min(3, len(old) - arrival)
    if count:
        phase = np.arange(count, dtype=np.float32) / count
        weight = (phase**2 * (3 - 2 * phase))[:, None]
        sl = slice(arrival, arrival + count)
        new[sl] = old[sl] * (1 - weight) + new[sl] * weight
    return new
