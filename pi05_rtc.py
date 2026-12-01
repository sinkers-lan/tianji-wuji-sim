"""Align absolute-radian action chunks using the Wuji deployment RTC protocol."""

import numpy as np


def command_plan(actions, previous, lower, upper, rate_limit, start=0):
    """Project the remaining policy targets through the same limits as execution."""
    plan = np.clip(actions, lower, upper)
    if rate_limit:
        arm_step = np.deg2rad(0.375)
        hand_step = 0.015
        for target in plan[start:]:
            arm_delta = target[:7] - previous[:7]
            scale = arm_step / max(arm_step, np.max(np.abs(arm_delta)))
            target[:7] = previous[:7] + arm_delta * scale
            target[7:] = np.clip(target[7:], previous[7:] - hand_step, previous[7:] + hand_step)
            previous = target
    return plan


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
