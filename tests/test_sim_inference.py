import os
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from concurrent.futures import Future

import numpy as np

from sim_inference import load_control, run_shared


class InlinePool:
    def __init__(self, **kw):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    def submit(self, fn, *args):
        result = Future()
        result.set_result(fn(*args))
        return result


@unittest.skipUnless((Path(os.getenv("ROBOT_INFERENCE_ROOT", "~/robot-inference")).expanduser()
                      / "control/loop.py").exists(), "requires robot-inference")
class TestShared(unittest.TestCase):
    def simulate(self, **kwargs):
        self.calls, self.writes, self.records = [], [], []
        args = SimpleNamespace(**dict(dict(steps=14, no_rtc=False, replan_ms=100,
                                           freeze=0, curve=1), **kwargs))
        main = threading.get_ident()

        def observe():
            self.assertEqual(main, threading.get_ident())
            return {"observation/state": np.zeros(27)}

        def infer(obs, tick, kind):
            self.calls.append((tick, kind, obs.get("rtc")))
            rows = np.zeros((50, 27))
            rows[:, :2] = np.deg2rad([9, 3])
            rows[:, 7] = 2
            rows[:, 8] = np.arange(50)*0.01 + tick/100
            return rows

        return run_shared(args=args, limits=np.tile([-1., 1.], (27, 1)), first_obs=observe(),
                          observe=observe, measure=lambda: np.zeros(27), infer=infer,
                          dispatch=lambda q, dt: self.writes.append((q, dt)),
                          record=lambda *v: self.records.append(v), hz=30, close_pending=lambda: None)

    @patch("sim_inference.ThreadPoolExecutor", InlinePool)
    def test_shared(self):
        stats = self.simulate()
        self.assertEqual(stats.writes, 42)
        self.assertEqual([t for t, *_ in self.calls], [0, 0, 3, 6, 9, 12])
        self.assertIsNone(self.calls[0][2])
        np.testing.assert_allclose(self.calls[2][2]["prefix"][0, :2], np.deg2rad([6, 2]))
        self.assertEqual(sum(self.calls[2][2]["weights"] == 1), 3)
        self.assertEqual(sum(self.calls[3][2]["weights"] == 1), 1)
        self.assertEqual(self.records[4][:3], (4, 2, 1))
        self.assertAlmostEqual(self.records[4][3][8], .04)
        for i,(q,dt) in enumerate(self.writes[:3], 1):
            np.testing.assert_allclose(np.rad2deg(q[:2]), [.5*i, i/6])
            self.assertAlmostEqual(q[7], i/3)
            self.assertAlmostEqual(dt, 1/90)

    @patch("sim_inference.ThreadPoolExecutor", InlinePool)
    def test_without_guidance(self):
        self.simulate(no_rtc=True, replan_ms=150)
        self.assertEqual([t for t, *_ in self.calls], [0, 5, 10])
        self.assertTrue(all(v is None for _, _, v in self.calls))
        self.assertEqual(self.records[6][:3], (6, 1, 1))

    def test_real_worker(self):
        self.assertEqual(self.simulate(steps=6).completed, 6)
        self.assertEqual(self.calls[2][0], 3)

    def test_preview(self):
        self.assertEqual(self.simulate(steps=0).writes, 0)
        self.assertEqual(len(self.calls), 1)
