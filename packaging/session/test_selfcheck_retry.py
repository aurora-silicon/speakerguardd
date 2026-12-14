#!/usr/bin/env python3
"""Tests of the self-check's one retry of a switch test that lost only its
own streams (speakerguardd#401).

    python3 -I packaging/session/test_selfcheck_retry.py
"""
import importlib.machinery
import importlib.util
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
_loader = importlib.machinery.SourceFileLoader("sgsc", os.path.join(HERE, "speakerguardd-selfcheck"))
_spec = importlib.util.spec_from_loader("sgsc", _loader)
sgsc = importlib.util.module_from_spec(_spec)
_loader.exec_module(sgsc)


class Retry(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self._once = sgsc._check_sense_once
        self._settle = sgsc.STREAM_RETRY_SETTLE_S
        sgsc.STREAM_RETRY_SETTLE_S = 0

    def tearDown(self):
        sgsc._check_sense_once = self._once
        sgsc.STREAM_RETRY_SETTLE_S = self._settle

    def script(self, *outcomes):
        def once(ctl, idx, card, devs, w, runs, widths=None):
            self.calls.append(dict(runs))
            out = outcomes[len(self.calls) - 1]
            if isinstance(out, Exception):
                runs["partial"] = True
                raise out
            runs["baseline"] = "ok"
            return out
        sgsc._check_sense_once = once

    def test_stream_lost_once_then_pass(self):
        self.script(sgsc.StreamLost("sense capture failed: sense capture ended"), ([], "S24_LE"))
        runs = {}
        self.assertEqual(sgsc.check_sense(None, 1, "c", (0, 1), {}, runs), ([], "S24_LE"))
        self.assertEqual(len(self.calls), 2)
        # the retry starts from empty runs, not the lost attempt's partial data
        self.assertEqual(self.calls[1], {})
        self.assertEqual(runs, {"baseline": "ok"})

    def test_stream_lost_twice_fails(self):
        self.script(sgsc.StreamLost("first"), sgsc.StreamLost("second"))
        with self.assertRaises(sgsc.StreamLost) as cm:
            sgsc.check_sense(None, 1, "c", (0, 1), {}, {})
        self.assertIn("second", str(cm.exception))
        self.assertEqual(len(self.calls), 2)

    def test_wiring_refusal_is_not_retried(self):
        self.script(sgsc.wiring.Refused("sense PCM hw_params do not match"))
        with self.assertRaises(sgsc.wiring.Refused):
            sgsc.check_sense(None, 1, "c", (0, 1), {}, {})
        self.assertEqual(len(self.calls), 1)

    def test_wiring_errors_are_not_retried(self):
        errs = (["L VSENSE: the map has its V on channel 0, which went quiet in captures [1]"], "S24_LE")
        self.script(errs)
        self.assertEqual(sgsc.check_sense(None, 1, "c", (0, 1), {}, {}), errs)
        self.assertEqual(len(self.calls), 1)

    def test_stream_lost_is_a_refusal(self):
        # every caller that fails closed on Refused fails closed on StreamLost
        self.assertTrue(issubclass(sgsc.StreamLost, sgsc.wiring.Refused))

    def test_holders_of_a_missing_node(self):
        self.assertEqual(sgsc.pcm_holders(99, 99, "c"), [])


if __name__ == "__main__":
    unittest.main()
