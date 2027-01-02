"""State machine tests with no robot connections."""

import unittest
from unittest.mock import patch
from xsquare_data.wheeled import cycle


class Test(unittest.TestCase):
    def run_case(self, initial=True, fault="", *, record=True):
        s = dict(
            available=True,
            powerOK=True,
            held=False,
            masterReady=False,
            zero=True,
            bound=True,
            active=initial,
            idle=not initial,
            homing=0,
            mode=2,
            code=[3, 3, 0],
        )
        self.ops = []
        if fault == "sdk":
            s["code"] = [5, 3, 0]
        if fault == "power":
            s["powerOK"] = False
        if fault == "feedback":
            s["code"] = []
        if fault == "mode":
            s["mode"] = 1

        def send(cmd):
            self.ops.append(cmd)
            if cmd == "masterHome":
                s["held"] = fault != "nohold"
                return
            if cmd == "gravity":
                s["masterReady"] = fault != "locked"
                return
            on = cmd == "enable"
            s.update(active=on, idle=not on)
            if on and fault != "nohome":
                s["homing"] += 1

        def robot(cmd, *args):
            self.ops.append(cmd)
            if cmd == "record":
                if fault == "late":
                    s["masterReady"] = False
                return dict(active=True, episode="unique")
            return dict(
                active=False,
                issues=["姿态偏移"] if fault == "drift" else [],
                home="关节偏离零位" if fault == "motion" else "",
            )

        with (
            patch("xsquare_data.wheeled.cycle.time.sleep"),
            patch("xsquare_data.wheeled.cycle.time.monotonic", side_effect=range(500)),
        ):
            return cycle.cycle(
                "test",
                lambda: s,
                robot,
                send,
                lambda _: None,
                lambda: fault != "offline",
                record=record,
            )

    def test_restart(self):
        self.assertTrue(self.run_case()["active"])
        self.assertEqual(
            self.ops,
            [
                "prepare",
                "disable",
                "masterHome",
                "enable",
                "gravity",
                "status",
                "record",
            ],
        )

    def test_home_without_recording(self):
        self.run_case(record=False)
        self.assertEqual(self.ops, ["prepare", "disable", "masterHome", "enable", "gravity", "status"])

    def test_idle(self):
        self.assertTrue(self.run_case(False)["active"])
        self.assertNotIn("disable", self.ops)

    def test_blocked(self):
        for fault in ("sdk", "power", "feedback"):
            with self.assertRaises(ValueError):
                self.run_case(fault=fault)
            self.assertEqual(self.ops, [])

    def test_late(self):
        with self.assertRaises(ValueError):
            self.run_case(fault="late")
        self.assertEqual(self.ops[-2:], ["record", "interrupt"])

    def test_errors(self):
        for error in [
            "locked",
            "mode",
            "nohold",
            "nohome",
            "drift",
            "motion",
            "offline",
        ]:
            with self.subTest(error=error):
                with self.assertRaises(ValueError):
                    self.run_case(fault=error)
                self.assertNotIn("record", self.ops)


if __name__ == "__main__":
    unittest.main()
