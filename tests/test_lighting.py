"""Tests for controllers/ur5e_controller/lighting.py (SPEC W6), without Webots.

Run from the repo root:
    .venv/bin/python3 -m unittest discover tests -v
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from controllers.ur5e_controller.experiment.lighting import Lighting  # noqa: E402


class FakeField:
    """Stands in for every Webots field type (getSFFloat, setSFColor, ...)."""
    def __init__(self, value):
        self.value = value
        self.writes = 0

    def __getattr__(self, name):
        if name.startswith("getSF"):
            return lambda: self.value
        if name.startswith("setSF"):
            return self._set
        raise AttributeError(name)

    def _set(self, value):
        self.value = value
        self.writes += 1


class FakeNode:
    def __init__(self, **fields):
        self.fields = {k: FakeField(v) for k, v in fields.items()}

    def getField(self, name):
        return self.fields.get(name)


class FakeSupervisor:
    def __init__(self, nodes):
        self.nodes = nodes

    def getFromDef(self, name):
        return self.nodes.get(name)


class LightingTest(unittest.TestCase):
    def setUp(self):
        self.light = FakeNode(intensity=0.5, direction=[0, 0, -1], color=[1, 1, 1],
                              castShadows=False, on=True)
        self.bg = FakeNode(luminosity=1.0)
        self.lighting = Lighting(FakeSupervisor({"LIGHT": self.light, "BACKGROUND": self.bg}))

    def values(self):
        return self.light.fields["intensity"].value, self.bg.fields["luminosity"].value

    def test_starts_at_level_one(self):
        self.assertEqual(self.lighting.level(), 1.0)
        self.assertEqual(self.values(), (0.5, 1.0))

    def test_set_level_light_only_by_default(self):
        self.lighting.set_level(2)
        self.assertEqual(self.values(), (1.0, 1.0))      # background untouched (it wipes the ink)

    def test_set_level_scales_both(self):
        self.lighting = Lighting(FakeSupervisor({"LIGHT": self.light, "BACKGROUND": self.bg}),
                                 scale_background=True)
        self.lighting.set_level(2)
        self.assertEqual(self.values(), (1.0, 2.0))
        self.lighting.set_level(0.25)
        self.assertEqual(self.values(), (0.125, 0.25))   # relative to the world values, not cumulative
        self.assertEqual(self.lighting.level(), 0.25)

    def test_set_separately(self):
        self.lighting.set(intensity=0.0)
        self.assertEqual(self.values(), (0.0, 1.0))
        self.assertIsNone(self.lighting.level())
        got = self.lighting.get()
        self.assertEqual((got["level"], got["intensity"], got["luminosity"]), (None, 0.0, 1.0))

    def test_set_light_and_reset(self):
        self.lighting.set_level(0.5)
        self.lighting.set_light(color=[1, 0.6, 0.3], direction=[1, 0, -1], castShadows=1)
        f = self.light.fields
        self.assertEqual(f["color"].value, [1.0, 0.6, 0.3])
        self.assertEqual(f["direction"].value, [1.0, 0.0, -1.0])
        self.assertIs(f["castShadows"].value, True)

        self.lighting.reset()
        self.assertEqual(f["color"].value, [1, 1, 1])
        self.assertEqual(f["direction"].value, [0, 0, -1])
        self.assertIs(f["castShadows"].value, False)
        self.assertEqual(self.values(), (0.5, 1.0))
        self.assertEqual(self.lighting.level(), 1.0)
        self.assertEqual(self.bg.fields["luminosity"].writes, 0)   # background never written

    def test_set_condition(self):
        self.lighting.set_condition("warm")
        self.assertEqual(self.light.fields["color"].value, [1.0, 0.6, 0.3])
        self.assertEqual(self.values(), (0.5, 1.0))

        self.lighting.set_condition("level_0.25")
        self.assertEqual(self.values(), (0.125, 1.0))
        self.assertEqual(self.light.fields["color"].value, [1, 1, 1])

        with self.assertRaises(ValueError):
            self.lighting.set_condition("unknown")

    def test_set_light_bad_values(self):
        for bad in ({"intensity": 1.0}, {"colour": [1, 1, 1]}, {"color": [2, 0, 0]},
                    {"direction": [0, -1]}):
            with self.assertRaises(ValueError, msg=bad):
                self.lighting.set_light(**bad)

    def test_negative_rejected(self):
        with self.assertRaises(ValueError):
            self.lighting.set_level(-1)
        with self.assertRaises(ValueError):
            self.lighting.set(luminosity=-0.1)
        self.assertEqual(self.values(), (0.5, 1.0))

    def test_missing_def(self):
        with self.assertRaises(LookupError):
            Lighting(FakeSupervisor({"LIGHT": self.light}))


if __name__ == "__main__":
    unittest.main()
