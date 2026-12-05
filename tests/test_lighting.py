"""Tests for controllers/ur5e_controller/lighting.py (SPEC W6), without Webots.

Run from the repo root:
    .venv/bin/python3 -m unittest discover tests -v
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "controllers" / "ur5e_controller"))
from lighting import Lighting  # noqa: E402


class FakeField:
    def __init__(self, value):
        self.value = value

    def getSFFloat(self):
        return self.value

    def setSFFloat(self, value):
        self.value = value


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
        self.light = FakeNode(intensity=0.5)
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
        self.assertEqual(self.lighting.get(), {"level": None, "intensity": 0.0, "luminosity": 1.0})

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
