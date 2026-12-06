"""Tests for controllers/ur5e_controller/turns.py (SPEC W5), without Webots.

A fake radio connects two TurnLinks the way Webots does: a message sent by
one robot reaches every other robot's Receiver on the channel, not its own.

Run from the repo root:
    .venv/bin/python3 -m unittest discover tests -v
"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "controllers" / "ur5e_controller"))
from turns import TurnLink, parse  # noqa: E402


class FakeRadio:
    def __init__(self):
        self.queues = {}          # robot name -> list of pending strings

    def broadcast(self, sender, text):
        for name, queue in self.queues.items():
            if name != sender:
                queue.append(text)


class FakeEmitter:
    def __init__(self, radio, name):
        self.radio, self.name = radio, name

    def send(self, text):
        self.radio.broadcast(self.name, text)


class FakeReceiver:
    def __init__(self, radio, name):
        self.queue = radio.queues.setdefault(name, [])

    def enable(self, timestep):
        pass

    def getQueueLength(self):
        return len(self.queue)

    def getString(self):
        return self.queue[0]

    def nextPacket(self):
        self.queue.pop(0)


class FakeRobot:
    def __init__(self, radio, name):
        self.devices = {"emitter": FakeEmitter(radio, name), "receiver": FakeReceiver(radio, name)}

    def getDevice(self, name):
        return self.devices[name]


class TurnsTest(unittest.TestCase):
    def setUp(self):
        self.radio = FakeRadio()
        self.a = TurnLink(FakeRobot(self.radio, "A"), "A", 16)
        self.b = TurnLink(FakeRobot(self.radio, "B"), "B", 16)

    def test_a_moves_first(self):
        self.assertTrue(self.a.my_turn)
        self.assertFalse(self.b.my_turn)

    def test_alternation(self):
        self.a.send_done(2, 1)
        self.assertFalse(self.a.my_turn)
        self.assertEqual(self.b.poll(), [("DONE", "A", 0, 2, 1)])
        self.assertTrue(self.b.my_turn)

        self.b.send_done(0, 0)
        self.assertEqual(self.a.poll(), [("DONE", "B", 0, 0, 0)])
        self.assertTrue(self.a.my_turn)
        self.assertFalse(self.b.my_turn)
        self.assertEqual(self.a.moves, [("A", 2, 1), ("B", 0, 0)])
        self.assertEqual(self.b.moves, [("A", 2, 1), ("B", 0, 0)])

    def test_own_message_not_received(self):
        self.a.send_done(1, 1)
        self.assertEqual(self.a.poll(), [])

    def test_over(self):
        self.a.send_done(1, 1)
        self.b.poll()
        self.b.send_over("O")
        self.assertTrue(self.b.game_over)
        self.assertEqual(self.a.poll(), [("OVER", "O")])
        self.assertTrue(self.a.game_over)
        self.assertEqual(self.a.result, "O")
        self.assertFalse(self.a.my_turn)

    def test_unknown_message_ignored(self):
        self.radio.broadcast("B", "HELLO")
        self.assertEqual(self.a.poll(), [])
        self.assertTrue(self.a.my_turn)

    def test_parse(self):
        self.assertEqual(parse("DONE B 3 0 2"), ("DONE", "B", 3, 0, 2))
        self.assertEqual(parse("OVER draw"), ("OVER", "draw"))
        for bad in ("DONE A 0 01 1", "DONE A 0 3 1", "DONE C 0 1 1",
                    "DONE A -1 1 1", "OVER Z", "", "DONE A 1"):
            self.assertIsNone(parse(bad), bad)

    def test_duplicate_move_does_not_grant_an_extra_turn(self):
        self.a.send_done(0, 0)
        self.b.poll()
        self.b.send_done(0, 1)
        self.a.poll()
        self.a.send_done(1, 0)

        self.radio.broadcast("B", "DONE B 0 0 1")
        self.assertEqual(self.a.poll(), [])
        self.assertFalse(self.a.my_turn)
        self.assertEqual(self.a.expected_opponent_move, 1)

    def test_cannot_send_done_without_turn(self):
        with self.assertRaises(RuntimeError):
            self.b.send_done(0, 0)

    def test_bad_arguments(self):
        with self.assertRaises(ValueError):
            self.a.send_over("win")
        with self.assertRaises(ValueError):
            TurnLink(FakeRobot(self.radio, "C"), "C", 16)


if __name__ == "__main__":
    unittest.main()
