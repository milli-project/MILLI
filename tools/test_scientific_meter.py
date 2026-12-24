"""S16. The training camera and the registered Cycles scene use the same two-pad indication."""

import unittest
from engine.milli_scientific.workcells.expanded.multimeter import Instrument


class Panel:
    indicate = Instrument.indicate
    active = Instrument.active

    def read(self, m, d):
        return self.contacts

    def drive(self, red, black, miss=0.0):
        self.contacts = {"correct0": red, "correct1": black, "miss1": miss}
        return self.active(None, None)


def pattern(chars):
    return {
        f"segment/meter/{i}{segment}" for i, ls in enumerate(chars) for segment in ls
    }


class Meter(unittest.TestCase):
    def test_disconnected_or_misdirected(self):
        instrument = Panel()
        expected = pattern(("", "abcdef", "def", "")) | {"blank/meter/decimal"}
        for a, b, c in [
            (0, 0, 0),
            (0.65, 0, 0.41),
            (0, 0.65, 0),
            (0.06, 0.65, 0),
            (0.65, 0.06, 0),
        ]:
            with self.subTest(a=a, b=b, c=c):
                self.assertEqual(instrument.drive(a, b, c), expected)

    def test_transition_both_directions(self):
        instrument = Panel()
        q = instrument.drive(0.29, 0)
        self.assertEqual(
            instrument.drive(0.29, 0.310), pattern(("abcdef",) * 3 + ("bcfg",))
        )
        self.assertEqual(instrument.drive(0.29, 0), q)


if __name__ == "__main__":
    unittest.main()
