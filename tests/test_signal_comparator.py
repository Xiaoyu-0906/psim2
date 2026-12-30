"""The traffic light comparison must also have evidence when no vehicles departed."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("sumotest", HERE / "tools/sumotest.py")
sumotest = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(sumotest)


class ObservationComparison(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for side in ("S", "P"):
            (self.root / side).mkdir()

    def compare(self, a, b):
        for side, body in (("S", a), ("P", b)):
            (self.root / side / "observed-tls.xml").write_text(f"<tlsStates>{body}</tlsStates>")
        return sumotest.compare_switches(self.root)

    def test_compare_each_signal_at_each_time(self):
        a = '<tlsState time="0.00" id="A" phase="0" programID="day" state="Gr" name="go"/>'
        b = '<tlsState time="0.00" id="B" phase="0" programID="day" state="rG"/>'
        c = a.replace("0.00", "4.00").replace("day", "night")
        self.assertEqual(self.compare(a + b + c, b + a + c), 3)
        for changed in (a, a + a + b + c, a + b + c + a,
                        (a + b + c).replace("night", "rain"),
                        (a + b + c).replace("4.00", "4.01"),
                        (a + b + c).replace("Gr", "GG"),
                        (a + b + c).replace('phase="0"', 'phase="1"'),
                        (a + b + c).replace(' name="go"', "")):
            with self.assertRaises(ValueError):
                self.compare(a + b + c, changed)
        with self.assertRaisesRegex(ValueError, "no signal states"):
            self.compare("", "")


if __name__ == "__main__":
    unittest.main()
