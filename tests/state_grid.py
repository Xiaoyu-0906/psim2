"""Run both external 1,500-vehicle signal grid regressions with SUMO 1.28."""
from pathlib import Path
import sys
import tempfile
import unittest

from test_state_export import compare_run


class GridExport(unittest.TestCase):
    def check(self, name, expected):
        with tempfile.TemporaryDirectory() as tmp:
            result = compare_run(self, Path(tmp), fixture / 'grid6.net.xml', fixture / f'{name}.rou.xml', 600, 2400)
            print(name, 'arrivals >=600, >600, FCD samples', result, flush=True)
            self.assertEqual(result, expected)

    def test_default(self):
        self.check('det', (1125, 1123, 146679))

    def test_custom(self):
        self.check('car', (1125, 1125, 147323))


if __name__ == '__main__':
    fixture = Path(sys.argv.pop(1)).resolve()
    unittest.main()
