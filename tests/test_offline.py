import subprocess
import sys
import unittest
from pathlib import Path

class Offline(unittest.TestCase):
    def test_entry(self):
        for mode, expected in [('check','离线双视角定位复现 30/30'),('audit','历史记录核验 30/30')]:
            with self.subTest(mode=mode):
                result = subprocess.run([sys.executable,'-X','utf8','.',mode],
                    cwd=Path(__file__).resolve().parents[1],capture_output=True,encoding='utf8',timeout=180)
                self.assertEqual(result.returncode,0,result.stderr)
                self.assertIn(expected,result.stdout)
                self.assertIn('80.0%',result.stdout)

if __name__ == '__main__':
    unittest.main()
