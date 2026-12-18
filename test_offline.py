"""Tests use only the packaged observations and local controller."""
import json
import subprocess
import sys
import unittest
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]


class TestOffline(unittest.TestCase):
    def test_baseline(self):
        with ZipFile(ROOT / 'assets/results.zip') as archive:
            summary = json.loads(archive.read('summary.json'))
        self.assertEqual(summary['counts'], {'PASS': 24, 'FAIL': 3, 'ERROR': 3})
        self.assertFalse(summary['model_called'])

    def test_simulation_requires_flag(self):
        result = subprocess.run([sys.executable, '.', 'demo'], cwd=ROOT,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn('--simulate', result.stderr)

    def test_replay(self):
        result = subprocess.run([sys.executable, '.', 'check'], cwd=ROOT,
                                capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('30/30', result.stdout)
        self.assertIn('CHECK PASS', result.stdout)
