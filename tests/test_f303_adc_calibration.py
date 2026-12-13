#!/usr/bin/env python3
"""人工計器値によるオフライン校正回帰。実機定格を意味しない。"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from calibrate_f303_adc import calibrate, predict


def fixture():
    result = {}
    for name, scale, offset in (("battery", .125, 0), ("driveBus", .0625, 0),
                                ("current", -.25, 10)):
        def rows(counts, tag):
            return [{"count": n, "reference": n*scale+offset,
                     "evidence": f"artificial-{name}-{tag}-{n}"} for n in counts]
        result[name] = {"minCount": 20, "maxCount": 80, "max_abs_error": .01,
                        "fit": rows([0, 40, 100], "fit"),
                        "validation": rows([10, 50, 90], "check")}
    return result


class CalibrationTest(unittest.TestCase):
    def test_three_channels_and_negative_current(self):
        result = calibrate(fixture())
        self.assertFalse(result["verified"])
        candidate = result["PowerMonitorConfig_candidate"]
        self.assertEqual(set(candidate), {"verified", "battery", "driveBus", "current"})
        self.assertFalse(candidate["verified"])
        for name, scale, offset in (("battery", .125, 0), ("driveBus", .0625, 0),
                                    ("current", -.25, 10)):
            self.assertEqual(candidate[name], dict(minCount=20, maxCount=80, scale=scale, offset=offset))
            self.assertEqual(result["channels"][name]["validation_max_abs_error"], 0)
            self.assertFalse(result["channels"][name]["verified"])
        self.assertEqual(predict(60, candidate["current"]["scale"], candidate["current"]["offset"]), -5)

    def test_no_extrapolation_or_evidence_reuse(self):
        for key, value in (("minCount", 0), ("maxCount", 100)):
            cfg = fixture()
            cfg["battery"][key] = value
            with self.assertRaises(ValueError):
                calibrate(cfg)
        cfg = fixture()
        cfg["current"]["validation"][0]["evidence"] = cfg["current"]["fit"][0]["evidence"]
        with self.assertRaises(ValueError):
            calibrate(cfg)

    def test_independent_validation_not_refit(self):
        cfg = fixture()
        cfg["driveBus"]["validation"][1]["reference"] += 1
        with self.assertRaisesRegex(ValueError, "許容誤差"):
            calibrate(cfg)
        cfg = fixture()
        cfg["battery"]["fit"][1]["reference"] += 1
        with self.assertRaises(ValueError):
            calibrate(cfg)

    def test_wrong_polarity_and_degenerate_fit(self):
        for name in ("battery", "driveBus"):
            cfg = fixture()
            for group in ("fit", "validation"):
                for row in cfg[name][group]:
                    row["reference"] = 20-row["reference"]
            with self.assertRaises(ValueError):
                calibrate(cfg)
        cfg = fixture()
        for row in cfg["current"]["fit"]:
            row["reference"] = 1
        with self.assertRaises(ValueError):
            calibrate(cfg)

    def test_invalid_samples_and_ranges(self):
        for bad in (True, -1, 4096, 0.5, None):
            cfg = fixture()
            cfg["battery"]["fit"][0]["count"] = bad
            with self.assertRaises(ValueError):
                calibrate(cfg)
        for bad in (float("nan"), float("inf"), True, None):
            cfg = fixture()
            cfg["current"]["fit"][0]["reference"] = bad
            with self.assertRaises(ValueError):
                calibrate(cfg)
        cfg = fixture()
        cfg["battery"]["fit"][1]["count"] = 0
        with self.assertRaises(ValueError):
            calibrate(cfg)
        cfg = fixture()
        cfg["current"]["max_abs_error"] = 0
        with self.assertRaises(ValueError):
            calibrate(cfg)
        cfg = fixture()
        del cfg["current"]
        with self.assertRaises(ValueError):
            calibrate(cfg)

    def test_f32_rounding_is_included_in_acceptance(self):
        cfg = fixture()
        for group in ("fit", "validation"):
            for row in cfg["battery"][group]:
                row["reference"] = row["count"]*.1234567 + .021
        cfg["battery"]["max_abs_error"] = 1e-10
        with self.assertRaises(ValueError):
            calibrate(cfg)
        cfg["battery"]["max_abs_error"] = 1e-5
        self.assertGreater(calibrate(cfg)["channels"]["battery"]["validation_max_abs_error"], 0)

    def test_cli_output_no_overwrite_no_partial_on_invalid(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, dest = Path(tmp)/"samples.json", Path(tmp)/"candidate.json"
            cmd = [sys.executable, str(ROOT/"tools/calibrate_f303_adc.py"), str(source), "--output", str(dest)]
            source.write_text(json.dumps(fixture()), encoding="utf-8")
            self.assertEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
            original = dest.read_bytes()
            self.assertNotEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
            self.assertEqual(dest.read_bytes(), original)
            dest.unlink()
            source.write_text((ROOT/"tools/f303_adc_calibration.example.json").read_text(), encoding="utf-8")
            self.assertNotEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
            self.assertFalse(dest.exists())

if __name__ == "__main__":
    unittest.main()
