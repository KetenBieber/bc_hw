"""Synthetic bench data, never use these values as motor calibration."""
import math
import unittest

from fit_step import fit_step


def step(sign=1):
    rows = []
    for i in range(-15, 122):
        t = i * 10000 + (i % 3) * 200
        z = max(0, t * 1e-6 - 0.014)
        ticks = round(2600 * (z + 0.08 * math.expm1(-z / 0.08)))
        rows.append(dict(wheel="left" if sign == 1 else "right", vm_v=12,
                         time_us=t + 160000, forward_count=65500 + sign * ticks,
                         applied_permille=sign * 300 if 0 <= i < 120 else 0))
    return rows


class TestStep(unittest.TestCase):
    def test_quantised_steps(self):
        for sign in (1, -1):
            result = fit_step(step(sign))
            self.assertAlmostEqual(result["steady_rpm"], sign * 100, delta=0.1)
            self.assertAlmostEqual(result["tau_s"], 0.08, delta=0.002)
            self.assertAlmostEqual(result["delay_s"], 0.014, delta=0.002)

    def test_bad_data(self):
        for field, value in [("wheel", "right"), ("time_us", 1),
                             ("applied_permille", 0), ("vm_v", 8),
                             ("forward_count", 50000)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                rows = step()
                rows[20][field] = value
                fit_step(rows)

    def test_no_motion(self):
        rows = step()
        for r in rows:
            r["forward_count"] = 0
        with self.assertRaises(ValueError):
            fit_step(rows)

    def test_missing_stop(self):
        with self.assertRaises(ValueError):
            fit_step(step()[:-2])


if __name__ == "__main__":
    unittest.main()
