import io
import unittest
from timing_review import review


HEADER = "now_us,gyro_rx_us,gyro_diag_valid,gx_rad_s,gy_rad_s,gz_rad_s,flow_rx_us,flow_valid,flow_delta_us,control_gyro_valid\n"


def row(now, gyro, flow=0, delta=20, valid=0):
    return f"{now},{gyro},1,0,0,0,{flow},{valid},{delta},0\n"


class CoverageTest(unittest.TestCase):
    def check_rows(self, data, gap=20):
        return review(io.StringIO(HEADER + data), 10, gap)["counts"]

    def test_boundary_and_duplicate(self):
        result = self.check_rows(row(100, 100) + row(120, 120, 130-10, 10, 1)
                                 + row(140, 140, 120, 10, 1))
        self.assertEqual(result["hypothetically_covered"], 1)
        self.assertEqual(result["repeated_flow_rows"], 1)

    def test_large_gap(self):
        result = self.check_rows(row(100, 100) + row(220, 220, 210, 20, 1))
        self.assertEqual(result["excessive_gap"], 1)

    def test_no_retroactive_future_gyro(self):
        result = self.check_rows(row(100, 100, 100, 20, 1) + row(120, 120))
        self.assertEqual(result["missing_endpoint_coverage"], 1)
        self.assertNotIn("hypothetically_covered", result)

    def test_missing_right_endpoint(self):
        result = self.check_rows(row(100, 100) + row(140, 120, 140, 20, 1))
        self.assertEqual(result["missing_endpoint_coverage"], 1)

    def test_bad_inputs(self):
        for data in (row(100, 101), row(100, 100) + row(90, 90),
                     row(100, 100).replace(",0,0,0,", ",nan,0,0,"),
                     row(100, 100).rstrip()[:-1] + "1\n"):
            with self.subTest(data=data), self.assertRaises(ValueError):
                self.check_rows(data)

    def test_rolling_capacity(self):
        data = "".join(row(t, t) for t in range(100, 760, 20))
        result = self.check_rows(data + row(760, 760, 120, 10, 1))
        self.assertEqual(result["missing_endpoint_coverage"], 1)


if __name__ == "__main__":
    unittest.main()
