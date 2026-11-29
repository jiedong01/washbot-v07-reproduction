"""Pure tests for bounded marker transport and monotonic window classification."""
import os
import struct
import sys
import time
import unittest

from p6_session_observation import ObservationWindow, decode_marker, decode_origin


class FakePeer:
    now_ms = 0
    def advance(self, now):
        self.now_ms = now
        return []


class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.window = ObservationWindow(FakePeer())
        self.window.origin_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        self.window.origin_uncertainty_ns = 1000
        self.window.origin_sampling_width_ns = 0
        self.window.progress_ms = 1_000_000
        self.window.started.set()

    def tearDown(self):
        self.window.close()

    def run_child(self, code):
        child = self.window.spawn([sys.executable, '-c', code])
        child.communicate(timeout=3)
        self.assertEqual(child.returncode, 0)

    def test_marker_is_bounded_and_clocks_agree(self):
        self.run_child("import os,struct,time; n=time.clock_gettime_ns(time.CLOCK_MONOTONIC); "
                       "os.write(int(os.environ['P6_TEST_OBSERVATION_FD']),struct.pack('=QQQ',n,n,n))")
        self.window.finish()
        self.assertIsNotNone(self.window.marker)

    def test_missing_marker_fails_without_blocking(self):
        self.run_child('pass')
        start = time.monotonic()
        with self.assertRaisesRegex(ValueError, 'missing'):
            self.window.finish()
        self.assertLess(time.monotonic() - start, 1)

    def test_early_failed_child_without_marker_is_bounded(self):
        child = self.window.spawn([sys.executable, '-c', 'import os; os._exit(7)'])
        child.communicate(timeout=3)
        self.assertEqual(child.returncode, 7)
        start = time.monotonic()
        with self.assertRaisesRegex(ValueError, 'missing'):
            self.window.finish()
        self.assertLess(time.monotonic() - start, 1)

    def test_partial_marker_fails(self):
        self.run_child("import os; os.write(int(os.environ['P6_TEST_OBSERVATION_FD']), b'partial')")
        with self.assertRaisesRegex(ValueError, 'partial'):
            self.window.finish()

    def test_inherited_write_end_left_open_fails_without_blocking(self):
        read_fd, write_fd = os.pipe()
        os.set_blocking(read_fd, False)
        self.window.read_fd = read_fd
        try:
            start = time.monotonic()
            with self.assertRaisesRegex(RuntimeError, 'did not close'):
                self.window.finish()
            self.assertLess(time.monotonic() - start, 1)
        finally:
            os.close(write_fd)

    def test_duplicate_marker_fails(self):
        self.run_child("import os,struct,time; n=time.clock_gettime_ns(time.CLOCK_MONOTONIC); "
                       "os.write(int(os.environ['P6_TEST_OBSERVATION_FD']),struct.pack('=QQQ',n,n,n)*2)")
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            self.window.finish()

    def test_marker_order_and_clock_mismatch_fail(self):
        with self.assertRaisesRegex(ValueError, 'out of order'):
            decode_marker(struct.pack('=QQQ', 110, 110, 109), 100, 120)
        with self.assertRaisesRegex(ValueError, 'outside'):
            decode_marker(struct.pack('=QQQ', 99, 100, 101), 100, 120)
        with self.assertRaisesRegex(ValueError, 'do not agree'):
            decode_marker(struct.pack('=QQQ', 110, 2_000_110, 120), 100, 130)

    def test_sampling_width_limits(self):
        before, after = 1_000_000_000, 1_050_000_000
        self.assertEqual(decode_origin(before, 1.025, after)[0], 1_025_000_000)
        self.assertEqual(decode_marker(struct.pack('=QQQ', before, 1_025_000_000, after),
                                       900_000_000, 1_100_000_000)[0], before)
        with self.assertRaisesRegex(ValueError, 'origin sampling span'):
            decode_origin(before, 1.25, 1_500_000_000)
        with self.assertRaisesRegex(ValueError, 'host clock sampling span'):
            decode_marker(struct.pack('=QQQ', before, 1_250_000_000, 1_500_000_000),
                          900_000_000, 1_600_000_000)
        with self.assertRaisesRegex(ValueError, 'origin sampling span'):
            decode_origin(before, 1.025, after + 1)
        with self.assertRaisesRegex(ValueError, 'do not agree'):
            decode_origin(before, 3.0, after)
        with self.assertRaisesRegex(ValueError, 'host clock sampling span'):
            decode_marker(struct.pack('=QQQ', before, 1_025_000_000, after + 1),
                          900_000_000, 1_100_000_000)

    def test_positive_requires_certainty_and_faults_fail_closed(self):
        self.window.origin_ns = 1_000_000_000
        self.window.marker = (1_500_000_000,) * 3
        self.assertTrue(self.window.definitely_before_end(498))
        self.assertTrue(self.window.possibly_before_end(498))
        # The 500 ms bucket includes times after the end; it is insufficient
        # positive evidence but must still be treated as a possible fault.
        self.assertFalse(self.window.definitely_before_end(500))
        self.assertTrue(self.window.possibly_before_end(500))
        self.assertFalse(self.window.definitely_before_end(501))
        self.assertFalse(self.window.possibly_before_end(501))
        self.window.marker = (1_499_999_500, 1_500_000_000, 1_500_000_500)
        self.assertFalse(self.window.definitely_before_end(500))
        self.assertTrue(self.window.possibly_before_end(500))
        self.window.origin_uncertainty_ns = 0
        self.window.marker = (1_500_000_000,) * 3
        self.assertTrue(self.window.definitely_before_end(499))  # exclusive upper bound
        self.assertTrue(self.window.possibly_before_end(500))  # fault at the end

    def test_positive_requires_actual_processing_before_end(self):
        self.window.origin_ns = 1_000_000_000
        self.window.marker = (1_500_000_000,) * 3
        self.assertTrue(self.window.definitely_processed_before_end(
            498, 1_498_100_000, 1_499_500_000))
        # Old model time is not enough if actual processing ends after the Host.
        self.assertFalse(self.window.definitely_processed_before_end(
            498, 1_498_100_000, 1_500_999_000))
        with self.assertRaisesRegex(ValueError, 'out of order'):
            self.window.definitely_processed_before_end(498, 1_499_000_000, 1_498_000_000)

    def test_model_sample_lag_and_lease_deadline(self):
        self.window.origin_ns = 1_000_000_000
        # A few ms of scheduling delay that cannot reach the deadline is valid.
        self.window.validate_processing('receive', 500, 1_500_200_000, 1_505_000_000, 550)
        self.assertGreater(self.window.max_model_lag_ns, 0)
        # Less than 20 ms of lag is still invalid if a lease may already expire.
        with self.assertRaisesRegex(RuntimeError, 'cross lease expiry'):
            self.window.validate_processing('receive', 500, 1_500_200_000, 1_510_000_000, 510)
        # Advancement does not renew a lease; later catch-up can record expiry.
        self.window.validate_processing('advance', 500, 1_500_200_000, 1_510_000_000, 510)
        # A stale sample beyond the model-validity limit is always rejected.
        with self.assertRaisesRegex(RuntimeError, 'stale model sample'):
            self.window.validate_processing('receive', 500, 1_500_200_000, 1_522_000_000, None)
        # Advancement cannot renew; slow catch-up is allowed and positive
        # evidence still requires actual processing before the marker.
        self.window.validate_processing('advance', 500, 1_500_200_000, 1_522_000_000, None)
        with self.assertRaisesRegex(RuntimeError, 'inconsistent'):
            self.window.validate_processing('receive', 500, 1_500_200_000, 1_500_100_000, None)

    def test_receive_lag_bounds_include_quantization_and_origin_uncertainty(self):
        self.window.origin_ns = 1_000_000_000
        lower, upper = self.window._model_interval(500)
        self.assertEqual((lower, upper), (1_499_999_000, 1_501_001_000))
        before = 1_500_000_000
        for max_lag_ns in (19_000_000, 20_000_000):
            with self.subTest(max_lag_ns=max_lag_ns):
                self.window.validate_processing('receive', 500, before,
                                                lower + max_lag_ns, 700)
                self.assertEqual(self.window.max_model_lag_ns, max_lag_ns)
        # The limit is inclusive; one nanosecond beyond it is invalid.
        with self.assertRaisesRegex(RuntimeError,
                                    r'possible_lag_ns=\[18998001,20000001\]'):
            self.window.validate_processing('receive', 500, before,
                                            lower + 20_000_001, 700)
        with self.assertRaisesRegex(RuntimeError, 'stale model sample'):
            self.window.validate_processing('receive', 500, before,
                                            lower + 21_000_000, 700)
        # An actual 21 ms sample lag was previously accepted because the end
        # of the 1 ms model bucket gave a lower bound just under the limit.
        with self.assertRaisesRegex(RuntimeError,
                                    r'possible_lag_ns=\[19999000,21001000\]'):
            self.window.validate_processing('receive', 500, before, 1_521_000_000, 700)
        # Even if actual lag could be 11 ms, a wide origin interval makes
        # 21 ms possible; the sample is therefore not adequate evidence.
        self.window.origin_uncertainty_ns = 10_000_000
        with self.assertRaisesRegex(RuntimeError,
                                    r'possible_lag_ns=\[0,21000000\]'):
            self.window.validate_processing('receive', 500, before, 1_511_000_000, 700)

    def test_receive_rejects_possible_lease_expiry_at_boundary(self):
        self.window.origin_ns = 1_000_000_000
        expiry_lower, _ = self.window._model_interval(510)
        self.window.validate_processing('receive', 500, 1_500_000_000,
                                        expiry_lower - 1, 510)
        with self.assertRaisesRegex(RuntimeError, 'cross lease expiry'):
            self.window.validate_processing('receive', 500, 1_500_000_000,
                                            expiry_lower, 510)

    def test_model_catchup_has_a_deadline(self):
        self.window.progress_ms = 0
        self.run_child("import os,struct,time; n=time.clock_gettime_ns(time.CLOCK_MONOTONIC); "
                       "os.write(int(os.environ['P6_TEST_OBSERVATION_FD']),struct.pack('=QQQ',n,n,n))")
        start = time.monotonic()
        with self.assertRaisesRegex(RuntimeError, 'did not catch up'):
            self.window.finish()
        self.assertLess(time.monotonic() - start, 3)


if __name__ == '__main__':
    unittest.main()
