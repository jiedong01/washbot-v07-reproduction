import copy
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('ultrasonic_gate', Path(__file__).resolve().parents[1] / 'tools/protocol5_ultrasonic_startup_check.py')
gate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gate)

def sample():
    return dict(frame_seq=1, stamp_ms=1000, distance_mm=[1760, 340, 700, 1100], valid_mask=15, active_mask=0, warning_mask=0, stop_mask=0, hard_stop_mask=0, fault_mask=0, safety_state=0)

class GateTest(unittest.TestCase):
    def test_healthy(self):
        w = gate.Window()
        for i in range(161):
            s = sample(); s['stamp_ms'] += i * 50
            self.assertIsNone(w.receive(s, i * 50_000_000))
        self.assertEqual(w.rate(), 20)

    def test_invalid_frame_cannot_be_erased_by_recovery(self):
        w = gate.Window(); good = sample(); bad = copy.deepcopy(good)
        bad.update(valid_mask=14, distance_mm=[65535, 340, 700, 1100], stamp_ms=1050)
        self.assertIsNone(w.receive(good, 0))
        error = w.receive(bad, 50_000_000)
        self.assertIn('valid_mask=0x0E', error)
        self.assertEqual(w.receive(good, 100_000_000), error)

    def test_same_frame_consistency(self):
        s = sample(); s['distance_mm'][0] = 65535
        self.assertIn('same frame', gate.validate_sample(s))

    def test_us2_still_required(self):
        s = sample(); s.update(valid_mask=3, distance_mm=[1760, 340, 65535, 65535])
        self.assertIsNotNone(gate.validate_sample(s))

    def test_us3_optional_but_no_old_distance(self):
        s = sample(); s.update(valid_mask=7, distance_mm=[1760, 340, 700, 65535])
        self.assertIsNone(gate.validate_sample(s))
        s['distance_mm'][3] = 1100
        self.assertIsNotNone(gate.validate_sample(s))

    def test_fault_without_invalid_still_rejects(self):
        s = sample(); s['fault_mask'] = 1
        self.assertIn('fault_mask', gate.validate_sample(s))

    def test_stale_and_stopped_stream(self):
        w = gate.Window(); w.receive(sample(), 0)
        self.assertIsNotNone(w.check_stale(201_000_000))

    def test_stalled_mcu_stamp(self):
        w = gate.Window()
        for i in range(5): self.assertIsNone(w.receive(sample(), i * 50_000_000))
        self.assertIsNotNone(w.receive(sample(), 250_000_000))

if __name__ == '__main__':
    unittest.main()
