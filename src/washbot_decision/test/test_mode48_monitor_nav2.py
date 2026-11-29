"""Abort acknowledgement must include new status and subsequently observed zeros."""
import importlib.util
from pathlib import Path
import unittest

path=Path(__file__).resolve().parents[1]/'washbot_decision/mode48_1_monitor.py'
spec=importlib.util.spec_from_file_location('mode48_monitor_under_test',path)
monitor=importlib.util.module_from_spec(spec);spec.loader.exec_module(monitor)


class AbortEvidenceTests(unittest.TestCase):
    def test_status_fits_narrow_terminal(self):
        self.assertEqual(monitor.clip_status_line('abcdefghi',6),'abcd…')

    def test_status_counts_chinese_columns(self):
        self.assertEqual(monitor.clip_status_line('恢复中等待',8),'恢复中…')

    def test_status_removes_embedded_newlines(self):
        self.assertEqual(monitor.clip_status_line('FOLLOW\nRUNNING',30),'FOLLOW RUNNING')

    def tracker(self,stamp=101):
        tracker=monitor.AbortConfirmation(100)
        tracker.service_success=True
        tracker.status({'profile':'mode48_1_nav2','status_stamp_ns':stamp,'state':'ABORTED'},1.)
        return tracker

    def zeros(self,tracker):
        for t in (1.01,1.02,1.03):tracker.command((0.,)*6,t)

    def test_new_nav2_abort_and_three_zeros(self):
        tracker=self.tracker();self.zeros(tracker)
        self.assertTrue(tracker.confirmed(1.04))

    def test_stale_status_does_not_confirm(self):
        tracker=self.tracker(99);self.zeros(tracker)
        self.assertFalse(tracker.confirmed(1.04))

    def test_service_acceptance_alone_insufficient(self):
        self.assertFalse(self.tracker().confirmed(1.04))

    def test_nonzero_resets_evidence(self):
        tracker=self.tracker();self.zeros(tracker)
        tracker.command((.01,0.,0.,0.,0.,0.),1.04)
        self.assertFalse(tracker.confirmed(1.05))

    def test_old_zero_evidence_expires(self):
        tracker=self.tracker();self.zeros(tracker)
        self.assertFalse(tracker.confirmed(1.5))

    def test_wrong_profile_rejected(self):
        tracker=monitor.AbortConfirmation(100);tracker.service_success=True
        tracker.status({'profile':'legacy','status_stamp_ns':101,'state':'ABORTED'},1.)
        self.zeros(tracker);self.assertFalse(tracker.confirmed(1.04))


if __name__=='__main__':unittest.main(verbosity=2)
