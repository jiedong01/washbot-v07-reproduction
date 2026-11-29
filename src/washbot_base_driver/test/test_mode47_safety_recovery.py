import copy, importlib.util, pathlib, types, unittest
from unittest.mock import patch
p=pathlib.Path(__file__).resolve().parents[1]/'tools/protocol42_odom_check.py'
s=importlib.util.spec_from_file_location('mode47_readiness',p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
class RecoveryTest(unittest.TestCase):
 def setUp(self):
  self.base=[dict(received=10+i*.05,stamp_ms=1000+i*50,safety_state=0,status_flags=1,boot_id=14,session_id_echo=1) for i in range(45)]
  self.odom=[dict(received=12.2)]
 def test_continuous_new_healthy(self):
  self.assertTrue(m.safety_recovery_ready(self.base,self.odom,10,12.2))
 def test_stale_and_preexisting_rejected(self):
  self.assertFalse(m.safety_recovery_ready(self.base,self.odom,10,13))
  self.assertFalse(m.safety_recovery_ready(self.base,self.odom,12,12.2))
 def test_fault_resets_window(self):
  for flags,safety in [(1,2),(m.BASIC_FAULT_MASK,0),(m.ODOM_INVALID,0)]:
   b=copy.deepcopy(self.base); b[20].update(status_flags=flags,safety_state=safety)
   self.assertFalse(m.safety_recovery_ready(b,self.odom,10,12.2))
 def test_repeated_stamp_and_session_change(self):
  b=copy.deepcopy(self.base);b[-1]['stamp_ms']=b[-2]['stamp_ms'];self.assertFalse(m.safety_recovery_ready(b,self.odom,10,12.2))
  b=copy.deepcopy(self.base);b[-1]['session_id_echo']=2;self.assertFalse(m.safety_recovery_ready(b,self.odom,10,12.2))
 def test_stream_gap_rejected(self):
  b=self.base[:10]+self.base[20:];self.assertFalse(m.safety_recovery_ready(b,self.odom,10,12.2))
 def test_other_error_never_retried(self):
  report={'result':'FAIL','failures':['driver fault']}
  self.assertIs(m.recover_transient_safety(None,types.SimpleNamespace(safety_recovery_wait_sec=30),None,report),report)
 def test_bounded_timeout(self):
  report={'result':'FAIL','failures':['检测到底盘故障：safety_state不是0'],'last_base':self.base[-1]}
  with patch.object(m.time,'monotonic',side_effect=[0,31,31]),patch.object(m.rclpy,'ok',return_value=True):
   r=m.recover_transient_safety(None,types.SimpleNamespace(safety_recovery_wait_sec=30),None,report)
  self.assertEqual(r['result'],'FAIL');self.assertFalse(r['safety_recovery']['recovered'])
if __name__=='__main__':unittest.main()
