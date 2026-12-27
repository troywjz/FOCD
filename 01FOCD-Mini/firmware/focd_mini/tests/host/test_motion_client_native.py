"""Upper-layer client against actual C service/runtime and RL electrical model."""
import ctypes
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
from motion_console import MotionClient, MotionError
LIB=None

class Transport:
    def __init__(self):
        self.now=0
        self.lib=LIB
        self.lib.service_reset()
        self.u=self.lib.service_buffer(0)
        self.r=self.lib.service_buffer(1)
        self.writes=[]
        self.stall=False
        self.sleep(.005)
    def read(self,addr,n):
        if self.u<=addr<=self.u+32-n or self.r<=addr<=self.r+64-n:
            return ctypes.string_at(addr,n)
        raise ValueError("model range")
    def write(self,addr,data):
        if not self.u<=addr<=self.u+32-len(data):raise ValueError("model write range")
        self.writes.append((addr,bytes(data)))
        ctypes.memmove(addr,data,len(data))
    def sleep(self,seconds):
        self.now+=seconds
        self.lib.service_tick(round(seconds*1000))
    def client(self):
        return MotionClient(self,self.u,self.r,clock=lambda:self.now,sleep=self.sleep,demo=True)

class NativeClient(unittest.TestCase):
    def test_modes_and_ack(self):
        for mode,target in (("current",40),("velocity",0),("position",0x1234),("relative",0)):
            with self.subTest(mode=mode):
                t=Transport();c=t.client()
                r=c.execute(mode,target,100,session=22,seq=1)
                self.assertEqual((r["mode"],r["accepted"],r["motion_fault"],r["runtime_fault"]),(0,1,0,0))
                self.assertEqual(r["capabilities"],2)
                r=c.execute("current",-30,100,session=22,seq=2)
                self.assertEqual(r["accepted"],2)
    def test_actual_target_rejection_is_not_success(self):
        t=Transport();c=t.client()
        with self.assertRaises(MotionError):c.execute("current",101,100,session=1,seq=1)
        self.assertNotEqual(c.report()["motion_fault"],0)
    def test_real_output_refused_by_compute_firmware(self):
        t=Transport();c=t.client()
        with self.assertRaises(MotionError):c.execute("current",30,100,session=1,seq=1,drive=True)
        # Only the once-only stop request may be sent after rejection.
        self.assertTrue(all(len(data)==4 for _,data in t.writes))
    def test_new_client_still_checks_session_and_sequence(self):
        t=Transport();c=t.client()
        c.execute("current",10,50,session=3,seq=8)
        d=t.client()
        with self.assertRaises(MotionError):d.execute("current",10,50,session=4,seq=9)
        with self.assertRaises(MotionError):d.execute("current",10,50,session=3,seq=8)
        self.assertEqual(d.execute("current",10,50,session=3,seq=9)["accepted"],2)

if __name__=="__main__":
    LIB=ctypes.CDLL(str(Path(sys.argv.pop(1)).resolve()))
    LIB.service_buffer.restype=ctypes.c_void_p
    unittest.main()
