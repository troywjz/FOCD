"""Python packets are checked by the actual native C mailbox checksum."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
import motion_command as command
EXE=None
class MotionPacketTests(unittest.TestCase):
    def test_cross_language_and_damage(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"packet.bin"
            for name,mode in command.MODES.items():
                target=0 if name=="haptic" else -12345
                raw=command.packet(name,target,456,123,0xffffffff)
                if name=="stop":
                    self.assertEqual(raw,b"STOP");continue
                path.write_bytes(raw)
                result=subprocess.run([EXE,str(path)],capture_output=True)
                self.assertEqual(result.returncode,0)
                self.assertEqual(result.stdout.decode().split(),["123","4294967295",str(mode),str(target),"456"])
                for offset in (0,4,8,12,16,20,28):
                    damaged=bytearray(raw);damaged[offset]^=1;path.write_bytes(damaged)
                    result=subprocess.run([EXE,str(path)],capture_output=True)
                    self.assertNotEqual(result.returncode,0)
    def test_validation(self):
        for args in [("haptic",1,100,1,1),("bad",0,1,1,1),("current",2**31,1,1,1),
                     ("velocity",1,0,1,1),("position",0,1,0,1),
                     ("relative",0,1,1,2**32)]:
            with self.subTest(args=args),self.assertRaises(ValueError):command.packet(*args)
if __name__=="__main__":
    EXE=sys.argv.pop(1)
    unittest.main()
