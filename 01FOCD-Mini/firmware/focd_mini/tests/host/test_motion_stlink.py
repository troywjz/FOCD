"""All ST-LINK reads/writes below use an in-memory probe. No USB enumeration."""
from pathlib import Path
import hashlib,json,struct,sys,tempfile,unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tools"))
import motion_stlink as m
IMAGE=struct.pack("<2I",0x20005000,0x08000009)+bytes(1016)
LAYOUT={"abi":1,"upload":0x20000100,"report":0x20000200,"commissioned":False}

class Probe:
    def __init__(self):
        self.writes=[]
        self.values={0xe0042000:0x20036410,0x1ffff7e0:0xffff0080,0x4002201c:0x03fffffc,
                     0x40022020:0xffffffff}
        self.bad=False
    def read_mem32(self,a,n,*_):
        if 0x08000000<=a<0x08000400:
            off=a-0x08000000;return bytes(n) if self.bad else IMAGE[off:off+n]
        if 0x20000200<=a<0x20000240:
            r=struct.pack("<16I",0x314e544d,1,2,*([0]*12),2)
            return r[a-0x20000200:a-0x20000200+n]
        return b"".join(struct.pack("<I",self.values.get(a+i,0)) for i in range(0,n,4))
    def write_mem32(self,a,data,*_): self.writes.append((a,bytes(data)))

class Test(unittest.TestCase):
    def test_board_record_write_regions(self):
        layout=dict(LAYOUT,installation=0x20000300,installation_size=120,
                    board_report=0x20000400,board_abi=1)
        p=Probe();t=m.StlinkMotionTransport(p,IMAGE,layout);t.verify()
        self.assertEqual(len(t.read(layout['board_report'],64)),64)
        t.write(layout['installation'],bytes(120))
        t.write(layout['board_report']+4,struct.pack('<I',0x31544f4d))
        for request in (b'SSI1', b'SSI2'):
            t.write(layout['board_report']+4,request)
        with self.assertRaises(m.MotionError):
            t.write(layout['board_report']+4,b'SSI3')
        for address,data in ((layout['installation']+4,bytes(120)),
                             (layout['installation'],bytes(116)),
                             (layout['board_report'],b'STOP'),
                             (layout['board_report']+4,bytes(4))):
            with self.assertRaises(m.MotionError):t.write(address,data)
        self.assertEqual(len(p.writes),4)
    def test_bad_report_revokes_verified_state(self):
        p=Probe();t=m.StlinkMotionTransport(p,IMAGE,LAYOUT)
        with patch.object(t,'client') as client:
            client.return_value.report.side_effect=m.MotionError('bad ABI')
            with self.assertRaises(m.MotionError):t.verify()
        self.assertFalse(t.verified)
        with self.assertRaises(m.MotionError):t.write(LAYOUT['upload'],b'STOP')
        self.assertFalse(p.writes)
    def test_identity_and_write_whitelist(self):
        p=Probe();t=m.StlinkMotionTransport(p,IMAGE,LAYOUT)
        with self.assertRaises(m.MotionError):t.write(LAYOUT['upload'],bytes(32))
        self.assertEqual(t.verify()['capabilities'],2)
        t.write(LAYOUT['upload'],bytes(32))
        t.write(LAYOUT['upload']+24,bytes(4))
        t.write(LAYOUT['upload'],b'STOP')
        for addr,data in [(0x40010810,b'STOP'),(LAYOUT['upload']+4,bytes(28)),(LAYOUT['upload'],bytes(4))]:
            with self.assertRaises(m.MotionError):t.write(addr,data)
        p.bad=True
        with self.assertRaises(m.MotionError):t.verify()
        with self.assertRaises(m.MotionError):t.write(LAYOUT['upload'],b'STOP')
        self.assertEqual(len(p.writes),3)
    def test_image_and_manifest(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'motion.bin').write_bytes(IMAGE)
            doc={'target':'STM32F103TBU6','abi':1,'sha256':{'motion.bin':hashlib.sha256(IMAGE).hexdigest()},'motion':dict(LAYOUT)}
            f=root/'manifest.json';f.write_text(json.dumps(doc))
            self.assertEqual(m.load_manifest(f),(IMAGE,LAYOUT))
            doc['motion']['report']=doc['motion']['upload']
            f.write_text(json.dumps(doc))
            with self.assertRaises(m.MotionError):m.load_manifest(f)
            del doc['motion'];f.write_text(json.dumps(doc))
            with patch.object(m.motor_lab,'connect') as connect:
                self.assertEqual(m.main([str(f),'status']),1)
                connect.assert_not_called()
    def test_device_rejection_never_writes(self):
        for address,value in ((0xe0042000,0),(0xe000edf0,0x20000),(0xe0042004,0x400),
                              (0xe0042004,0x1000),(0x4002201c,0x03fffffe)):
            p=Probe();p.values[address]=value
            with self.assertRaises(m.MotionError):m.StlinkMotionTransport(p,IMAGE,LAYOUT).verify()
            self.assertFalse(p.writes)

if __name__=='__main__':unittest.main()
