from pathlib import Path
import sys,unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
from motion_manifest import symbols,board_symbols
class Test(unittest.TestCase):
    def test_optional_supply_report(self):
        result=board_symbols('20000300 00000020 B motion_supply_report\n',0x20000100,0x20000200)
        self.assertEqual(result['supply_report'],0x20000300)
        self.assertEqual(result['supply_abi'],1)
    def test_board_layout(self):
        data='20000300 00000078 B motion_installation\n20000400 00000040 D motion_board_report\n'
        result=board_symbols(data,0x20000100,0x20000200)
        self.assertEqual(result['installation'],0x20000300)
        self.assertEqual(result['installation_size'],120)
        for bad in (data+data,data.replace('00000078','00000080'),
                    data.replace('20000300','20000100'),data.splitlines()[0]):
            with self.assertRaises(ValueError):board_symbols(bad,0x20000100,0x20000200)
    def test_layout_and_rejection(self):
        data='20000100 00000020 B motion_upload\n20000200 00000040 D motion_report\n'
        self.assertEqual(symbols(data),(0x20000100,0x20000200))
        for bad in (data+data,data.replace('00000020','00000024'),
                    data.replace('20000200','20000110'),data.replace('20000100','08000000'),
                    data.replace('20000100','20000101'),data.replace('D motion_report','T motion_report'),
                    '20000100 00000020 B motion_upload\n'):
            with self.subTest(bad=bad),self.assertRaises(ValueError):symbols(bad)
if __name__=='__main__':unittest.main()
