"""Read supply with the bridge inhibited; never starts PWM or motor preparation."""
import argparse
import json
import struct
import time
from pathlib import Path
import motor_lab
import motion_stlink


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest',type=Path,default=Path('manifest.json'))
    parser.add_argument('--connect',action='store_true',help='perform the non-actuating ADC supply probe')
    parser.add_argument('--expect-no-battery',action='store_true')
    args=parser.parse_args()
    image,layout=motion_stlink.load_manifest(args.manifest)
    if layout.get('supply_abi')!=1:raise ValueError('image lacks supply telemetry')
    if not args.connect:
        print('OFFLINE: supply interface checked; target not accessed')
        return
    with motor_lab.connect() as probe:
        t=motion_stlink.StlinkMotionTransport(probe,image,layout)
        initial=t.verify()
        if initial['mode'] or initial['capabilities']:raise ValueError('reset to inhibited idle first')
        board=struct.unpack('<16I',t.read(layout['board_report'],64))
        if board[2]!=0 or board[3]:raise ValueError('board must start IDLE and fault-free')
        # MVP1 samples only ADC/VREF under the original inhibited predicate.
        t.write(layout['board_report']+4,struct.pack('<I',0x3150564d))
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            supply=struct.unpack('<8I',t.read(layout['supply_report'],32))
            if supply[6] or (supply[1] in (2,3) and 0<supply[3]<supply[4]):break
            time.sleep(.01)
        else:raise TimeoutError('no supply probe result')
        board=struct.unpack('<16I',t.read(layout['board_report'],64))
        regs={name:t.word(address) for name,address in
              (('tim1_cr1',0x40012c00),('ccer',0x40012c20),('bdtr',0x40012c44),
               ('ccr1',0x40012c34),('ccr2',0x40012c38),('ccr3',0x40012c3c),
               ('gpioa_odr',0x4001080c),('gpiob_odr',0x40010c0c))}
        assert regs['gpioa_odr']&(1<<5) and not regs['gpioa_odr']&(1<<7)
        assert not regs['gpiob_odr']&3 and not regs['ccer'] and not regs['bdtr']&32768
        assert not (regs['ccr1']|regs['ccr2']|regs['ccr3']) and not regs['tim1_cr1']&1
        assert board[4]==0,'power probe started control frames'
        result={'supply':dict(zip(('abi','cells','startup_mv','min_mv','max_mv','last_mv','fault','reserved'),supply)),
                'board_fault':board[3],'control_frames':board[4],'highz':True,'registers':regs}
        print(json.dumps(result,indent=2))
        if args.expect_no_battery:
            assert supply[1]==0 and supply[2]<6900 and supply[6]==1 and board[3]==4


if __name__=='__main__':main()
