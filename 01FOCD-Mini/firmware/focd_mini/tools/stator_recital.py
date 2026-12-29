"""3S bench playback of a user-supplied score or a short calibration tone."""
import argparse
import json
from pathlib import Path
import struct
import time

import motor_lab
import motion_stlink
from encoderless_control import EncoderlessClient
from motion_music import MotionMusicClient, compile_events, load_score


def emit(key, value):
    print(key + '=' + json.dumps(value), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument('--tone', action='store_true', help='440 Hz, 1.5 seconds')
    group.add_argument('--score', type=Path, help='local compiled JSON, MIDI, MusicXML or CSV')
    p.add_argument('--seconds', type=int, help='limit the score to a short excerpt')
    p.add_argument('--peak-ma', type=int, default=100)
    p.add_argument('--stop-file', type=Path, default=Path('stop.request'))
    p.add_argument('--drive', action='store_true')
    p.add_argument('--trace-position', action='store_true',
                   help='log timestamped encoder positions at each playback snapshot')
    p.add_argument('--rotate',action='store_true',help='explicit 3S rotation during playback (60 rpm cruise)')
    args = p.parse_args()
    if not 1 <= args.peak_ma <= 120:
        p.error('peak must be 1..120 mA')
    score = compile_events([(0,30000,440000,127)]) if args.tone else load_score(args.score)
    for t,d,f,_ in score['events']:
        if f>=5000000 or d<4:
            p.error('note exceeds the 10 kHz playback range')
    if args.seconds is not None:
        if not 1 <= args.seconds <= 599:
            p.error('seconds must be 1..599')
        end = 20000 * args.seconds
        score = compile_events([(t,min(d,end-t),f,v) for t,d,f,v in score['events'] if t+4<=end])
    image, layout = motion_stlink.load_manifest('manifest.json')
    if args.rotate and not 20000<=score['end_tick']<=5700000:
        p.error('rotating playback requires 1..285 seconds')
    if not layout.get('supply_report') or not layout.get('music_upload'):
        p.error('a supply-aware recital manifest is required')
    emit('SCORE', {k:score[k] for k in ('total','duration_ms','budget')})
    if not args.drive:
        print('OFFLINE')
        return
    stopped=False
    def cancelled():
        nonlocal stopped
        stopped=stopped or args.stop_file.exists()
        return stopped
    if cancelled():
        raise SystemExit('STOP file exists')
    with motor_lab.connect() as probe:
        tr = motion_stlink.StlinkMotionTransport(probe,image,layout)
        initial = tr.verify()
        if initial['mode'] or initial['capabilities']:
            raise ValueError('reset to idle before playback')
        # Match the bench programmer's SWD rate after the full image check.
        # Keep periodic reports and score packets inside the 100 ms lease.
        probe.set_swd_frequency(1_000_000)
        client = EncoderlessClient(tr,layout)
        positions = []
        try:
            ready = client.prepare_operating(cancelled=cancelled)
            emit('SUPPLY',ready['supply'])
            if ready['supply']['cells']!=3 or ready['supply']['fault']:
                raise ValueError('expected a latched healthy 3S supply')
            session = 0x52454331
            qualified = client.probe(session=session,seq=1,voltage_mv=200,cancelled=cancelled)
            emit('PROBE',qualified['encoderless'])
            mode='rotating_music' if args.rotate else 'stator_music'
            player = MotionMusicClient(tr,layout,motion=client.motion,mode_name=mode)
            last = -1
            def observe(motion,music):
                nonlocal last
                sec = music['tick']//20000
                if args.trace_position and motion['mode']==11:
                    # Keep terminal backpressure off the control lease.
                    positions.append((motion['elapsed_ms'],motion['position'],music['tick']))
                if sec!=last or not motion['mode']:
                    emit('PLAY',[sec,motion['position'],music['state'],music['consumed'],music['loaded']])
                    last=sec
            player.play(score,args.peak_ma,session=session,cancelled=cancelled,on_report=observe)
            emit('RESULT','STOP' if stopped else 'DONE')
        except InterruptedError:
            if not stopped:raise
            emit('RESULT','STOP')
        finally:
            client.motion.stop()
            time.sleep(.05)
            emit('FINAL',client.read_report())
            board=struct.unpack('<16I',tr.read(layout['board_report'],64))
            emit('BOARD',board)
            if board[3] and 'sensor_report' in layout:
                emit('SENSOR',struct.unpack('<8I',tr.read(layout['sensor_report'],32)))
            emit('MUSIC',struct.unpack('<16I',tr.read(layout['music_report'],64)))
            lines=Path('symbols.txt').read_text().splitlines()
            if board[3]==17:
                symbols={f[3]:int(f[0],16) for f in map(str.split,lines) if len(f)==4}
                if {'zero_count','zero_samples','motion_zero_report'}<=symbols.keys():
                    slot=tr.word(symbols['zero_count'])
                    if slot<400:
                        addr=symbols['zero_samples']+slot*6
                        raw=tr._read(addr&~3,8)
                        emit('ZERO_TRIP',[slot,*struct.unpack_from('<3H',raw,addr&3)])
                    emit('ZERO_REPORT',struct.unpack('<8I',tr._read(symbols['motion_zero_report'],32)))
            for line in lines:
                fields=line.split()
                if (board[3] and len(fields)==4 and fields[3].startswith('service.lto_priv.')
                        and int(fields[1],16)>=1200):
                    emit('HELD',struct.unpack('<H2x4i3H?x',tr._read(int(fields[0],16)+312,28)))
                if len(fields)==4 and fields[3]=='recital_peaks':
                    emit('PEAKS',struct.unpack('<4i',tr._read(int(fields[0],16),16)))
                if len(fields)==4 and fields[3]=='recital_tracking':
                    emit('TRACKING',struct.unpack('<2i',tr._read(int(fields[0],16),8)))
                if len(fields)==4 and fields[3] in ('motion_adc_trip','motion_board_first_fault',
                      'motion_pwm_callback_fault','motion_voltage_residual_events','cadence'):
                    address,size=int(fields[0],16),int(fields[1],16)
                    emit(fields[3],struct.unpack('<'+'I'*(size//4),tr._read(address,size)))
            if tr.word(0x40012c20) or tr.word(0x40012c44)&32768:
                raise RuntimeError('PWM still active')
            emit('HIGHZ',True)
            for row in positions:
                emit('POSITION',row)


if __name__ == '__main__':
    main()
