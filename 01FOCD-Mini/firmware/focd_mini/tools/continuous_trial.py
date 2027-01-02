"""Bounded current-field forward/reverse test using the measured start angle."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import time
import motor_lab
from electrical_travel import REMOUNT_MONITORS, REMOUNT_SHA256, field_profile
import motion_stlink
from encoderless_control import EncoderlessClient,encode_jog
from sensored_calibration import SensorCalibrationClient

def emit(k,v):print(k+'='+json.dumps(v),flush=True)
p=argparse.ArgumentParser()
p.add_argument('--drive',action='store_true')
p.add_argument('--zero-only',action='store_true',help='MOL2 neutral PWM diagnostic only, no endpoint binding')
p.add_argument('--ehz',type=float,nargs='+',default=[2,-2])
p.add_argument('--ma',type=int)
p.add_argument('--probe-mv',type=int,default=150,help='bounded phase qualification voltage, 100..200 mV')
p.add_argument('--duration-ms',type=int,default=10000)
p.add_argument('--stop-after-ms',type=int,default=0)
p.add_argument('--stop-file',type=Path)
a=p.parse_args()
if not 100<=a.probe_mv<=200:p.error('--probe-mv must be 100..200')
listing=Path('symbols.txt').read_text()
servo='servo_slot_peak' in listing
tracking='servo_field_profile' in listing
if a.ma is None:a.ma=125 if servo else 150
if servo and a.ma>125:p.error('servo electrical trial limited to 125 mA')
if servo and not a.zero_only:
    from electrical_travel import FieldTravel
for hz in a.ehz:encode_jog(hz,a.ma,a.duration_ms)
image,layout=motion_stlink.load_manifest('manifest.json')
digest=hashlib.sha256(image).hexdigest()
order=REMOUNT_MONITORS.get(digest)
if ('servo_pair' in listing)!=(order=='ADC1+ADC2'):
    p.error("paired ADC image and diagnostic symbols do not match")
if order:
    if not (servo and tracking and 'servo_idle_env' in listing):
        p.error("missing remounted field monitor symbols")
    emit('ADC_ORDER',order)
elif digest==REMOUNT_SHA256 and not (servo and tracking):
    p.error("missing field symbols for remounted ring")
if not a.zero_only:
    profile=json.loads(Path('sensor_profile.json').read_text(encoding='utf-8'))
    if tracking:
        expected=field_profile(digest)
        if any(profile.get(k)!=v for k,v in expected.items()):
            p.error(f"field calibration mismatch for this image, expected {expected}")
if not a.drive:emit('OFFLINE',{'zero_only':a.zero_only,'ehz':a.ehz,'ma':a.ma,'probe_mv':a.probe_mv,'duration_ms':a.duration_ms});raise SystemExit(0)
def stop_requested():
    # Latch a file request across probe, alignment and direction changes.
    global stopped
    if not stopped and a.stop_file is not None and a.stop_file.exists():
        stopped=True
        emit('STOP_FILE_SEEN',{'epoch':time.time()})
    return stopped
stopped=False
if stop_requested():raise SystemExit(0)
with motor_lab.connect() as probe:
    t=motion_stlink.StlinkMotionTransport(probe,image,layout);client=None
    try:
        emit('INITIAL',t.verify());client=EncoderlessClient(t,layout)
        emit('IMAGE_SHA256',hashlib.sha256(t.image).hexdigest())
        if a.zero_only:
            emit('DIAGNOSTIC',client.neutral_only(cancelled=stop_requested))
            if servo:
                from servo_evidence import read_evidence
                if read_evidence(t)['zero'][6:] != (3,5):
                    raise ValueError("incomplete neutral diagnostic")
            emit('ZERO_ONLY',True)
            raise SystemExit(0)  # finally still sends STOP and checks physical shutdown
        if servo and 'servo_ssi_idle' in Path('symbols.txt').read_text():
            from encoder_idle import qualify
            emit('ENCODER_READY',qualify(t,Path('symbols.txt'),stop_requested))
        prepared=client.prepare_operating(cancelled=stop_requested)
        emit('PREPARED',prepared)
        if tracking:
            if prepared['supply']['cells']!=3:raise ValueError("field tracking requires a 3S supply")
            emit('FIELD_TRACKING',True)
        sensor=SensorCalibrationClient(t,layout,client.motion,encoderless=client,allow_weak=not servo)
        if servo:
            sensor._sensor_sample(client.motion.report())  # before the phase probe
        session=0x434f4e31;seq=1
        probe_result=client.probe(session=session,seq=seq,voltage_mv=a.probe_mv,cancelled=stop_requested)
        emit('PROBE',probe_result)
        for index,hz in enumerate(a.ehz):
            if stop_requested():break
            sample=sensor._sensor_sample(client.motion.report())
            sign=1 if profile['encoder_direction']==1 else -1
            phase=((sample['raw_angle']-profile['electrical_zero'])*sign*profile['pole_pairs']*4)&65535
            seq+=1
            anchor={'index':index,'raw_angle':sample['raw_angle'],'phase':phase}
            emit('ANCHOR',anchor)
            guard=FieldTravel(profile,anchor,hz,a.duration_ms,prepared['supply']['cells']) if servo else None
            sensor.align(session=session,seq=seq,ma=a.ma,phase16=phase,duration_ms=500,cancelled=stop_requested)
            if stop_requested():break
            seq+=1;started=time.monotonic()
            def cancelled():
                return ((a.stop_after_ms>0 and (time.monotonic()-started)*1000>=a.stop_after_ms) or
                        stop_requested())
            def observe(report):
                if report['mode']==6:
                    row=dict(sensor._record(report,'sweep'),index=index,
                        elapsed_ms=report['elapsed_ms'],position=report['position'],speed=report['speed'])
                    emit('SAMPLE',row)
                    if guard:guard.update(row)
            emit('START',{'index':index,'ehz':hz,'duration_ms':a.duration_ms,'ma':a.ma,'epoch':time.time()})
            result=client.motion.execute('openloop',encode_jog(hz,a.ma,a.duration_ms),a.duration_ms,
                session=session,seq=seq,drive=True,on_report=observe,cancelled=cancelled)
            if cancelled():
                emit('STOP_REQUESTED', True)
                break
            if guard:emit('TRAVEL',dict(guard.finish(),index=index))
            emit('DONE',dict(result,index=index,epoch=time.time(),
                             trial_ms=int((time.monotonic()-started)*1000)));time.sleep(1)
            if cancelled():break
    except ValueError as error:
        emit('TRIAL_REJECTED',str(error))
        raise
    except InterruptedError:
        if not stopped:raise
    finally:
        if client:
            client.motion.stop();time.sleep(.05);emit('FINAL',client.read_report())
        emit('BOARD',list(struct.unpack('<16I',t._read(layout['board_report'],64))))
        for line in Path('symbols.txt').read_text().splitlines():
            f=line.split()
            if len(f)==4 and (f[3]=='service' or f[3].startswith('service.lto_priv.')) and int(f[1],16)>=1200:
                emit('CONTROL_FINAL',struct.unpack('<H2x4i3H?x',t._read(int(f[0],16)+312,28)))
            if len(f)==4 and f[3] in ('motion_board_first_fault','motion_adc_trip','motion_pwm_callback_fault','cadence','motion_voltage_residual_events'):
                address,size=int(f[0],16),int(f[1],16)
                emit(f[3],list(struct.unpack('<'+'I'*(size//4),t._read(address,size))))
        if (t.word(0x40012c20)!=0 or t.word(0x40012c44)&32768 or
                t.word(0x4001080c)&128 or t.word(0x40010c0c)&3):
            raise RuntimeError("TIM1 output still enabled after STOP")
        emit('HIGHZ',True)
        if servo:
            from servo_evidence import read_evidence
            emit('SERVO',read_evidence(t))
            if tracking:
                symbols={f[3]:int(f[0],16) for f in (line.split() for line in Path('symbols.txt').read_text().splitlines()) if len(f)==4}
                count=t.word(symbols['servo_history_count'])
                data=list(struct.iter_unpack('<4h',t._read(symbols['servo_history'],256)))
                emit('FIELD_HISTORY',[data[i%32] for i in range(max(0,count-32),count)])
