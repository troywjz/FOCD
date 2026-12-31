"""Bounded ST-LINK transport for a separately commissioned motion image.

No device is opened on import or with --check-files. The existing music-only
image has no motion manifest and is rejected before any connection attempt.
"""
from __future__ import annotations
import argparse
import hashlib
import json
from pathlib import Path
import secrets
import struct
import sys
import time

import motor_lab
from motion_console import MotionClient, MotionError


def require(ok,message):
    if not ok: raise MotionError(message)


def load_manifest(path):
    path=Path(path)
    data=json.loads(path.read_text(encoding="utf-8"))
    require(data.get("target")=="STM32F103TBU6" and data.get("abi")==1,"target/ABI mismatch")
    motion=data.get("motion")
    require(isinstance(motion,dict) and motion.get("abi")==1,
            "This image has no motion interface. Use its music controller only.")
    root=path.parent.resolve()
    image=root/data.get("image","motion.bin")
    require(image.resolve().is_relative_to(root),"image path outside release")
    raw=image.read_bytes()
    require(1024<=len(raw)<=131072 and len(raw)%4==0 and
            hashlib.sha256(raw).hexdigest()==data["sha256"][image.name],"image checksum/size mismatch")
    stack,reset=struct.unpack_from("<2I",raw)
    require(stack==0x20005000 and reset&1 and 0x08000000<reset<0x08000000+len(raw),"invalid vectors")
    up,report=motion.get("upload"),motion.get("report")
    for a,n in ((up,32),(report,64)):
        require(type(a) is int and a%4==0 and 0x20000000<=a<=0x20005000-n,"invalid SRAM interface")
    regions=[(up,32),(report,64)]
    board_keys={'installation','installation_size','board_report','board_abi'}
    if board_keys.intersection(motion):
        require(board_keys.issubset(motion) and motion['board_abi']==1 and
                motion['installation_size']==120,'incomplete board interface')
        for key,size in (('installation',120),('board_report',64)):
            address=motion[key]
            require(type(address) is int and address%4==0 and
                    0x20000000<=address<=0x20005000-size,'invalid board SRAM interface')
            regions.append((address,size))
    extra=[]
    if 'snapshot' in motion or 'snapshot_size' in motion:
        require(motion.get('snapshot_size')==8,'invalid snapshot ABI')
        extra.append(('snapshot',8))
    music_keys={'music_upload','music_report','music_abi'}
    if music_keys.intersection(motion):
        require(music_keys.issubset(motion) and motion['music_abi']==1 and
                'snapshot' in motion,'incomplete music interface')
        extra.extend((('music_upload',104),('music_report',64)))
    electrical_keys={'encoderless_report','encoderless_matrix','encoderless_abi'}
    if electrical_keys.intersection(motion):
        require(electrical_keys.issubset(motion) and motion['encoderless_abi']==1 and
                'snapshot' in motion,'incomplete encoderless interface')
        extra.extend((('encoderless_report',64),('encoderless_matrix',72)))
    sensor_keys={'sensor_report','sensor_abi'}
    if sensor_keys.intersection(motion):
        require(sensor_keys.issubset(motion) and motion['sensor_abi']==1 and
                'snapshot' in motion,'incomplete sensor snapshot interface')
        extra.append(('sensor_report',32))
    if 'supply_report' in motion or 'supply_abi' in motion:
        require(motion.get('supply_abi')==1 and 'supply_report' in motion,'invalid supply ABI')
        extra.append(('supply_report',32))
    for key,size in extra:
        address=motion.get(key)
        require(type(address) is int and address%4==0 and
                0x20000000<=address<=0x20005000-size,'invalid extra SRAM interface')
        regions.append((address,size))
    for i,(address,size) in enumerate(regions):
        for other,count in regions[i+1:]:
            require(address+size<=other or other+count<=address,'overlapping interfaces')
    return raw,motion


class StlinkMotionTransport:
    """Whitelisted command and board preparation records after image verification."""
    def __init__(self,probe,image,layout):
        self.probe,self.image,self.layout=probe,image,layout
        self.verified=False
        self.upload,self.state=layout["upload"],layout["report"]

    def _read(self,a,n):
        require(type(a) is int and type(n) is int and a%4==n%4==0 and n>0,"unaligned SWD read")
        out=bytearray()
        for off in range(0,n,512):
            size=min(512,n-off)
            block=self.probe.read_mem32(a+off,size,0,0)
            require(len(block)==size,"short SWD read")
            out.extend(block)
        return bytes(out)

    def word(self,a): return struct.unpack("<I",self._read(a,4))[0]

    def verify(self):
        self.verified=False
        require(self.word(0xe0042000)==0x20036410 and self.word(0x1ffff7e0)&65535==128,"device mismatch")
        require(self._read(0x4002201c,8)==struct.pack("<2I",0x03fffffc,0xffffffff),"option state mismatch")
        require(not self.word(0xe000edf0)&0xa0000 and not self.word(0xe0042004)&0x1d00,
                "core halted/locked or protection timers frozen")
        require(self._read(0x08000000,len(self.image))==self.image,"target image mismatch")
        self.verified=True
        try:
            return self.client().report()
        except BaseException:
            self.verified=False
            raise

    def read(self,a,n):
        regions=[(self.upload,32),(self.state,64)]
        if 'installation' in self.layout:
            regions.extend(((self.layout['installation'],120),(self.layout['board_report'],64)))
        for key,size in (('snapshot',8),('music_upload',104),('music_report',64),
                         ('encoderless_report',64),('encoderless_matrix',72),('sensor_report',32),('supply_report',32)):
            if key in self.layout:regions.append((self.layout[key],size))
        require(self.verified and any(start<=a and a+n<=start+size for start,size in regions),
                "read outside verified mailbox")
        return self._read(a,n)

    def write(self,a,data):
        require(self.verified,"target not verified")
        valid=(a==self.upload and len(data)==32 and data[:4]==bytes(4)) or \
              (a==self.upload and len(data)==4 and struct.unpack("<I",data)[0] in (0x314f544d,0x504f5453)) or \
              (a==self.upload+24 and len(data)==4)
        if 'installation' in self.layout:
            valid=valid or (a==self.layout['board_report']+4 and data in (b'SSI1', b'SSI2'))
            valid=valid or (a==self.layout['installation'] and len(data)==120) or \
                  (a==self.layout['board_report']+4 and data in (struct.pack('<I',0x31544f4d),struct.pack('<I',0x314c4f4d),struct.pack('<I',0x31434f4d),struct.pack('<I',0x324c4f4d),struct.pack('<I',0x334c4f4d),struct.pack('<I',0x3150564d)))
        if 'snapshot' in self.layout:
            valid=valid or (a==self.layout['snapshot'] and len(data)==4)
        if 'music_upload' in self.layout:
            valid=valid or (a==self.layout['music_upload'] and len(data)==104 and data[:4]==bytes(4)) or \
                  (a==self.layout['music_upload'] and data==struct.pack('<I',0x3143554d))
        require(valid,"write outside motion command protocol")
        self.probe.write_mem32(a,list(data),0,0)

    def client(self,*,encoderless=None):
        return MotionClient(self,self.upload,self.state,calibrated=self.layout.get("commissioned") is True,
                            snapshot_addr=self.layout.get('snapshot'),
                            encoderless=self.layout.get('encoderless_abi')==1 if encoderless is None else encoderless)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest",type=Path)
    p.add_argument("action",choices=("status","stop","current","velocity","position","relative","haptic"))
    p.add_argument("target",type=int,nargs="?",default=0)
    p.add_argument("--duration-ms",type=int,default=500)
    p.add_argument("--drive",action="store_true")
    p.add_argument("--check-files",action="store_true")
    a=p.parse_args(argv)
    try:
        require(a.drive==(a.action not in ("status","stop")),"explicit --drive required only for motion")
        image,layout=load_manifest(a.manifest)
        if a.check_files:
            print("Motion image and input/report regions checked offline.")
            return 0
        if a.drive:
            require(layout.get("commissioned") is True,"image has no commissioning evidence")
            print("即将向固定无桨的电机发送一次运动命令，请确认可立即断电。Ctrl+C 请求停止。",flush=True)
            for n in (3,2,1): print(n,flush=True);time.sleep(1)
        with motor_lab.connect() as probe:
            transport=StlinkMotionTransport(probe,image,layout)
            state=transport.verify()
            client=transport.client()
            if a.action=="stop":
                client.stop()
                for _ in range(20):
                    time.sleep(.01)
                    state=client.report()
                    if state["mode"]==0: break
                require(state["mode"]==0,"target did not acknowledge stop")
            elif a.action!="status":
                session=state["session"] or secrets.randbits(32) or 1
                seq=((state["seq"]+1)&0xffffffff) if state["accepted"] else 1
                state=client.execute(a.action,a.target,a.duration_ms,session=session,seq=seq,drive=True)
            print(json.dumps(state,ensure_ascii=False,indent=2))
            return int(bool(state["motion_fault"] or state["runtime_fault"]))
    except KeyboardInterrupt:
        print("操作已中断，请检查实际关断状态。",file=sys.stderr)
        return 130
    except Exception as exc:
        detail=str(exc) if isinstance(exc,(ValueError,MotionError,motor_lab.LabError)) else type(exc).__name__
        print(f"停止，{detail}",file=sys.stderr)
        return 1


if __name__=="__main__": raise SystemExit(main())
