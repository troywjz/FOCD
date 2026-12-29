"""Build a local, uncommissioned manifest from linked ARM symbol addresses."""
import argparse
import hashlib
import json
from pathlib import Path
import struct


def symbols(text):
    found={}
    for row in text.splitlines():
        f=row.split()
        if len(f)==4 and f[-1] in ('motion_upload','motion_report'):
            a,size,kind,name=f
            if name in found or kind not in ('B','D'):raise ValueError('invalid symbol '+name)
            found[name]=(int(a,16),int(size,16))
    if set(found)!={'motion_upload','motion_report'}:raise ValueError('missing motion symbols')
    for name,n in [('motion_upload',32),('motion_report',64)]:
        a,size=found[name]
        if size!=n or a%4 or not 0x20000000<=a<=0x20005000-size:raise ValueError('invalid '+name)
    u,s=found['motion_upload'][0],found['motion_report'][0]
    if not(u+32<=s or s+64<=u):raise ValueError('overlap')
    return u,s


def board_symbols(text, upload, report):
    sizes={'motion_installation':120,'motion_board_report':64,'motion_snapshot':8,
           'motion_music_upload':104,'motion_music_report':64,
           'encoderless_report':64,'encoderless_matrix':72,'motion_sensor_report':32,
           'motion_supply_report':32}
    found={}
    for row in text.splitlines():
        fields=row.split()
        if len(fields)==4 and fields[-1] in sizes:
            address,size,kind,name=fields
            if name in found or kind not in ('B','D'):raise ValueError('invalid '+name)
            address,size=int(address,16),int(size,16)
            if size!=sizes[name] or address%4 or not 0x20000000<=address<=0x20005000-size:
                raise ValueError('invalid '+name)
            found[name]=address
    if not found:return {}
    board={'motion_installation','motion_board_report'}
    if board.intersection(found) and not board.issubset(found):raise ValueError('incomplete board interface')
    music={'motion_music_upload','motion_music_report'}
    if music.intersection(found) and not (music|{'motion_snapshot'}).issubset(found):
        raise ValueError('incomplete music snapshot interface')
    electrical={'encoderless_report','encoderless_matrix'}
    if electrical.intersection(found) and not (electrical|{'motion_snapshot'}).issubset(found):
        raise ValueError('incomplete encoderless interface')
    regions=[(upload,32),(report,64),*((a,sizes[name]) for name,a in found.items())]
    for i,(a,n) in enumerate(regions):
        for b,m in regions[i+1:]:
            if not(a+n<=b or b+m<=a):raise ValueError('overlapping board interface')
    result={}
    if 'motion_supply_report' in found:
        result.update(supply_report=found['motion_supply_report'],supply_abi=1)
    if board.issubset(found):
        result.update(installation=found['motion_installation'],installation_size=120,
                      board_report=found['motion_board_report'],board_abi=1)
    if 'motion_snapshot' in found:
        result.update(snapshot=found['motion_snapshot'],snapshot_size=8)
    if music.issubset(found):
        result.update(music_upload=found['motion_music_upload'],music_report=found['motion_music_report'],music_abi=1)
    if electrical.issubset(found):
        result.update(encoderless_report=found['encoderless_report'],encoderless_matrix=found['encoderless_matrix'],encoderless_abi=1)
    if 'motion_sensor_report' in found:
        if 'motion_snapshot' not in found:raise ValueError('sensor report requires shared snapshot')
        result.update(sensor_report=found['motion_sensor_report'],sensor_abi=1)
    return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('image',type=Path)
    p.add_argument('nm_listing',type=Path,help='arm-none-eabi-nm -S --defined-only linked.elf')
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args(argv)
    try:
        if a.output.parent.resolve()!=a.image.parent.resolve():raise ValueError('output must be beside image')
        raw=a.image.read_bytes()
        if not 1024<=len(raw)<=131072 or len(raw)%4:raise ValueError('invalid image length')
        sp,entry=struct.unpack_from('<2I',raw)
        if sp!=0x20005000 or not entry&1 or not 0x08000000<entry<0x08000000+len(raw):
            raise ValueError('invalid vectors')
        listing=a.nm_listing.read_text(encoding='utf-8')
        u,s=symbols(listing)
        doc={'target':'STM32F103TBU6','abi':1,'image':a.image.name,
             'sha256':{a.image.name:hashlib.sha256(raw).hexdigest()},
             'motion':{'abi':1,'upload':u,'report':s,'commissioned':False}}
        doc['motion'].update(board_symbols(listing,u,s))
        with a.output.open('x',encoding='ascii') as out:json.dump(doc,out,indent=2)
        print('Uncommissioned interface manifest created offline. No hardware accessed.')
        return 0
    except (OSError,ValueError) as e:p.error(str(e))


if __name__=='__main__':raise SystemExit(main())
