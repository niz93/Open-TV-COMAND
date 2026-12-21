#!/usr/bin/env python3
"""Pixel alignment chart for the active DRM mode."""
import argparse
import fcntl
import struct
import re
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

def chart(w,h,step):
    im=Image.new('RGB',(w,h))
    d=ImageDraw.Draw(im)
    font=ImageFont.load_default()
    x0,y0=20,20
    end=h-17
    a,b=y0+(end-y0)//3,y0+2*(end-y0)//3
    for y in range(y0,end):
        for x in range(x0,w-1):
            xx,yy=(x-x0)//step,(y-y0)//step
            v=255*((xx if y<a else yy if y<b else xx+yy)&1)
            im.putpixel((x,y),(v,v,v))
    for x in range(x0,w-1,8):
        major=(x-x0)%32==0
        d.line((x,y0-(12 if major else 6),x,y0),fill='white')
        if major:
            d.text((x-8,1),f'{x-x0:03}',font=font,fill='white')
            d.line((x,y0,x,end-1),fill=(96,96,96))
    for y in range(y0,end,8):
        major=(y-y0)%32==0
        d.line((x0-(9 if major else 6),y,x0,y),fill='white')
        if major:
            d.text((0,y-5),f'{y-y0:03}',font=font,fill='white')
            d.line((x0,y,w-2,y),fill=(96,96,96))
    d.line((w//2,y0,w//2,end-1),fill='yellow')
    d.line((x0,h//2,w-2,h//2),fill='yellow')
    for i,c in enumerate(['red','lime','blue','white','cyan','magenta','yellow']):
        d.rectangle((x0+(w-1-x0)*i//7,end,x0+(w-1-x0)*(i+1)//7-1,h-2),fill=c)
    d.rectangle((0,0,w-1,h-1),outline='white')
    for x,y,c in [(1,1,'red'),(w-8,1,'lime'),(1,h-8,'blue'),(w-8,h-8,'magenta')]:
        d.rectangle((x,y,x+6,y+6),fill=c)
    return im


import ctypes as C
import os, mmap, signal, time
U=C.c_uint32
I=C.c_int
P=C.POINTER
class Mode(C.Structure):
    _fields_=[('clock',U)]+[(n,C.c_uint16) for n in ('hdisplay','hsync_start','hsync_end','htotal','hskew','vdisplay','vsync_start','vsync_end','vtotal','vscan')]+[('vrefresh',U),('flags',U),('type',U),('name',C.c_char*32)]
class Resources(C.Structure):
    _fields_=sum(([('count_'+n,I),(n,P(U))] for n in ('fbs','crtcs','connectors','encoders')),[])+[(n,U) for n in ('min_width','max_width','min_height','max_height')]
class Connector(C.Structure):
    _fields_=[(n,U) for n in ('connector_id','encoder_id','connector_type','connector_type_id')]+[('connection',I),('mmWidth',U),('mmHeight',U),('subpixel',I),('count_modes',I),('modes',P(Mode)),('count_props',I),('props',P(U)),('prop_values',P(C.c_uint64)),('count_encoders',I),('encoders',P(U))]
class Encoder(C.Structure):
    _fields_=[(n,U) for n in ('encoder_id','encoder_type','crtc_id','possible_crtcs','possible_clones')]
class Crtc(C.Structure):
    _fields_=[(n,U) for n in ('crtc_id','buffer_id','x','y','width','height')]+[('mode_valid',I),('mode',Mode),('gamma_size',I)]
class Create(C.Structure):
    _fields_=[(n,U) for n in ('height','width','bpp','flags','handle','pitch')]+[('size',C.c_uint64)]
class Map(C.Structure):
    _fields_=[('handle',U),('pad',U),('offset',C.c_uint64)]
def drm():
    d=C.CDLL('libdrm.so.2',use_errno=True)
    for n,t in [('Resources',Resources),('Connector',Connector),('Encoder',Encoder),('Crtc',Crtc)]:
        f=getattr(d,'drmModeGet'+n); f.restype=P(t); f.argtypes=[I]+([] if n=='Resources' else [U])
        f=getattr(d,'drmModeFree'+n); f.argtypes=[P(t)]; f.restype=None
    d.drmModeSetCrtc.argtypes=[I,U,U,U,U,P(U),I,P(Mode)]
    d.drmModeAddFB.argtypes=[I,U,U,C.c_uint8,C.c_uint8,U,U,P(U)]
    d.drmModeRmFB.argtypes=[I,U]
    d.drmIoctl.argtypes=[I,C.c_ulong,C.c_void_p]
    d.drmSetMaster.argtypes=[I]
    d.drmDropMaster.argtypes=[I]
    d.drmModeGetConnectorTypeName.argtypes=[U]; d.drmModeGetConnectorTypeName.restype=C.c_char_p
    return d
def check(rc,label):
    if rc: raise OSError(C.get_errno(),label)
def get(d,n,fd,*args):
    p=getattr(d,'drmModeGet'+n)(fd,*args)
    if not p: raise OSError(C.get_errno(),'Get '+n)
    try:
        v=p.contents
        if n=='Resources': return list(v.connectors[:v.count_connectors]),list(v.crtcs[:v.count_crtcs])
        if n=='Connector':
            name=(d.drmModeGetConnectorTypeName(v.connector_type) or b'Unknown').decode()+'-'+str(v.connector_type_id)
            return name,v.connection,v.encoder_id,list(v.encoders[:v.count_encoders]),[Mode.from_buffer_copy(m) for m in v.modes[:v.count_modes]]
        return type(v).from_buffer_copy(v)
    finally: getattr(d,'drmModeFree'+n)(p)
def label(m):
    return f'{m.hdisplay}x{m.vdisplay}'+('i' if m.flags&16 else 'p')
def hz(m):
    return m.clock*1000/(m.htotal*m.vtotal)*(2 if m.flags&16 else 1)/(2 if m.flags&32 else 1)/max(1,m.vscan)
def key(m):
    return tuple(getattr(m,n) for n,_ in Mode._fields_ if n not in ('name','type','vrefresh'))
def ioctl(d,fd,n,obj):
    check(d.drmIoctl(fd,0xc0000000|(C.sizeof(obj)<<16)|(ord('d')<<8)|n,C.byref(obj)),'dumb buffer ioctl')
def choose(items,prompt,default=None):
    for i,s in enumerate(items,1): print(f' [{i}] {s}')
    while True:
        s=input(prompt+ (f' [{default+1}]' if default is not None else '')+': ').strip()
        if not s and default is not None: return default
        if s=='0': raise SystemExit(0)
        if s.isdigit() and 1<=int(s)<=len(items): return int(s)-1
def main():
    p=argparse.ArgumentParser(description='DRM/KMS pixel alignment chart')
    p.add_argument('--connector'); p.add_argument('--card')
    p.add_argument('--list-modes',action='store_true'); p.add_argument('--mode')
    p.add_argument('--png'); p.add_argument('--size'); p.add_argument('--step',type=int,choices=[1,2],default=1)
    a=p.parse_args()
    if a.size:
        if not a.png: p.error('--size requires --png')
        w,h=map(int,a.size.lower().split('x'))
        if min(w,h)<64: p.error('Resolution too small')
        chart(w,h,a.step).save(a.png); return
    d=drm(); devices=[]
    for path in ([Path(a.card)] if a.card else sorted(Path('/dev/dri').glob('card*'))):
        try:
            fd=os.open(path,os.O_RDWR)
            try:
                ids,crtcs=get(d,'Resources',fd)
                for cid in ids:
                    name,status,enc,encs,modes=get(d,'Connector',fd,cid)
                    if status==1 and modes and (not a.connector or name==a.connector):
                        devices.append((path,cid,name))
            finally: os.close(fd)
        except OSError as e: print(f'{path}: {e}')
    if not devices: p.error('No accessible connected DRM display')
    if a.list_modes:
        for path,cid,name in devices:
            fd=os.open(path,os.O_RDWR)
            try:
                _,_,enc,_,modes=get(d,'Connector',fd,cid)
                cr=get(d,'Crtc',fd,get(d,'Encoder',fd,enc).crtc_id) if enc and get(d,'Encoder',fd,enc).crtc_id else None
                print(path,name)
                for m in modes: print(f'  {label(m)} {hz(m):.2f} Hz'+(' preferred' if m.type&8 else '')+(' current' if cr and cr.mode_valid and key(m)==key(cr.mode) else ''))
            finally: os.close(fd)
        return
    path,cid,name=devices[choose([f'{x[0]} {x[2]}' for x in devices],'Select display (0 exits)') if len(devices)>1 else 0]
    fd=os.open(path,os.O_RDWR)
    try:
        _,_,enc,encs,modes=get(d,'Connector',fd,cid)
        ids,crtcs=get(d,'Resources',fd)
        crid=get(d,'Encoder',fd,enc).crtc_id if enc else 0
        used={}
        for other in ids:
            _,_,oe,_,_=get(d,'Connector',fd,other)
            if oe:
                oc=get(d,'Encoder',fd,oe).crtc_id
                if oc: used.setdefault(oc,[]).append(other)
        if not crid:
            for e in encs:
                mask=get(d,'Encoder',fd,e).possible_crtcs
                crid=next((c for i,c in enumerate(crtcs) if mask&(1<<i) and c not in used),0)
                if crid: break
        if not crid: raise RuntimeError('No available CRTC')
        old=get(d,'Crtc',fd,crid)
        if any(c!=cid for c in used.get(crid,[])): raise RuntimeError('Shared CRTC; refusing to alter another display')
        current=next((i for i,m in enumerate(modes) if old.mode_valid and key(m)==key(old.mode)),None)
        descriptions=[f'{label(m)} {hz(m):.2f} Hz'+(' preferred' if m.type&8 else '')+(' current' if i==current else '') for i,m in enumerate(modes)]
        if a.mode:
            matches=[i for i,m in enumerate(modes) if a.mode.lower() in (label(m),label(m).removesuffix('p'))]
            if len(matches)!=1: p.error('Mode missing or ambiguous; use interactive selection')
            idx=matches[0]
        else: idx=choose(descriptions,'Select video mode (0 exits)',current)
        m=modes[idx]; w,h=m.hdisplay,m.vdisplay
        if min(w,h)<64: p.error('Resolution too small')
        im=chart(w,h,a.step)
        if a.png: im.save(a.png); return
        check(d.drmSetMaster(fd),'Cannot acquire DRM master; stop the display application manually')
        buf=Create(h,w,32,0); fb=U(); changed=False
        try:
            ioctl(d,fd,0xb2,buf)
            check(d.drmModeAddFB(fd,w,h,24,32,buf.pitch,buf.handle,C.byref(fb)),'Add framebuffer')
            mp=Map(buf.handle,0,0); ioctl(d,fd,0xb3,mp)
            with mmap.mmap(fd,buf.size,flags=mmap.MAP_SHARED,prot=mmap.PROT_READ|mmap.PROT_WRITE,offset=mp.offset) as mem:
                raw=im.tobytes('raw','BGRX')
                for y in range(h): mem[y*buf.pitch:y*buf.pitch+w*4]=raw[y*w*4:(y+1)*w*4]
                conn=(U*1)(cid)
                check(d.drmModeSetCrtc(fd,crid,fb.value,0,0,conn,1,C.byref(m)),'Set mode')
                changed=True
                print(f'{name}: {descriptions[idx]}; Ctrl+C to exit',flush=True)
                while True: time.sleep(1)
        finally:
            try:
                if changed:
                    prev=used.get(crid,[])
                    arr=(U*len(prev))(*prev)
                    check(d.drmModeSetCrtc(fd,crid,old.buffer_id,old.x,old.y,arr,len(prev),C.byref(old.mode)) if old.mode_valid else d.drmModeSetCrtc(fd,crid,0,0,0,None,0,None),'Restore CRTC')
            finally:
                if fb.value: d.drmModeRmFB(fd,fb.value)
                if buf.handle: ioctl(d,fd,0xb4,U(buf.handle))
                d.drmDropMaster(fd)
    finally: os.close(fd)
if __name__=='__main__':
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try: main()
    except KeyboardInterrupt: pass
    except (OSError,RuntimeError) as e: raise SystemExit(str(e))
