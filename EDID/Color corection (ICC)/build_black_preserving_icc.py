#!/usr/bin/env python3
"""Build a black/white anchored sRGB->COMAND ICC device-link from optical CTI3 data.
Input values are nonlinear sRGB. Output values are nonlinear device drive.
No changes to EDID, compositor, system files. Requires numpy/scipy/sklearn.
"""
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator, RegularGridInterpolator, LinearNDInterpolator
from scipy.signal import savgol_filter
from scipy.ndimage import gaussian_filter
from sklearn.isotonic import isotonic_regression
import ctypes as C, json, hashlib, sys, time
ROOT=Path(__file__).resolve().parent
LEVELS=np.array([0,8,16,32,64,96,128,192,255])
M=np.array([[.4124564,.3575761,.1804375],[.2126729,.7151522,.0721750],[.0193339,.1191920,.9503041]])
BR=np.array([[.8951,.2664,-.1614],[-.7502,1.7135,.0367],[.0389,-.0685,1.0296]])
def read(path):
    s=Path(path).read_text().split('BEGIN_DATA\n')[1].split('END_DATA')[0]
    a=np.array([list(map(float,l.split())) for l in s.strip().splitlines()])
    return {tuple(np.rint(v[1:4]*2.55).astype(int)):v[4:] for v in a}
def rgblinear(q):
    v=np.asarray(q)/255
    return np.where(v<=.04045,v/12.92,((v+.055)/1.055)**2.4)
def lab(x,w):
    z=x/w
    v=np.where(z>(6/29)**3,np.cbrt(z),z/(3*(6/29)**2)+4/29)
    return np.stack((116*v[...,1]-16,500*(v[...,0]-v[...,1]),200*(v[...,1]-v[...,2])),axis=-1)
class Model:
    def __init__(self,d,omit=()):
        self.d=d; self.b=d[0,0,0]; self.w=d[255,255,255]
        self.curves=[];self.coordinates=[]; self.coord_levels=[]
        for i in range(3):
            a=np.array([d[tuple(n if j==i else 0 for j in range(3))]-self.b for n in range(256)])
            a=savgol_filter(a,13,2,axis=0);a[0]=0;a[-1]=d[tuple(255 if j==i else 0 for j in range(3))]-self.b
            s=a@a[-1]/(a[-1]@a[-1]);s=np.clip(isotonic_regression(s),0,1);s[0]=0;s[-1]=1
            s=.9999*s+.0001*np.arange(256)/255
            self.curves.append(PchipInterpolator(np.arange(256),a))
            self.coordinates.append(PchipInterpolator(np.arange(256),s))
            self.coord_levels.append(s[LEVELS])
        points=np.array(list(__import__('itertools').product(LEVELS,repeat=3)))
        keep=np.array([tuple(p) not in omit for p in points])
        res=np.array([d[tuple(p)] for p in points])-self.add(points)
        coords=self.coords(points)
        if not keep.all():
            self.res=LinearNDInterpolator(coords[keep],res[keep])
            missing=self.res(coords[~keep])
            assert np.isfinite(missing).all()
            res[~keep]=missing
        self.res=RegularGridInterpolator(self.coord_levels,res.reshape(9,9,9,3),bounds_error=False,fill_value=None)
        g=np.arange(256)
        self.gray=np.array([d[n,n,n] for n in g])
        self.gray=savgol_filter(self.gray,11,2,axis=0); self.gray[0]=self.b;self.gray[-1]=self.w
        self.gray[:,1]=isotonic_regression(self.gray[:,1])
        self.gray[0]=self.b;self.gray[-1]=self.w
        self.gray[:,1]=np.maximum.accumulate(self.gray[:,1])
        self.gray[:,1]=np.minimum(self.gray[:,1],self.w[1])
        delta=self.gray-self.base(np.repeat(g[:,None],3,axis=1))
        self.diag=PchipInterpolator(g,delta)
        yy=self.gray[:,1]; yy=.999999*yy+.000001*np.linspace(yy[0],yy[-1],256)
        self.invgray=PchipInterpolator(yy,g)
        self.grayf=PchipInterpolator(g,self.gray)
        self.adapt=np.linalg.inv(BR)@np.diag((BR@(self.w-self.b))/(BR@(M@np.ones(3))))@BR
        self.cm=self.adapt@M
    def coords(self,q):
        return np.stack([self.coordinates[i](q[...,i]) for i in range(3)],axis=-1)
    def add(self,q):
        return self.b+sum(self.curves[i](q[...,i]) for i in range(3))
    def base(self,q):
        return self.add(q)+self.res(self.coords(q))
    def forward(self,q):
        q=np.clip(np.asarray(q),0,255); m=q.mean(axis=-1)
        w=np.exp(-((q.max(axis=-1)-q.min(axis=-1))/26)**2)
        return self.base(q)+w[...,None]*self.diag(m)
    def target(self,q):
        lin=rgblinear(q); ideal=self.b+lin@self.cm.T
        y=np.clip(ideal[...,1],self.b[1],self.w[1])
        g=self.invgray(y)
        native=self.grayf(g)
        neutral=self.b+((y-self.b[1])/(self.w[1]-self.b[1]))[...,None]*(self.w-self.b)
        # Native neutral axis; taper its correction as chroma increases.
        saturation=(lin.max(axis=-1)-lin.min(axis=-1))/np.maximum(lin.max(axis=-1),1e-8)
        return ideal+(1-saturation)[...,None]*(native-neutral)
    def metric(self,xyz):
        return lab(xyz,self.w)*np.array([2.4,1.,1.])
    def solve(self,q):
        q=np.asarray(q,dtype=float);t=self.metric(self.target(q))
        ref=self.invgray(self.b[1]+rgblinear(q)*(self.w[1]-self.b[1]))
        x=np.clip(ref,0,255)
        # Damped, projected least squares in whitened perceptual coordinates.
        # The weak drive regularizer disambiguates near-black plateau solutions.
        lam=.0004
        def error(x):
            f=self.metric(self.forward(x))-t
            return np.sum(f*f,axis=-1)+lam*np.sum((x-ref)**2,axis=-1)
        e=error(x)
        for k in range(22):
            f=self.metric(self.forward(x))-t
            cols=[]
            for j in range(3):
                hi=x.copy();lo=x.copy();hi[:,j]=np.minimum(255,hi[:,j]+.6);lo[:,j]=np.maximum(0,lo[:,j]-.6)
                cols.append((self.metric(self.forward(hi))-self.metric(self.forward(lo)))/(hi[:,j]-lo[:,j])[:,None])
            J=np.stack(cols,axis=-1); jt=J.transpose(0,2,1)
            H=jt@J+(.005+lam)*np.eye(3)
            grad=(jt@f[...,None])[...,0]+lam*(x-ref)
            active=((x<.001)&(grad>0))|((x>254.999)&(grad<0))
            free=(~active).astype(float)
            H=H*free[:,:,None]*free[:,None,:]+np.eye(3)*active[:,None,:]
            grad=grad*free
            step=np.linalg.solve(H,grad[...,None])[...,0]
            step=np.clip(step,-35,35)
            for scale in [1.,.5,.25]:
                y=np.clip(x-step*scale,0,255); ee=error(y);mask=ee<e-1e-9
                x[mask]=y[mask];e[mask]=ee[mask]
        # Exactly neutral input uses native measured gray luminance inverse.
        neutral=(q[:,0]==q[:,1])&(q[:,1]==q[:,2])
        x[neutral]=ref[neutral]
        x[np.all(q==0,axis=1)]=0;x[np.all(q==255,axis=1)]=255
        return x
def write_icc(path, lut, grid):
    l=C.CDLL('liblcms2.so.2'); P=C.c_void_p; U=C.c_uint32
    def bind(n,r,*a):
        f=getattr(l,n);f.argtypes=list(a);f.restype=r;return f
    create=bind('cmsCreateProfilePlaceholder',P,P)
    pipe=bind('cmsPipelineAlloc',P,P,U,U)
    clut=bind('cmsStageAllocCLut16bit',P,P,U,U,U,P)
    curves=bind('cmsStageAllocToneCurves',P,P,U,P)
    ins=bind('cmsPipelineInsertStage',C.c_int,P,C.c_int,P)
    tag=bind('cmsWriteTag',C.c_int,P,U,P)
    save=bind('cmsSaveProfileToFile',C.c_int,P,C.c_char_p)
    close=bind('cmsCloseProfile',C.c_int,P)
    free=bind('cmsPipelineFree',None,P)
    mlu=bind('cmsMLUalloc',P,P,U)
    mlu_set=bind('cmsMLUsetASCII',C.c_int,P,C.c_char_p,C.c_char_p,C.c_char_p)
    mlu_free=bind('cmsMLUfree',None,P)
    def sig(s): return int.from_bytes(s.encode(),'big')
    h=create(None)
    bind('cmsSetProfileVersion',None,P,C.c_double)(h,4.3)
    bind('cmsSetDeviceClass',None,P,U)(h,sig('link'))
    bind('cmsSetColorSpace',None,P,U)(h,sig('RGB '))
    bind('cmsSetPCS',None,P,U)(h,sig('RGB '))
    bind('cmsSetHeaderRenderingIntent',None,P,U)(h,0)
    p=pipe(None,3,3)
    a=np.ascontiguousarray(np.rint(lut*65535/255).clip(0,65535),dtype=np.uint16)
    assert ins(p,1,curves(None,3,None))
    assert ins(p,1,clut(None,grid,3,3,a.ctypes.data))
    assert ins(p,1,curves(None,3,None))
    assert tag(h,sig('A2B0'),p)
    for name,value in [('desc','COMAND Dark Black Preserving sRGB to Device R3'),('cprt','COMAND measured calibration, 2026')]:
        u=mlu(None,1);assert mlu_set(u,b'en',b'US',value.encode());assert tag(h,sig(name),u);mlu_free(u)
    assert save(h,str(path).encode());free(p);close(h)
def transform(path,q):
    l=C.CDLL('liblcms2.so.2');P=C.c_void_p;U=C.c_uint32
    l.cmsOpenProfileFromFile.argtypes=[C.c_char_p,C.c_char_p];l.cmsOpenProfileFromFile.restype=P
    l.cmsCreateTransform.argtypes=[P,U,P,U,U,U];l.cmsCreateTransform.restype=P
    l.cmsDoTransform.argtypes=[P,P,P,U]
    l.cmsCloseProfile.argtypes=[P];l.cmsDeleteTransform.argtypes=[P]
    h=l.cmsOpenProfileFromFile(str(path).encode(),b'r');assert h
    fmt=(4<<16)|(3<<3)|1
    t=l.cmsCreateTransform(h,fmt,None,fmt,0,0);assert t
    src=np.ascontiguousarray(q,dtype=np.uint8);dst=np.empty_like(src)
    l.cmsDoTransform(t,src.ctypes.data,dst.ctypes.data,len(src))
    l.cmsDeleteTransform(t);l.cmsCloseProfile(h)
    return dst
def metrics(m,q,drive):
    target=m.target(q); actual=m.forward(drive)
    dl=actual[:,1]-target[:,1]; de=np.linalg.norm(lab(actual,m.w)-lab(target,m.w),axis=1)
    return {'n':len(q),'Y_rmse_pct':float(np.sqrt(np.mean(dl**2))),'Lab76_mean':float(de.mean()),'Lab76_p95':float(np.percentile(de,95)),'Lab76_max':float(de.max())}
def main():
    grid=int(sys.argv[1]) if len(sys.argv)>1 else 33
    d=read(ROOT/'COMAND-full.ti3');hold=read(ROOT/'COMAND-holdout.ti3')
    h=Model(d,set(hold));q=np.array(list(hold)); a=np.array(list(hold.values()))
    pred=h.forward(q);de=np.linalg.norm(lab(pred,h.w)-lab(a,h.w),axis=1)
    print('Holdout model',len(q),'Lab76 mean',de.mean(),'max',de.max(),'Y RMSE',np.sqrt(np.mean((pred[:,1]-a[:,1])**2)),flush=True)
    m=Model(d)
    vals=np.linspace(0,255,grid);q=np.stack(np.meshgrid(vals,vals,vals,indexing='ij'),axis=-1).reshape(-1,3)
    chunks=[]
    for i in range(0,len(q),8192):
        chunks.append(m.solve(q[i:i+8192]))
        print('inverse nodes',min(i+8192,len(q)),'/',len(q),flush=True)
    lut=np.concatenate(chunks)
    ref=m.invgray(m.b[1]+rgblinear(q)*(m.w[1]-m.b[1]))
    residual=(lut-ref).reshape(grid,grid,grid,3)
    sm=gaussian_filter(residual,sigma=(.8,.8,.8,0),mode='nearest').reshape(-1,3)
    # Smooth corrections, not the measured steep shadow ramp, and retain neutral nodes.
    weight=np.clip(np.ptp(q,axis=1)/24,0,1)*np.clip(q.max(axis=1)/24,0,1)
    lut=np.clip(lut+weight[:,None]*(sm-residual.reshape(-1,3)),0,255)
    path=ROOT/f'COMAND-dark-preserving-{grid}.icc';write_icc(path,lut,grid)
    gray=np.repeat(np.arange(256)[:,None],3,axis=1)
    rng=np.random.default_rng(20261218)
    mixed=rng.integers(0,256,(3000,3))
    g=transform(path,gray);rgb=transform(path,mixed)
    report={'grid':grid,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'holdout_Lab76_mean':float(de.mean()),'holdout_Lab76_max':float(de.max()),'gray_baseline':metrics(m,gray,gray),'gray_corrected':metrics(m,gray,g),'shadow_baseline':metrics(m,gray[:40],gray[:40]),'shadow_corrected':metrics(m,gray[:40],g[:40]),'mixed_baseline':metrics(m,mixed,mixed),'mixed_corrected':metrics(m,mixed,rgb),'gray_unique':len(np.unique(g,axis=0)),'gray_Y_reversals':int(np.sum(np.diff(m.forward(g)[:,1])<-.01)),'black':g[0].tolist(),'white':g[-1].tolist(),'gray_first40':g[:40].tolist()}
    print(json.dumps(report,indent=2),flush=True)
    (ROOT/f'COMAND-dark-preserving-{grid}.json').write_text(json.dumps(report,indent=2))
    assert np.all(g[0]==0) and np.all(g[-1]==255)
    assert report['gray_Y_reversals']==0
    assert report['shadow_corrected']['Y_rmse_pct']<report['shadow_baseline']['Y_rmse_pct']*.5
    assert report['mixed_corrected']['Lab76_mean']<report['mixed_baseline']['Lab76_mean']
if __name__=='__main__':main()
