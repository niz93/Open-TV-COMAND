#!/usr/bin/env python3
"""COMAND optical measurement campaign — R1. Python 3 standard library only."""
import argparse, csv, datetime as dt, fcntl, hashlib, itertools, json, math
import os, random, re, select, shlex, shutil, signal, statistics, subprocess, sys
import tarfile, time
from pathlib import Path

VERSION = "ICC-LINK-2.0"
HOME = Path.home()
R6_SHA = "f6f9bd637debcce8419a80e118bf959f1be90831d7c96497431c84a81121f850"
BLACK, WHITE = (0,0,0), (255,255,255)
LEVELS = (0,8,16,32,64,96,128,192,255)
SEED = 61120261217
STAGES = ("stability","gray","rgb","cube","validate","pilot")
DEFAULT_RENDERER = HOME / "wayland-patch"
LOG = HOME / ".config/LIVI/log/compositor.log"
BASELINE = ("stability","gray","rgb","cube")
FIELDS = ("utc","r","g","b","r_code","g_code","b_code")
COLUMNS = ("stage","block","sample_id","kind","target_id","utc","r_code","g_code","b_code","X","Y","Z","drive_r","drive_g","drive_b")


def icc_rgb(q, profile):
    import ctypes as c
    from functools import lru_cache
    return list(icc_transform(profile,tuple(q)))

from functools import lru_cache
@lru_cache(maxsize=4096)
def icc_transform(profile,q):
    import ctypes as c
    l=c.CDLL("liblcms2.so.2")
    P=c.c_void_p; U=c.c_uint32
    l.cmsCreate_sRGBProfile.restype=P
    l.cmsOpenProfileFromFile.argtypes=[c.c_char_p,c.c_char_p];l.cmsOpenProfileFromFile.restype=P
    l.cmsCreateTransform.argtypes=[P,U,P,U,U,U];l.cmsCreateTransform.restype=P
    l.cmsDoTransform.argtypes=[P,P,P,U]
    l.cmsDeleteTransform.argtypes=[P];l.cmsCloseProfile.argtypes=[P]
    l.cmsGetDeviceClass.argtypes=[P];l.cmsGetDeviceClass.restype=U
    l.cmsGetColorSpace.argtypes=[P];l.cmsGetColorSpace.restype=U
    l.cmsGetPCS.argtypes=[P];l.cmsGetPCS.restype=U
    h=l.cmsOpenProfileFromFile(os.fsencode(profile),b"r")
    require(h,"Cannot open ICC")
    sig=lambda x:int.from_bytes(x,"big")
    fmt=(4<<16)|(3<<3)|1
    t=None
    try:
        require(l.cmsGetDeviceClass(h)==sig(b"link") and l.cmsGetColorSpace(h)==sig(b"RGB ") and l.cmsGetPCS(h)==sig(b"RGB "),"Expected RGB to RGB device-link ICC")
        t=l.cmsCreateTransform(h,fmt,None,fmt,0,0)
        require(t,"Cannot create device-link ICC transform")
        src=(c.c_ubyte*3)(*q);dst=(c.c_ubyte*3)()
        l.cmsDoTransform(t,src,dst,1)
        return tuple(dst)
    finally:
        if t:l.cmsDeleteTransform(t)
        l.cmsCloseProfile(h)

def profile_preflight():
    profile=os.environ.get("COMAND_ICC")
    if not profile:return
    expected=os.environ.get("COMAND_ICC_SHA")
    require(expected and sha(profile)==expected,"ICC file hash is missing or incorrect")
    gray=[icc_rgb((i,i,i),profile) for i in range(256)]
    require(gray[0]==[0,0,0] and gray[-1]==[255,255,255],"ICC does not preserve endpoints")
    require(all(a==b==c for a,b,c in gray),"ICC changes neutral RGB")
    require(all(gray[i][0]<=gray[i+1][0] for i in range(255)),"ICC gray mapping reverses")
    points=targets("validate")
    mapped=[tuple(icc_rgb(p,profile)) for p in points]
    print(f"ICC preflight: {len(set(mapped))}/{len(points)} distinct drives; black={gray[0]}; white={gray[-1]}; hash={expected}",flush=True)

def utc():
    return dt.datetime.now(dt.timezone.utc).isoformat()

def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def atomic(p, data):
    p=Path(p); tmp=p.with_name(p.name+".tmp")
    with tmp.open("w",encoding="utf-8",newline="") as f:
        f.write(data); f.flush(); os.fsync(f.fileno())
    os.replace(tmp,p)
    fd=os.open(str(p.parent),os.O_RDONLY)
    try: os.fsync(fd)
    finally: os.close(fd)

def save_json(p,v):
    atomic(p,json.dumps(v,indent=2,ensure_ascii=False)+"\n")

def load(p):
    return json.loads(Path(p).read_text())

def require(ok, msg):
    if not ok: raise RuntimeError(msg)

def proc_start(pid):
    try:
        # Field 22, after the final ')' in comm.
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")",1)[1].split()[19]
    except (OSError,IndexError): return None

def lockfile(path):
    path.parent.mkdir(parents=True,exist_ok=True)
    f=path.open("a")
    try: fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        f.close(); raise RuntimeError("Another COMAND campaign is active.")
    return f

def stop_patch(pidfile):
    if not pidfile.exists(): return
    rec=load(pidfile)
    pid=int(rec["pid"])
    if proc_start(pid)==rec["start"]:
        try:
            if os.path.realpath(f"/proc/{pid}/exe")==rec["exe"]: os.kill(pid,signal.SIGTERM)
        except ProcessLookupError: pass
    pidfile.unlink(missing_ok=True)

def patch(args):
    # Same six arguments and renderer contract as the established R6 test.
    pidfile=Path(os.environ["COMAND_PIDFILE"])
    eventlog=Path(os.environ["COMAND_PATCHLOG"])
    fail=Path(os.environ["COMAND_FAILLOG"])
    renderer=Path(os.environ["COMAND_RENDERER"])
    p=None
    try:
        require(len(args)==6,"Expected 6 Argyll RGB arguments")
        rgb=[float(x) for x in args[3:]]
        require(all(math.isfinite(x) and 0<=x<=1 for x in rgb),"Invalid incoming RGB")
        q=[round(x*255) for x in rgb]
        profile=os.environ.get("COMAND_ICC")
        if profile: q=icc_rgb(q,profile)
        p=subprocess.Popen([str(renderer),*map(str,q)],stdout=subprocess.PIPE,stderr=None,start_new_session=True)
        require(bool(select.select([p.stdout],[],[],8)[0]),"No FRAME within 8 seconds")
        require(p.stdout.readline().strip()==b"FRAME","Invalid frame acknowledgement")
        start=proc_start(p.pid)
        require(start is not None and p.poll() is None,"Renderer exited")
        stop_patch(pidfile)
        save_json(pidfile,{"pid":p.pid,"start":start,"exe":str(renderer.resolve())})
        time.sleep(1)
        require(p.poll() is None,"Patch client exited")
        with eventlog.open("a",newline="") as f:
            csv.writer(f).writerow([utc(),*rgb,*q]); f.flush(); os.fsync(f.fileno())
    except BaseException as e:
        if p is not None and p.poll() is None: p.terminate()
        with fail.open("a") as f: f.write(json.dumps({"utc":utc(),"error":str(e)})+"\n")
        raise

def targets(stage):
    rng=random.Random(SEED+STAGES.index(stage))
    if stage=="stability": return [BLACK,WHITE]*15
    if stage=="gray": out=[(i,i,i) for i in range(256)]
    elif stage=="rgb": out=[tuple(i if j==c else 0 for j in range(3)) for c in range(3) for i in range(256)]
    elif stage=="cube": out=list(itertools.product(LEVELS,repeat=3))
    elif stage=="pilot":
        out=[BLACK,WHITE,(8,8,8),(32,32,32),(64,64,64),(128,128,128),
             (255,0,0),(0,255,0),(0,0,255),(24,48,80),(32,64,96),(128,96,32)]
    elif stage=="validate":
        out=[(i,)*3 for i in range(0,40)]
        out.extend((i,)*3 for i in [40,44,48,52,56,60,64,72,80,88,96,104,112,128,144,160,176,192,208,224,232,240,248,255])
        out.extend(tuple(i if j in axes else 0 for j in range(3)) for axes in [(0,),(1,),(2,),(0,1),(0,2),(1,2)] for i in [32,96,160,255])
        mixed=set()
        while len(mixed)<42:
            q=tuple(rng.randrange(1,255) for _ in range(3))
            if len(set(q))>1 and not all(x in LEVELS for x in q):mixed.add(q)
        out.extend(sorted(mixed))
        require(len(out)==130 and len(set(out))==130,"Invalid test set")
    else: raise ValueError(stage)
    rng.shuffle(out)
    return out

def make_plan(stages,batch_size,control_every):
    out=[]
    for stage in stages:
        points=targets(stage)
        if stage=="stability":
            groups=[points]
        else:
            groups=[points[i:i+batch_size] for i in range(0,len(points),batch_size)]
        index=0
        for n,group in enumerate(groups,1):
            rows=[]
            def ctl():
                rows.extend([{"kind":"control_black","target_id":"","rgb":list(BLACK)},
                             {"kind":"control_white","target_id":"","rgb":list(WHITE)}])
            if stage!="stability": ctl()
            for rgb in group:
                index+=1
                kind=("stability_black" if rgb==BLACK else "stability_white") if stage=="stability" else "target"
                rows.append({"kind":kind,"target_id":index,"rgb":list(rgb)})
                if stage!="stability" and (index-(n-1)*batch_size)%control_every==0: ctl()
            if stage!="stability" and rows[-1]["kind"]!="control_white":ctl()
            out.append({"id":f"{stage}-{n:03}","stage":stage,"rows":rows})
    return out

def write_ti1(path,rows):
    # Same CTI1 structure as the previous R6 test. XYZ in CTI1 are only
    # theoretical reference values; dispread reads measured XYZ into CTI3.
    mat=((.4124564,.3575761,.1804375),(.2126729,.7151522,.0721750),(.0193339,.1191920,.9503041))
    lines=["CTI1",'DESCRIPTOR "COMAND optical diagnostic"','ORIGINATOR "COMAND Color"',
           'KEYWORD "COLOR_REP"','COLOR_REP "RGB"','NUMBER_OF_FIELDS 7','BEGIN_DATA_FORMAT',
           'SAMPLE_ID RGB_R RGB_G RGB_B XYZ_X XYZ_Y XYZ_Z','END_DATA_FORMAT',
           f'NUMBER_OF_SETS {len(rows)}','BEGIN_DATA']
    for i,r in enumerate(rows,1):
        rgb=[x*100/255 for x in r["rgb"]]; xyz=[sum(a*b for a,b in zip(m,rgb)) for m in mat]
        lines.append(str(i)+" "+" ".join(f"{x:.8f}" for x in rgb+xyz))
    lines.append("END_DATA")
    atomic(path,"\n".join(lines)+"\n")

def shell_read(cmd):
    return subprocess.check_output(cmd,text=True,stderr=subprocess.STDOUT,timeout=10).strip()

def snapshot(strength,expected_sha,renderer):
    profile=os.environ.get("COMAND_ICC")
    if profile: require(sha(profile)==os.environ.get("COMAND_ICC_SHA"),"ICC hash changed")
    require(os.access(renderer,os.X_OK),"Existing ~/wayland-patch is missing or not executable")
    require(shutil.which("dispread") and shutil.which("kmsprint"),"dispread/kmsprint missing")
    require(shell_read(["systemctl","is-active","livi-kiosk"])=="active","livi-kiosk is not active")
    pid=int(shell_read(["systemctl","show","-p","MainPID","--value","livi-kiosk"]))
    require(pid>0 and proc_start(pid),"No live LIVI service process")
    runtime=Path(f"/run/user/{os.getuid()}")
    require((runtime/"wayland-1").is_socket(),"Expected LIVI Wayland socket wayland-1 missing")
    edids=[p for p in Path("/sys/class/drm").glob("card*-HDMI-A-1") if (p/"status").read_text().strip()=="connected"]
    require(len(edids)==1,"Expected exactly one connected HDMI-A-1")
    edid=edids[0]/"edid"; data=edid.read_bytes()
    require(len(data)>=128 and len(data)%128==0 and len(data)==128*(1+data[126]),"Invalid active EDID length")
    require(all(sum(data[i:i+128])%256==0 for i in range(0,len(data),128)),"Invalid active EDID checksum")
    actual_sha=hashlib.sha256(data).hexdigest()
    require(actual_sha==expected_sha,f"Unexpected EDID {actual_sha}; expected {expected_sha}")
    kms=shell_read(["kmsprint"])
    first=kms.split("HDMI-A-1 (connected)",1)[-1].split("HDMI-A-2",1)[0]
    require("HDMI-A-1 (connected)" in kms and re.search(r"318x230@59\.11\s+6\.100\b",first),"Unexpected 318x230 video timing")
    require(re.search(r"FB\s+\d+\s+318x230\s+(AR24|XR24)\b",first),"Expected 8-bit RGB framebuffer AR24/XR24")
    log=LOG.read_text(errors="replace")
    matches=list(re.finditer(r"EDID compensation strength:\s*(\d+)%",log))
    require(matches and int(matches[-1].group(1))==strength,f"Latest compositor strength is not {strength}%")
    require("Calibration shader compiled successfully" in log[matches[-1].end():],"No successful compilation after latest strength entry")
    usb=shell_read(["lsusb"])
    require("085c:0400" in usb.lower(),"Spyder4 USB device not detected")
    # Read range state only when available; no sudo, no writes.
    range_state="unavailable (debugfs permissions)"
    for state in Path("/sys/kernel/debug/dri").glob("*/state"):
        try: lines=state.read_text().splitlines()
        except OSError: continue
        for i,l in enumerate(lines):
            if re.search(r"connector\[\d+\]: HDMI-A-1$",l):
                block="\n".join(lines[i:i+14])
                if "is_limited_range=" in block:
                    require("is_limited_range=n" in block,"HDMI is not Full RGB range")
                    require("output_format=RGB" in block and "output_bpc=8" in block,"Unexpected HDMI output format")
                    # Keep only stable attributes for comparison.
                    range_state="Full RGB 8-bit"
                    break
        if range_state=="Full RGB 8-bit":break
    return {"utc":utc(),"boot_id":Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "service_pid":pid,"service_start":proc_start(pid),"edid_sha256":actual_sha,
            "renderer_sha256":sha(renderer),"strength":strength,"video_mode":"318x230@59.11 6.100",
            "hdmi_range":range_state,"usb":usb,"kms":kms,"log":log,"edid_hex":data.hex()}

def consistent(a,b):
    for k in ("boot_id","service_pid","service_start","edid_sha256","renderer_sha256","strength","video_mode","hdmi_range"):
        require(a[k]==b[k],f"Display state changed inside batch: {k}")

def write_state(out,s,tag):
    save_json(out/f"state-{tag}.json",{k:v for k,v in s.items() if k not in ("log","kms","edid_hex","usb")})
    atomic(out/f"compositor-{tag}.log",s["log"])
    atomic(out/f"kms-{tag}.txt",s["kms"]+"\n")
    atomic(out/f"usb-{tag}.txt",s["usb"]+"\n")
    if tag=="before": (out/"active.edid").write_bytes(bytes.fromhex(s["edid_hex"]))

def read_ti3(p):
    text=p.read_text(errors="strict")
    require(re.search(r'NORMALIZED_TO_Y_100\s+"?NO"?',text),"Expected absolute XYZ, not normalized Y")
    require("Spyder4" in text,"Wrong instrument in CTI3")
    fm=re.search(r"(?ms)^BEGIN_DATA_FORMAT\s*\n(.*?)^END_DATA_FORMAT",text)
    d=re.search(r"(?ms)^BEGIN_DATA\s*\n(.*?)^END_DATA\b",text)
    require(fm and d,"Malformed/incomplete CTI3")
    cols=fm.group(1).split(); want=["SAMPLE_ID","RGB_R","RGB_G","RGB_B","XYZ_X","XYZ_Y","XYZ_Z"]
    require(all(c in cols for c in want),"Missing CTI3 columns")
    rows=[]
    for line in d.group(1).splitlines():
        if not line.strip():continue
        row=shlex.split(line)
        require(len(row)==len(cols),"Bad CTI3 row length")
        v=dict(zip(cols,row))
        rgb=[float(v[c]) for c in want[1:4]]
        xyz=[float(v[c]) for c in want[4:]]
        require(all(math.isfinite(x) for x in rgb+xyz),"Non-finite CTI3 value")
        require(all(0<=x<=100 for x in rgb),"CTI3 RGB out of range")
        q=[round(x*2.55) for x in rgb]
        require(all(abs(a-b*100/255)<0.001 for a,b in zip(rgb,q)),"CTI3 RGB not exact 8-bit code")
        rows.append((int(v["SAMPLE_ID"]),q,xyz))
    m=re.search(r"(?m)^NUMBER_OF_SETS\s+(\d+)",text)
    require(m and int(m.group(1))==len(rows),"CTI3 set count does not match data")
    return rows

def assess(block,attempt,drift,ref_white=None,sleep_floor=.1):
    p=attempt/"COMAND.ti3"
    require(p.exists(),"Argyll did not create CTI3")
    require(not (attempt/"callback-errors.jsonl").exists(),"Renderer callback failure")
    data=read_ti3(p)
    with (attempt/"patches.csv").open(newline="") as f: shown=list(csv.DictReader(f))
    expected=block["rows"]
    require(len(data)==len(shown)==len(expected),f"Counts differ: data {len(data)}, rendered {len(shown)}, planned {len(expected)}")
    rows=[]; whites=[];blacks=[]
    for i,(wanted,d,event) in enumerate(zip(expected,data,shown),1):
        sid,q,xyz=d
        require(i==sid and q==wanted["rgb"],f"CTI3 patch mismatch at {i}")
        require([int(event[k]) for k in FIELDS[4:]]==(icc_rgb(q,os.environ["COMAND_ICC"]) if os.environ.get("COMAND_ICC") else q),f"Rendered patch mismatch at {i}")
        dt.datetime.fromisoformat(event["utc"])
        require(not all(v==0 for v in xyz),f"All-zero XYZ at patch {i}; display may be off")
        r={"stage":block["stage"],"block":block["id"],"sample_id":i,"kind":wanted["kind"],
           "target_id":wanted["target_id"],"utc":event["utc"],**dict(zip(FIELDS[4:],q)),**dict(zip(("drive_r","drive_g","drive_b"),[int(event[k]) for k in FIELDS[4:]])),**dict(zip(("X","Y","Z"),xyz))}
        rows.append(r)
        if wanted["kind"] in ("control_white","stability_white"): whites.append(xyz[1])
        if wanted["kind"] in ("control_black","stability_black"): blacks.append(xyz[1])
    require(len(whites)>=2 and len(blacks)>=2,"Insufficient control patches")
    require(min(whites)>sleep_floor,"White reading too low; HU may be off")
    med=statistics.median(whites)
    variation=(max(whites)-min(whites))/med
    require(variation<=drift,f"White drift {variation:.1%} exceeds limit {drift:.1%}")
    delta=None if ref_white is None else abs(med/ref_white-1)
    require(delta is None or delta<=drift*1.5,f"White differs from initial stable reference by {delta:.1%}" if delta is not None else "")
    return rows,{"white_y":whites,"black_y":blacks,"white_median":med,"white_drift":variation,"reference_delta":delta}

def write_csv(path,rows):
    import io
    s=io.StringIO(newline=""); w=csv.DictWriter(s,fieldnames=COLUMNS);w.writeheader();w.writerows(rows)
    atomic(path,s.getvalue())

def accepted(root,block):
    a=root/"blocks"/block["id"]/"accepted.json"
    if not a.exists(): return None
    d=load(a); path=a.parent/d["attempt"]
    require(path.is_dir() and path.parent==a.parent,"Invalid accepted attempt")
    for name,digest in d["sha256"].items():
        require(sha(path/name)==digest,f"Accepted measurement corrupted: {path/name}")
    return d,path

def collect(root,plan,write=True):
    rows=[];done=[];elapsed=0
    for b in plan:
        result=accepted(root,b)
        if result is None:continue
        a,p=result
        with (p/"results.csv").open(newline="") as f:rows.extend(csv.DictReader(f))
        done.append(a);elapsed+=a["seconds"]
    if write:write_csv(root/"results.csv",rows)
    n=sum(len(b["rows"]) for b in plan); count=len(rows)
    return {"completed_blocks":len(done),"total_blocks":len(plan),"completed_patches":count,
            "total_patches":n,"measured_seconds":elapsed,
            "estimated_remaining_seconds":(n-count)*elapsed/count if count else None}

def run_batch(root,block,args,ref_white):
    folder=root/"blocks"/block["id"];folder.mkdir(parents=True,exist_ok=True)
    attempt=folder/("attempt-"+dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ"));attempt.mkdir()
    pidfile=attempt/"patch-process.json"
    env=dict(os.environ,XDG_RUNTIME_DIR=f"/run/user/{os.getuid()}",WAYLAND_DISPLAY="wayland-1",
             COMAND_PIDFILE=str(pidfile),COMAND_PATCHLOG=str(attempt/"patches.csv"),
             COMAND_FAILLOG=str(attempt/"callback-errors.jsonl"),COMAND_RENDERER=str(args.renderer))
    write_ti1(attempt/"COMAND.ti1",block["rows"])
    atomic(attempt/"patches.csv",",".join(FIELDS)+"\n")
    before=snapshot(args.strength,args.edid_sha256,args.renderer);write_state(attempt,before,"before")
    cmd=["dispread","-v","-d","dummy","-y","n","-w"]
    if not args.interactive:cmd+=["-Y","p"]
    cmd+=["-C",shlex.join([sys.executable,str(Path(__file__).resolve()),"--patch"]),"COMAND"]
    save_json(attempt/"command.json",{"argv":cmd,"utc":utc()})
    print(f"\n=== {block['id']} : {len(block['rows'])} patches ===",flush=True)
    start=time.monotonic()
    try:
        try:
            # Keep instrument interaction in the current terminal; no time limit.
            subprocess.run(cmd,cwd=attempt,env=env,check=True)
        finally:stop_patch(pidfile)
        after=snapshot(args.strength,args.edid_sha256,args.renderer);write_state(attempt,after,"after")
        consistent(before,after)
        rows,quality=assess(block,attempt,args.white_drift,ref_white)
        write_csv(attempt/"results.csv",rows)
        dur=time.monotonic()-start
        artifacts=["COMAND.ti1","COMAND.ti3","patches.csv","results.csv","state-before.json","state-after.json",
                   "compositor-before.log","compositor-after.log","kms-before.txt","kms-after.txt","active.edid",
                   "usb-before.txt","usb-after.txt","command.json"]
        receipt={"attempt":attempt.name,"id":block["id"],"patches":len(rows),"seconds":dur,"accepted_utc":utc(),
                 "quality":quality,"sha256":{name:sha(attempt/name) for name in artifacts}}
        save_json(folder/"accepted.json",receipt)
        print(f"Accepted {block['id']}: white {quality['white_median']:.3f} cd/m²; drift {quality['white_drift']:.1%}",flush=True)
        return receipt
    except BaseException as e:
        save_json(attempt/"rejected.json",{"utc":utc(),"error":str(e) or type(e).__name__})
        print(f"Batch NOT accepted. Raw files retained: {attempt}",file=sys.stderr,flush=True)
        raise

def show_plan(plan):
    for stage in dict.fromkeys(b["stage"] for b in plan):
        b=[c for c in plan if c["stage"]==stage]
        target=sum(r["kind"]=="target" or r["kind"].startswith("stability") for a in b for r in a["rows"])
        n=sum(len(a["rows"]) for a in b)
        print(f"{stage:10} {len(b):2} blocks | {target:4} target | {n:4} measured incl. controls")
    print("TOTAL:",sum(len(b["rows"]) for b in plan),"measurements")

def run(args):
    require(re.fullmatch(r"[a-fA-F0-9]{64}",args.edid_sha256),"Invalid expected EDID SHA256")
    args.edid_sha256=args.edid_sha256.lower()
    require(args.strength==0 or args.stage in ("validate","pilot"),"Baseline requires compensation 0%")
    require(0.01<=args.white_drift<=0.3,"white drift threshold must be 0.01..0.30")
    root=args.output.expanduser().resolve();root.mkdir(parents=True,exist_ok=True)
    args.renderer=args.renderer.expanduser().resolve()
    # Prevent competing renderers from separate instances of this tool.
    with lockfile(HOME/".cache/comand-calibrate.lock"),lockfile(root/".run.lock"):
        stages=BASELINE if args.stage=="baseline" else (args.stage,)
        plan=make_plan(stages,args.batch_size,args.control_every)
        meta={"version":VERSION,"stage":args.stage,"strength":args.strength,"edid_sha256":args.edid_sha256,
              "renderer_sha256":sha(args.renderer),"batch_size":args.batch_size,"control_every":args.control_every,
              "white_drift":args.white_drift,"icc_sha256":sha(os.environ["COMAND_ICC"]) if os.environ.get("COMAND_ICC") else None,"seed":SEED,"levels":LEVELS,"plan":plan}
        file=root/"campaign.json"
        if file.exists():
            old=load(file);require(json.loads(json.dumps(meta))==old["config"],"Resume parameters or renderer differ; use original command or new folder")
        else:save_json(file,{"created_utc":utc(),"config":meta})
        # Clean up only renderers from this campaign, after verifying PID identity.
        for pidfile in root.glob("blocks/*/attempt-*/patch-process.json"):
            stop_patch(pidfile)
        prog=collect(root,plan);print(json.dumps(prog,indent=2))
        if prog["completed_blocks"]==prog["total_blocks"]:
            print("Already completed.");return
        profile_preflight()
        snapshot(args.strength,args.edid_sha256,args.renderer)
        show_plan(plan)
        if not args.yes:
            text=input("HU awake, covered, Spyder fixed, correct mode and compensation? Type YES: ")
            require(text.strip()=="YES","Cancelled by operator")
        reference=None
        completed=0
        for b in plan:
            old=accepted(root,b)
            if old:
                if reference is None: reference=old[0]["quality"]["white_median"]
                continue
            receipt=run_batch(root,b,args,reference)
            if reference is None:reference=receipt["quality"]["white_median"]
            completed+=1
            p=collect(root,plan)
            secs=p["estimated_remaining_seconds"] or 0
            print(f"Progress {p['completed_patches']}/{p['total_patches']} measurements; ETA {secs/3600:.2f} h",flush=True)
            if args.max_blocks and completed>=args.max_blocks:break
        print("Results:",root,flush=True)
        print("Use status or pack subcommand.",flush=True)

def status(args):
    root=args.output.expanduser().resolve();meta=load(root/"campaign.json")
    print(json.dumps(collect(root,meta["config"]["plan"],write=False),indent=2))

def pack(args):
    root=args.output.expanduser().resolve()
    with lockfile(root/".run.lock"):
        meta=load(root/"campaign.json")
        print(json.dumps(collect(root,meta["config"]["plan"]),indent=2))
        dest=root.with_name(root.name+".tar.gz")
        tmp=dest.with_name(dest.name+".tmp")
        with tarfile.open(tmp,"w:gz") as t:
            for p in sorted(root.iterdir()):
                if p.name!=".run.lock": t.add(p,arcname=f"{root.name}/{p.name}")
        with tarfile.open(tmp,"r:gz") as t:require(bool(t.getmembers()),"Empty archive")
        os.replace(tmp,dest);print(dest)

def main():
    if len(sys.argv)>1 and sys.argv[1]=="--patch":return patch(sys.argv[2:])
    ap=argparse.ArgumentParser(description=__doc__)
    sp=ap.add_subparsers(dest="cmd",required=True)
    for name in ("plan","run"):
        p=sp.add_parser(name);p.add_argument("stage",choices=("baseline",*STAGES))
        p.add_argument("--batch-size",type=int,default=26)
        p.add_argument("--control-every",type=int,default=26)
        if name=="run":
            p.add_argument("--strength",type=int,choices=(0,75,100),required=True)
            p.add_argument("--output",type=Path,required=True)
            p.add_argument("--renderer",type=Path,default=DEFAULT_RENDERER)
            p.add_argument("--edid-sha256",default=R6_SHA)
            p.add_argument("--white-drift",type=float,default=.10)
            p.add_argument("--max-blocks",type=int,default=0,help="stop after N newly accepted blocks; 0=all")
            p.add_argument("--interactive",action="store_true",help="retain Argyll placement prompt for every block")
            p.add_argument("--yes",action="store_true",help="operator has verified setup; skip tool confirmation")
    for name in ("status","pack"):
        p=sp.add_parser(name);p.add_argument("--output",type=Path,required=True)
    a=ap.parse_args()
    if a.cmd in ("plan","run"):
        require(1<=a.control_every<=a.batch_size<=128,"Require 1 <= control-every <= batch-size <= 128")
    if a.cmd=="plan":show_plan(make_plan(BASELINE if a.stage=="baseline" else (a.stage,),a.batch_size,a.control_every))
    elif a.cmd=="run":
        require(a.max_blocks>=0,"max-blocks must be nonnegative");run(a)
    elif a.cmd=="status":status(a)
    elif a.cmd=="pack":pack(a)

if __name__=="__main__":
    def interrupted(signum,frame): raise KeyboardInterrupt
    if len(sys.argv)<2 or sys.argv[1]!="--patch":
        signal.signal(signal.SIGTERM,interrupted)
        signal.signal(signal.SIGHUP,interrupted)
    try:main()
    except KeyboardInterrupt:
        print("\nInterrupted. Accepted blocks are retained. Run the same command to resume.",file=sys.stderr)
        sys.exit(130)
    except Exception as e:
        print(f"ERROR: {e}",file=sys.stderr);sys.exit(1)

