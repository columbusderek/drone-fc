"""Compare VO settings fairly: each setting replays every clip from several start frames, scored against the arm.

One replay is weak evidence: on the dark bench a start 40 frames later changes the error several times over.

    python tools/vo_sweep.py <clips folder> out.json "" "coast=0" "support_min=4,support_floor=80"

Clips folder: <run>/ with frames.bin, frames.csv, record.json (a cut of a recording that starts ~150 frames before its
first scored stop) and truth.json from parol6-generic/host/vo_clip_truth.py. "" is the default settings.
"""
import sys,json,os,cv2,numpy as np,time
from multiprocessing import Pool
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, V)
S = sys.argv[1]
TR = json.load(open(S + '/truth.json'))
ang=lambda R:float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
def job(a):
    kv,run,off=a; cv2.setNumThreads(1)
    from p6v.vo import StereoVO,Rectifier,Settings
    from p6v.vo_record import read_frames,read_settings
    from p6v.exposure import Photometric
    D=S+'/'+run; st=read_settings(D); ph=Photometric() if st else None
    rect=Rectifier(json.load(open(V+'/configs/stereo_calibration.json')),.5); s=Settings()
    for x in filter(None,kv.split(',')):
        k,v=x.split('='); setattr(s,k,type(getattr(s,k))(float(v)))
    vo=StereoVO(rect.K,rect.baseline,s); lost=c=longest=0; T={}; fr=TR[run]['frames']
    for q,t,L,R in read_frames(D,off):
        if ph and q in st: L,R=ph(L,*st[q],other=R)
        f=vo.process(*rect(L,R)); lost+=not f.ok; c=0 if f.ok else c+1; longest=max(longest,c)
        if q in fr: T[q]=f.T_world_cam.copy()
    e=[]
    for i in range(len(fr)-1):
        M=rect.to_left(np.linalg.inv(T[fr[i]])@T[fr[i+1]]); A=np.array(TR[run]['legs'][i]); e.append((1000*float(np.linalg.norm(M[:3,3]-A[:3,3])),ang(M[:3,:3].T@A[:3,:3])))
    return kv,run,off,lost,longest,e
if __name__=='__main__':
    J=[(kv,r,o) for kv in sys.argv[3:] for r in TR for o in (0,40,80)]; t0=time.time()
    with Pool(int(os.environ.get("SWEEP_PROCS", 6))) as p: out=p.map(job,J,chunksize=1)
    json.dump(out,open(sys.argv[2],'w')); print('%.0f s'%(time.time()-t0))
    for kv in sys.argv[3:]:
        print(kv or '(default)'); al=[]
        for r in TR:
            o=[x for x in out if x[0]==kv and x[1]==r]; al+=[x[5] for x in o]
            print('   %s lost %s longest %s'%(r[-15:],[x[3] for x in o],[x[4] for x in o]),*['| leg %d mm %s deg %s'%(i+1,*[[round(x[5][i][j],1) for x in o] for j in (0,1)]) for i in range(len(o[0][5]))])
        al=np.array(al); print('   MEDIAN',', '.join('leg %d %.1f mm %.1f deg'%(i+1,*np.median(al[:,i],0)) for i in range(al.shape[1])),'; worst %.0f mm %.1f deg'%tuple(al.max((0,1))))
