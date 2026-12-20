"""Camera motion between a route's still stops from the stop pictures alone: the truth when the arm is not good enough.

Stereo SIFT points at each stop, matched between every pair of stops, pose from both eyes both ways. The arm's poses
only rule out impossible matches (110 px gate, then 25 and 6 px around the picture's own answer).

    python tools/stop_pictures.py <recording folder> <run> <arm poses .json>     -> stops_<run>.json in the folder

arm poses: {"plain": [T_world_left (4x4) per stop]}. Output per pair i-j: T (left camera i <- j), n, sd_mm, sd_deg.
Pairs with a large sd share too little of the scene; leave them out or weight by sd.
"""
import sys,json,os,cv2,numpy as np
sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__)))); from p6v.vo import Rectifier
D,run=os.path.expanduser(sys.argv[1]),sys.argv[2]
cal=json.load(open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),'configs','stereo_calibration.json'))); r=Rectifier(cal,1.0); K=r.K; f,b=K[0,0],r.baseline
marks=[json.loads(l) for l in open(D+'/marks.jsonl')]; marks=[m for m in marks if m['meta'].get('run')==run]
sift=cv2.SIFT_create(12000,contrastThreshold=.01); P=[]
bf=cv2.BFMatcher()
for m in marks:
    l,q=r(*[cv2.imread('%s/%s/mark_%02d_%s.png'%(D,run,m['index'],e),0) for e in ('left','right')])
    kl,dl=sift.detectAndCompute(l,None); kr,dr=sift.detectAndCompute(q,None); X=[];U=[];S=[]
    for a,c in bf.knnMatch(dl,dr,k=2):
        if a.distance>.75*c.distance: continue
        u,v=kl[a.queryIdx].pt,kr[a.trainIdx].pt; d=u[0]-v[0]
        if abs(u[1]-v[1])<1.5 and d>f*b/8: z=f*b/d; X.append([(u[0]-K[0,2])*z/f,(u[1]-K[1,2])*z/K[1,1],z]); U.append(u+(v[0],)); S.append(a.queryIdx)
    P.append((np.array(X,np.float64),np.array(U),dl[S]))
ARM=[np.array(t) for t in json.load(open(sys.argv[3]))['plain']]; RL=np.eye(4); RL[:3,:3]=r.R1     # rect<-left
def rel(i,j):
    A,B=P[i],P[j]; M=RL@np.linalg.inv(ARM[j])@ARM[i]@np.linalg.inv(RL)          # rect j <- rect i, from the arm: only to gate
    a=c=None
    sim=np.sqrt(np.maximum(0,(A[2]**2).sum(1)[:,None]+(B[2]**2).sum(1)[None]-2*A[2]@B[2].T)); x=None
    for gate in (110,25,6):
        Y=A[0]@M[:3,:3].T+M[:3,3]; u=np.c_[f*Y[:,0]/Y[:,2]+K[0,2],K[1,1]*Y[:,1]/Y[:,2]+K[1,2]]; near=(np.linalg.norm(u[:,None]-B[1][None,:,:2],axis=2)<gate)&(np.abs(np.log(Y[:,2:]/B[0][None,:,2]))<.15)
        s2=np.where(near,sim,1e9); o=np.argsort(s2,1)[:,:2]; d1,d2=s2[np.arange(len(u)),o[:,0]],s2[np.arange(len(u)),o[:,1]]; ok=(d1<320)&(d1<.85*d2)&(np.argmin(s2,0)[o[:,0]]==np.arange(len(u)))
        a=np.flatnonzero(ok); c=o[a,0]
        if len(a)<12: return None
        rv0=cv2.Rodrigues(M[:3,:3])[0]; got,rv,t,inl=cv2.solvePnPRansac(A[0][a],B[1][c,:2],K,None,rv0,M[:3,3:].copy(),useExtrinsicGuess=True,iterationsCount=3000,reprojectionError=4,confidence=.9999)
        if not got or inl is None or len(inl)<10: return None
        M=np.eye(4); M[:3,:3]=cv2.Rodrigues(rv)[0]; M[:3,3]=t.ravel()
    a,c=a[inl.ravel()],c[inl.ravel()]; x=np.r_[rv.ravel(),t.ravel()]
    def res(x):     # both ways, left and right eyes
        R,_=cv2.Rodrigues(x[:3]); Y=A[0][a]@R.T+x[3:]; e1=np.c_[f*Y[:,0]/Y[:,2]+K[0,2]-B[1][c,0],K[1,1]*Y[:,1]/Y[:,2]+K[1,2]-B[1][c,1],f*(Y[:,0]-b)/Y[:,2]+K[0,2]-B[1][c,2]]
        Z=(B[0][c]-x[3:])@R; e2=np.c_[f*Z[:,0]/Z[:,2]+K[0,2]-A[1][a,0],K[1,1]*Z[:,1]/Z[:,2]+K[1,2]-A[1][a,1],f*(Z[:,0]-b)/Z[:,2]+K[0,2]-A[1][a,2]]
        return np.r_[e1.ravel(),e2.ravel()]
    for _ in range(20):
        e=res(x); w=1/np.maximum(1,np.abs(e)); J=np.array([(res(x+np.eye(6)[k]*1e-6)-e)/1e-6 for k in range(6)]).T
        H=J.T@(w[:,None]*J); x=x-np.linalg.solve(H,J.T@(w*e))
    e=res(x); sd=np.sqrt(np.diag(np.linalg.inv(H))*np.median(np.abs(e))**2*2.2*2); T=np.eye(4); T[:3,:3]=cv2.Rodrigues(x[:3])[0]; T[:3,3]=x[3:]
    return np.linalg.inv(T),len(a),float(np.median(np.abs(e))),float(1000*np.linalg.norm(sd[3:])),float(np.degrees(np.linalg.norm(sd[:3])))
out={}
for i in range(len(P)):
    for j in range(i+1,len(P)):
        o=rel(i,j)
        if o: out['%d-%d'%(i,j)]=dict(T=r.to_left(o[0]).tolist(),n=o[1],med_px=o[2],sd_mm=o[3],sd_deg=o[4])
print('stereo points per stop',[len(p[0]) for p in P])
for k,v in out.items(): print(k,v['n'],'med %.2f px, sd %.2f mm %.3f deg'%(v['med_px'],v['sd_mm'],v['sd_deg']))
json.dump(out,open(D+'/stops_'+run+'.json','w'))
