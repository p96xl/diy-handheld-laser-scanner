import cv2, numpy as np, sys
fs=cv2.FileStorage(str(__import__("pathlib").Path(__file__).resolve().parents[2] / "config/calib/stereo_latest.yaml"),0)
g=lambda k: fs.getNode(k).mat()
KA,DA,KB,DB,R,T=[g(k) for k in "K_A D_A K_B D_B R T".split()]
S=(1280,800)
R1,R2,P1,P2,Q,_,_=cv2.stereoRectify(KA,DA,KB,DB,S,R,T,alpha=0)
pre=sys.argv[1]
A=cv2.remap(cv2.imread(pre+"_A.png",0),*cv2.initUndistortRectifyMap(KA,DA,R1,P1,S,cv2.CV_32FC1),cv2.INTER_LINEAR)
B=cv2.remap(cv2.imread(pre+"_B.png",0),*cv2.initUndistortRectifyMap(KB,DB,R2,P2,S,cv2.CV_32FC1),cv2.INTER_LINEAR)
f=P1[0,0]; bl=abs(P2[0,3]/P2[0,0])
def ridges(img):
    I=cv2.GaussianBlur(img.astype(np.float32),(0,0),1.5)
    xx=cv2.Sobel(I,cv2.CV_32F,2,0,ksize=3); yy=cv2.Sobel(I,cv2.CV_32F,0,2,ksize=3); xy=cv2.Sobel(I,cv2.CV_32F,1,1,ksize=3)
    tr=(xx+yy)/2; dd=np.sqrt(((xx-yy)/2)**2+xy**2)
    l1=tr-dd; l2=tr+dd                     # l1 most negative = across the ridge
    ang=0.5*np.arctan2(2*xy,xx-yy)         # direction of l2? compute across dir
    # across-ridge direction vector for l1
    vx=xy; vy=l1-xx
    nrm=np.hypot(vx,vy)+1e-9; vx/=nrm; vy/=nrm
    # line direction = perpendicular to across
    lx,ly=-vy,vx
    slope_deg=np.degrees(np.arctan2(ly,lx))%180   # 0..180
    ok=(l1<-float(__import__("os").environ.get("RT","25")))&(np.abs(l2)<0.35*np.abs(l1))
    out=[]
    for y in range(2,I.shape[0]-2):
        r=-l1[y]; m=ok[y]
        idx=np.where(m[1:-1]&(r[1:-1]>r[:-2])&(r[1:-1]>=r[2:]))[0]+1
        for x in idx:
            s=slope_deg[y,x]
            if s<20 or s>160 or 80<s<100: continue      # near-horizontal: bad for row matching
            a,b,c=r[x-1],r[x],r[x+1]; d=a-2*b+c
            out.append((y,x+0.5*(a-c)/d,0 if s<90 else 1))
    return np.array(out)
pa,pb=ridges(A),ridges(B)
print("ridge peaks A",len(pa),"B",len(pb))
pts=[]; dmin,dmax=f*bl/900,f*bl/200
for y in range(800):
    a=pa[pa[:,0]==y]; b=pb[pb[:,0]==y]
    for lab in (0,1):
        aa=np.sort(a[a[:,2]==lab][:,1]); bb=np.sort(b[b[:,2]==lab][:,1])
        if len(aa)==1 and len(bb)==1:
            d=abs(aa[0]-bb[0])
            if dmin<d<dmax: pts.append([aa[0],y,aa[0]-bb[0],lab])
pts=np.array(pts,np.float32)
print("matches",len(pts),"by line",np.bincount(pts[:,3].astype(int)))
X=cv2.perspectiveTransform(pts[None,:,:3],Q)[0]
print("depth pct",np.percentile(np.abs(X[:,2]),[1,50,99]).round(1))
best=None;rng=np.random.default_rng(0)
for _ in range(5000):
    s=X[rng.choice(len(X),3,replace=False)]
    n=np.cross(s[1]-s[0],s[2]-s[0]); nn=np.linalg.norm(n)
    if nn<1e-6: continue
    n/=nn; inl=np.abs((X-s[0])@n)<1.0
    if best is None or inl.sum()>best.sum(): best=inl
P=X[best]; c=P.mean(0); n=np.linalg.svd(P-c)[2][2]; res=(P-c)@n
print(f"floor: {best.sum()} pts, rms {res.std():.3f} mm, p95 {np.percentile(np.abs(res),95):.3f} mm")
h=(X-c)@n; h*=np.sign(np.median(h[~best]))
print("car pts",(~best).sum(),"max height %.1f mm"%np.percentile(h,99.5))
vis=cv2.cvtColor(np.hstack([A,B]),cv2.COLOR_GRAY2BGR)
for (x,y,d,l),hh in zip(pts,h):
    col=(0,255,0) if abs(hh)<1 else (0,0,255)
    cv2.circle(vis,(int(x),int(y)),2,col,-1); cv2.circle(vis,(int(x-d)+1280,int(y)),2,col,-1)
cv2.imwrite("match.png",cv2.resize(vis,None,fx=0.5,fy=0.5))
np.save("pts.npy",X); np.save("h.npy",h)
