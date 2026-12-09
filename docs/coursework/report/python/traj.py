import numpy as np
from kin import *
def cubic(q0,qf,T,v0=0,vf=0):
    a=[q0,v0,(3*(qf-q0)-(2*v0+vf)*T)/T**2,(-2*(qf-q0)+(v0+vf)*T)/T**3];return a
def quintic(q0,qf,T,v0=0,vf=0,a0=0,af=0):
    D=qf-q0
    return [q0,v0,a0/2,(20*D-(8*vf+12*v0)*T-(3*a0-af)*T**2)/(2*T**3),(-30*D+(14*vf+16*v0)*T+(3*a0-2*af)*T**2)/(2*T**4),(12*D-6*(vf+v0)*T-(a0-af)*T**2)/(2*T**5)]
def poly(a,t,d=0):
    t=np.asarray(t,float);out=0*t
    for k,c in enumerate(a):
        if k>=d:
            f=np.prod(np.arange(k,k-d,-1)) if d>0 else 1
            out=out+c*f*t**(k-d)
    return out
def lspb(q0,qf,T,vc):
    D=qf-q0;s=np.sign(D);D=abs(D);vc=abs(vc)
    assert D/T<vc<=2*D/T+1e-12
    tb=(q0*0+(-D+vc*T))/vc;acc=vc**2/(-D+vc*T)
    def f(t):
        t=np.atleast_1d(np.asarray(t,float));q=np.zeros_like(t);v=q.copy();a=q.copy()
        for i,ti in enumerate(t):
            if ti<tb: q[i]=.5*acc*ti**2;v[i]=acc*ti;a[i]=acc
            elif ti<=T-tb: q[i]=vc*(ti-tb/2);v[i]=vc
            else: q[i]=D-.5*acc*(T-ti)**2;v[i]=acc*(T-ti);a[i]=-acc
        return q0+s*q,s*v,s*a
    return f,tb,acc
def tmin(D,vmax,amax):
    D=abs(D)
    return D/vmax+vmax/amax if D*amax>=vmax**2 else 2*np.sqrt(D/amax)
def spline_vel(q,t,v0,vn):
    n=len(q);h=np.diff(t);A=np.zeros((n-2,n-2));b=np.zeros(n-2)
    for k in range(n-2):
        A[k,k]=2*(h[k]+h[k+1])
        if k>0:A[k,k-1]=h[k+1]
        if k<n-3:A[k,k+1]=h[k]
        b[k]=3/(h[k]*h[k+1])*(h[k]**2*(q[k+2]-q[k+1])+h[k+1]**2*(q[k+1]-q[k]))
    b[0]-=h[1]*v0;b[-1]-=h[n-3]*vn
    return np.r_[v0,np.linalg.solve(A,b),vn]
def pw_cubic(q,t,v):
    return [cubic(q[k],q[k+1],t[k+1]-t[k],v[k],v[k+1]) for k in range(len(q)-1)]
def eval_pw(segs,t,tt):
    out=np.zeros((3,len(tt)))
    for i,x in enumerate(tt):
        k=min(np.searchsorted(t,x,side='right')-1,len(segs)-1);k=max(k,0)
        for d in range(3): out[d,i]=poly(segs[k],x-t[k],d)
    return out
def seg434(q,T):
    # unknown: quartic(5) cubic(4) quartic(5); local times each segment
    A=np.zeros((14,14));b=np.zeros(14);r=0
    def row(c0,order,t,d):
        v=np.zeros(14)
        for k in range(order+1):
            if k>=d:
                f=np.prod(np.arange(k,k-d,-1)) if d>0 else 1;v[c0+k]=f*t**(k-d)
        return v
    s=[(0,4),(5,3),(9,4)]
    def add(v,val):
        nonlocal r;A[r]=v;b[r]=val;r+=1
    add(row(0,4,0,0),q[0]);add(row(0,4,T[0],0),q[1]);add(row(5,3,0,0),q[1]);add(row(5,3,T[1],0),q[2]);add(row(9,4,0,0),q[2]);add(row(9,4,T[2],0),q[3])
    add(row(0,4,0,1),0);add(row(0,4,0,2),0);add(row(9,4,T[2],1),0);add(row(9,4,T[2],2),0)
    add(row(0,4,T[0],1)-row(5,3,0,1),0);add(row(0,4,T[0],2)-row(5,3,0,2),0)
    add(row(5,3,T[1],1)-row(9,4,0,1),0);add(row(5,3,T[1],2)-row(9,4,0,2),0)
    c=np.linalg.solve(A,b);return [c[:5],c[5:9],c[9:]]
def blends(q,t,dt):
    n=len(q);v=np.diff(q)/np.diff(t)
    def f(x):
        # linear segments with parabolic blends centred at interior waypoints; first/last blend start at endpoints
        for k in range(1,n-1):
            t0=t[k]-dt[k]/2;t1=t[k]+dt[k]/2
            if t0<=x<=t1:
                a=(v[k]-v[k-1])/dt[k];tau=x-t0;return q[k]-v[k-1]*dt[k]/2+v[k-1]*tau+.5*a*tau**2
        k=max(min(np.searchsorted(t,x,side='right')-1,n-2),0);return q[k]+v[k]*(x-t[k])
    return f
def slerp(q0,q1,s):
    c=np.dot(q0,q1)
    if c<0:q1=-q1;c=-c
    if c>0.9999: r=(1-s)*q0+s*q1;return r/np.linalg.norm(r)
    W=np.arccos(c);return (np.sin((1-s)*W)*q0+np.sin(s*W)*q1)/np.sin(W)
def rot2q(R):
    tr=np.trace(R)
    if tr>0:
        w=np.sqrt(1+tr)/2;return np.array([w,(R[2,1]-R[1,2])/(4*w),(R[0,2]-R[2,0])/(4*w),(R[1,0]-R[0,1])/(4*w)])
    i=np.argmax(np.diag(R));j,k=(i+1)%3,(i+2)%3
    x=np.zeros(3);x[i]=np.sqrt(1+R[i,i]-R[j,j]-R[k,k])/2;w=(R[k,j]-R[j,k])/(4*x[i]);x[j]=(R[j,i]+R[i,j])/(4*x[i]);x[k]=(R[k,i]+R[i,k])/(4*x[i])
    q=np.r_[w,x];return q if q[0]>=0 else -q
def q2R(q):
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def expR(k,th):
    K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]]);return np.eye(3)+np.sin(th)*K+(1-np.cos(th))*K@K
if __name__=="__main__":
    np.set_printoptions(precision=4,suppress=True,linewidth=140)
    T=2.0;q0,qf=-30.,45.
    c=cubic(q0,qf,T);print("cubic end",poly(c,T),poly(c,T,1));D=qf-q0
    print("cubic peak v/a",1.5*D/T,6*D/T**2, "num",abs(poly(c,np.linspace(0,T,2001),1)).max(),abs(poly(c,np.linspace(0,T,2001),2)).max())
    a=quintic(q0,qf,T);t=np.linspace(0,T,2001)
    print("quintic ends",poly(a,0),poly(a,T),poly(a,T,1),poly(a,T,2),"peak",1.875*D/T,5.7735*D/T**2,abs(poly(a,t,1)).max(),abs(poly(a,t,2)).max())
    # general quintic vs linear solve
    T_=1.7;A=np.array([[T_**k for k in range(6)],[k*T_**(k-1) if k>0 else 0 for k in range(6)],[k*(k-1)*T_**(k-2) if k>1 else 0 for k in range(6)]])
    Ai=np.vstack([[1,0,0,0,0,0],[0,1,0,0,0,0],[0,0,2,0,0,0],A]);bb=[0.3,0.5,-0.2,1.4,-0.4,0.9];ac=np.linalg.solve(Ai,bb)
    print("quintic general err",np.abs(np.array(quintic(.3,1.4,T_,.5,-.4,-.2,.9))-ac).max())
    f,tb,acc=lspb(q0,qf,T,vc=60.);q,v,aa=f(t);print("lspb tb",tb,"acc",acc,"end",q[-1],"cont err",np.abs(np.diff(q)).max())
    print("tmin examples (vmax 100 deg/s, amax 300):",[round(tmin(d,100,300),3) for d in (75,40,10)])
    # spline
    qs=np.array([-30,10,60,45.]);ts=np.array([0,1,2.5,4.]);v=spline_vel(qs,ts,0,0);segs=pw_cubic(qs,ts,v)
    print("spline vel",v)
    for k in (1,2):
        print("acc continuity at",ts[k],poly(segs[k-1],ts[k]-ts[k-1],2),poly(segs[k],0,2))
    # 434
    s=seg434(qs,np.diff(ts));print("434 coef shapes",[len(x) for x in s],"pos",poly(s[0],1),poly(s[1],1.5),poly(s[2],1.5),"v cont",poly(s[0],1,1),poly(s[1],0,1))
    # blends
    fb=blends(qs,ts,np.array([0,.4,.4,0]));print("blend",fb(0),fb(1.0),fb(2.5),fb(4.0))
    # slerp
    Ra=std(np.array([-20,25,-55,10,60,-30])*d2r)[-1][:3,:3];Rb=std(np.array([25,35,-75,-15,70,40])*d2r)[-1][:3,:3]
    qa,qb=rot2q(Ra),rot2q(Rb);print("q2R err",np.abs(q2R(qa)-Ra).max(),"slerp end",np.abs(q2R(slerp(qa,qb,1))-Rb).max())
    Rrel=Ra.T@Rb;th=np.arccos((np.trace(Rrel)-1)/2);k=vee(Rrel-Rrel.T)/(2*np.sin(th));print("axis-angle theta",th/d2r,k,"match",np.abs(Ra@expR(k,th)-Rb).max())
    mid=slerp(qa,qb,.5);print("slerp mid vs axis mid",np.abs(q2R(mid)-Ra@expR(k,th/2)).max())
    # cartesian line + IK tracking
    qA=np.array([-20,25,-55,10,60,-30])*d2r;qB=np.array([25,35,-75,-15,70,40])*d2r
    TA,TB=std(qA)[-1],std(qB)[-1];Ttot=2.0;N=201;ts_=np.linspace(0,Ttot,N)
    fq,_,_=lspb(0.,1.,Ttot,vc=0.75*1.0*1/ Ttot*2) if False else (None,0,0)
    s_=10*(ts_/Ttot)**3-15*(ts_/Ttot)**4+6*(ts_/Ttot)**5
    prev=qA.copy();Q=[];maxerr=0;ok=True
    for sv in s_:
        Tt=np.eye(4);Tt[:3,3]=TA[:3,3]+sv*(TB[:3,3]-TA[:3,3]);Tt[:3,:3]=q2R(slerp(qa,qb,sv))
        sols=ik(Tt,q4_ref=prev[3]);
        if not sols: ok=False;break
        best=min(sols,key=lambda x:np.abs(wrap(x[0]-prev)).max());prev=best[0];Q.append(prev);maxerr=max(maxerr,np.abs(std(prev)[-1][:3,3]-Tt[:3,3]).max())
    Q=np.array(Q);print("cart IK ok",ok,"pos err",maxerr,"in limits",np.all((Q>=QMIN)&(Q<=QMAX)),"q range deg",Q.min(0)/d2r,Q.max(0)/d2r)
    qd=np.gradient(Q,ts_,axis=0);print("max joint speed deg/s",np.abs(qd).max(0)/d2r,"min |sin q3+d| sin q5",np.min(np.abs(np.sin(Q[:,2]+DELTA)*np.sin(Q[:,4]))))
    print("line length",np.linalg.norm(TB[:3,3]-TA[:3,3]),"TA",TA[:3,3],"TB",TB[:3,3])
