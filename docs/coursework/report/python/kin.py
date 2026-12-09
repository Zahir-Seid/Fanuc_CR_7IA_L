import numpy as np
from fk import *
d2r=np.pi/180
L3=np.hypot(a3,d4); DELTA=np.arctan2(d4,a3)
QMIN=np.array([-170,-66,-191.5,-190,-120,-360])*d2r
QMAX=-QMIN.copy(); QMAX[1]=100*d2r
def Rz3(t): return Rz(t)[:3,:3]
def Rx3(t): return Rx(t)[:3,:3]
def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi
def R03(q1,q2,q3): return Rz3(q1)@Rx3(-np.pi/2)@Rz3(q2+q3-np.pi/2)@Rx3(-np.pi/2)
def ik(T,q4_ref=0.0):
    R=T[:3,:3];p=T[:3,3];pw=p-d6*R[:,2];xw,yw,zw=pw;rho0=np.hypot(xw,yw);sols=[]
    for sh in (+1,-1):
        q1=np.arctan2(yw,xw) if sh>0 else np.arctan2(-yw,-xw)
        if rho0<1e-9: q1=0.0
        rho=sh*rho0;dr=rho-a1;dz=zw-d1;r2=dr*dr+dz*dz
        C=(r2-a2**2-L3**2)/(2*a2*L3)
        if abs(C)>1+1e-12: continue
        C=np.clip(C,-1,1)
        for el in (+1,-1):
            be=el*np.arccos(C);q3=be-DELTA
            k1=a2+L3*np.cos(be);k2=L3*np.sin(be)
            q2=np.arctan2(k1*dr-k2*dz,k1*dz+k2*dr)
            R36=R03(q1,q2,q3).T@R;sb=np.hypot(R36[2,0],R36[2,1])
            if sb>1e-9:
                al=np.arctan2(R36[1,2],R36[0,2]);b=np.arctan2(sb,R36[2,2]);ga=np.arctan2(R36[2,1],-R36[2,0])
                for (q4,q5,q6,fl) in ((al,-b,ga,'N'),(al+np.pi,b,ga+np.pi,'F')):
                    sols.append((wrap(np.array([q1,q2,q3,q4,q5,q6])),('F' if sh>0 else 'B')+('U' if el>0 else 'D')+fl))
            else:
                if R36[2,2]>0: q5=0.0;q6=np.arctan2(R36[1,0],R36[0,0])-q4_ref
                else: q5=-np.pi;q6=np.arctan2(R36[1,0],R36[1,1])
                sols.append((wrap(np.array([q1,q2,q3,q4_ref,q5,q6])),('F' if sh>0 else 'B')+('U' if el>0 else 'D')+'S'))
    return sols
def jac(q):
    Ts=std(q);pe=Ts[6][:3,3];J=np.zeros((6,6))
    for i in range(6):
        z=Ts[i][:3,2];o=Ts[i][:3,3];J[:3,i]=np.cross(z,pe-o);J[3:,i]=z
    return J
def vee(S): return np.array([S[2,1],S[0,2],S[1,0]])
def wpr(R):
    P=np.arctan2(-R[2,0],np.hypot(R[0,0],R[1,0]));cp=np.cos(P)
    return np.array([np.arctan2(R[2,1]/cp,R[2,2]/cp),P,np.arctan2(R[1,0]/cp,R[0,0]/cp)])
def Eo_wpr(w,p,r): # omega = E*[Wd,Pd,Rd]
    cr,sr,cp,sp=np.cos(r),np.sin(r),np.cos(p),np.sin(p)
    return np.array([[cr*cp,-sr,0],[sr*cp,cr,0],[-sp,0,1]])
def logR(R):
    th=np.arccos(np.clip((np.trace(R)-1)/2,-1,1))
    if th<1e-9: return np.zeros(3)
    return th/(2*np.sin(th))*vee(R-R.T)
def newton_ik(Td,q0,tol=1e-10,maxit=50):
    q=q0.copy()
    for it in range(maxit):
        T=std(q)[-1];e=np.r_[Td[:3,3]-T[:3,3],logR(Td[:3,:3]@T[:3,:3].T)]
        if np.linalg.norm(e)<tol: return q,it,np.linalg.norm(e)
        q=q+np.linalg.solve(jac(q),e)
    return q,maxit,np.linalg.norm(e)
if __name__=="__main__":
    np.set_printoptions(precision=4,suppress=True,linewidth=140)
    rng=np.random.default_rng(3);worst=0;cnt=[];hit=0
    for _ in range(300):
        q=rng.uniform(QMIN*0.9,QMAX*0.9);q[4]=rng.uniform(0.15,1.9)*rng.choice([-1,1]);T=std(q)[-1]
        S=ik(T);cnt.append(len(S))
        for s,_l in S: worst=max(worst,np.abs(std(s)[-1]-T).max())
        hit+=any(np.abs(wrap(s-q)).max()<1e-8 for s,_l in S)
    print("ik: sols per pose",set(cnt),"worst FK err",worst,"orig found",hit,"/300")
    # jacobian vs finite diff
    q=np.array([30,20,-40,10,50,-15])*d2r;J=jac(q);T0=std(q)[-1];h=1e-6;Jn=np.zeros((6,6))
    for i in range(6):
        dq=np.zeros(6);dq[i]=h;T1=std(q+dq)[-1];Jn[:3,i]=(T1[:3,3]-T0[:3,3])/h;Jn[3:,i]=vee((T1[:3,:3]-T0[:3,:3])@T0[:3,:3].T)/h
    print("jac err",np.abs(J-Jn).max());print(J)
    # analytic
    w0=wpr(T0[:3,:3]);JA=np.zeros((6,6))
    for i in range(6):
        dq=np.zeros(6);dq[i]=h;T1=std(q+dq)[-1];JA[:3,i]=(T1[:3,3]-T0[:3,3])/h;JA[3:,i]=wrap(wpr(T1[:3,:3])-w0)/h
    E=np.eye(6);E[3:,3:]=Eo_wpr(*w0);print("J=E*JA err",np.abs(J-E@JA).max(),"detE",np.linalg.det(E[3:,3:]),np.cos(w0[1]))
    # det J
    mx=0
    for _ in range(200):
        q=rng.uniform(-2,2,6);Ts=std(q);xw=Ts[4][:3,3];rho=np.hypot(xw[0],xw[1])
        # signed rho: use frame-based
        pred=abs(rho*a2*L3*np.sin(q[2]+DELTA)*np.sin(q[4]));mx=max(mx,abs(abs(np.linalg.det(jac(q)))-pred))
    print("|detJ| formula err",mx,"delta deg",DELTA/d2r,"L3",L3,"rmax",a1+a2+L3)
    # newton
    q=np.array([30,20,-40,10,50,-15])*d2r;Td=std(q)[-1];print("newton",newton_ik(Td,q+0.15*np.ones(6)))
    # IK table for sample pose
    for s,l in ik(Td): print(l,np.round(s/d2r,2),"inlim",bool(np.all(s>=QMIN)&np.all(s<=QMAX)),np.abs(std(s)[-1]-Td).max())
