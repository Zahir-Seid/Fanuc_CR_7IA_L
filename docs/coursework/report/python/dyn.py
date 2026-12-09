import numpy as np
from fk import std,a1,a2,a3,d1,d4,d6
d2r=np.pi/180
G=9.81
# CAD data (SolidWorks): mass [g], COM [mm] (X fwd, Y up, Z lateral; origin on mounting surface), L=(Lxx,Lxy,Lxz,Lyy,Lyz,Lzz) [g mm^2]
CAD={
"02_Turret_J1":(7170.21,(0,184.00,0),(29592669.99,0,0,33241873.48,0,29592669.99)),
"02_Turret_J1_1":(16074.81,(23.35,355.88,32.38),(153674807.47,23767137.13,15046738.86,83742368.15,29523332.52,140313749.46)),
"03_LowerArm_J2":(15334.31,(49.93,671.82,0),(307095925.12,-14710.33,0,32844337.46,0,307066001.89)),
"04_Elbow_J3":(4964.39,(77.86,914.00,58.10),(18090931.42,2952867.07,-2789257.17,21224041.07,-213257.62,15439694.38)),
"05_Forearm_J4":(3057.52,(286.43,932.00,4.81),(4602313.33,4.26,2703080.02,35804793.90,1.11,35400641.85)),
"06_Wrist_J5":(1798.96,(477.55,932.00,4.53),(2070143.23,2.30,-61565.37,2562501.67,11.70,2216570.16)),
"07_Flange_J6":(140.55,(539.03,932.00,0),(58624.58,0,0,42441.10,0,42441.10))}
LINKS=[["02_Turret_J1","02_Turret_J1_1"],["03_LowerArm_J2"],["04_Elbow_J3"],["05_Forearm_J4"],["06_Wrist_J5"],["07_Flange_J6"]]
def tensor(L): xx,xy,xz,yy,yz,zz=L; return np.array([[xx,-xy,-xz],[-xy,yy,-yz],[-xz,-yz,zz]])
Ccad=np.array([[1,0,0],[0,0,-1],[0,1,0.]])      # CAD -> frame {0}: x0=X, y0=-Z, z0=Y-127
def merge(names):
    m=sum(CAD[n][0] for n in names);c=sum(CAD[n][0]*np.array(CAD[n][1]) for n in names)/m;I=np.zeros((3,3))
    for n in names:
        dd=np.array(CAD[n][1])-c;I+=tensor(CAD[n][2])+CAD[n][0]*((dd@dd)*np.eye(3)-np.outer(dd,dd))
    return m,c,I
def link_params(scale=1.0,payload=0.0,pay_c=(0,0,0.1)):
    Ts=std(np.zeros(6));P=[]
    for i,names in enumerate(LINKS,1):
        m,c,I=merge(names);c0=Ccad@c-np.array([0,0,127.]);I0=Ccad@I@Ccad.T
        R=Ts[i][:3,:3];o=Ts[i][:3,3]
        ci=R.T@(c0-o)/1000;Ii=R.T@I0@R*1e-9;m=m/1000*scale;Ii=Ii*scale
        if i==6 and payload>0:
            pc=np.array(pay_c);mt=m+payload;cn=(m*ci+payload*pc)/mt
            Ii=Ii+m*((ci-cn)@(ci-cn)*np.eye(3)-np.outer(ci-cn,ci-cn))+payload*((pc-cn)@(pc-cn)*np.eye(3)-np.outer(pc-cn,pc-cn));m=mt;ci=cn
        P.append(dict(m=m,c=ci,I=Ii))
    return P
def kin(q):
    Ts=std(q);return [T[:3,:3] for T in Ts],[T[:3,3]/1000 for T in Ts]
def MG(q,P):
    R,o=kin(q);n=6;M=np.zeros((n,n));g=np.zeros(n)
    for i in range(1,7):
        pc=o[i]+R[i]@P[i-1]['c'];Jv=np.zeros((3,n));Jw=np.zeros((3,n))
        for j in range(i):
            z=R[j][:,2];Jv[:,j]=np.cross(z,pc-o[j]);Jw[:,j]=z
        Iw=R[i]@P[i-1]['I']@R[i].T;m=P[i-1]['m']
        M+=m*Jv.T@Jv+Jw.T@Iw@Jw;g+=m*Jv.T@np.array([0,0,G])
    return M,g
def dM(q,P,h=1e-6):
    out=[]
    for k in range(6):
        e=np.zeros(6);e[k]=h;out.append((MG(q+e,P)[0]-MG(q-e,P)[0])/(2*h))
    return out
def Cmat(q,qd,P):
    D=dM(q,P);C=np.zeros((6,6))
    for k in range(6):
        for j in range(6):
            C[k,j]=sum(0.5*(D[i][k,j]+D[j][k,i]-D[k][i,j])*qd[i] for i in range(6))
    return C,D
def tau_EL(q,qd,qdd,P):
    M,g=MG(q,P);C,_=Cmat(q,qd,P);return M@qdd+C@qd+g
def rnea(q,qd,qdd,P):
    R,o=kin(q);w=np.zeros(3);al=np.zeros(3);a_o=np.array([0,0,G])
    F=[];N=[]
    for i in range(1,7):
        z=R[i-1][:,2];wn=w+z*qd[i-1];aln=al+z*qdd[i-1]+np.cross(w,z*qd[i-1])
        r=o[i]-o[i-1];rc=o[i]+R[i]@P[i-1]['c']-o[i-1]
        a_c=a_o+np.cross(aln,rc)+np.cross(wn,np.cross(wn,rc));a_o=a_o+np.cross(aln,r)+np.cross(wn,np.cross(wn,r))
        Iw=R[i]@P[i-1]['I']@R[i].T
        F.append(P[i-1]['m']*a_c);N.append(Iw@aln+np.cross(wn,Iw@wn));w,al=wn,aln
    f=np.zeros(3);nn=np.zeros(3);tau=np.zeros(6)
    for i in range(6,0,-1):
        rc=o[i]+R[i]@P[i-1]['c']-o[i-1];r=o[i]-o[i-1]
        nn=N[i-1]+np.cross(rc,F[i-1])+nn+np.cross(r,f);f=F[i-1]+f
        tau[i-1]=R[i-1][:,2]@nn
    return tau
def potential(q,P):
    R,o=kin(q);return sum(P[i-1]['m']*G*(o[i]+R[i]@P[i-1]['c'])[2] for i in range(1,7))
if __name__=="__main__":
    np.set_printoptions(precision=4,suppress=True,linewidth=150)
    P=link_params()
    print("mass moving",sum(p['m'] for p in P))
    for i,p in enumerate(P,1):
        I=p['I'];print(i,"m=%.3f"%p['m'],"c_i[mm]=",np.round(p['c']*1000,2),"I[kgm2] xx,yy,zz,xy,xz,yz=",["%.4g"%v for v in (I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2])],"posdef",bool(np.all(np.linalg.eigvalsh(I)>0)))
    rng=np.random.default_rng(2);e1=0;e2=0;e3=0
    for _ in range(50):
        q=rng.uniform(-1.5,1.5,6);qd=rng.uniform(-2,2,6);qdd=rng.uniform(-5,5,6)
        a=tau_EL(q,qd,qdd,P);b=rnea(q,qd,qdd,P);e1=max(e1,np.abs(a-b).max())
        M,g=MG(q,P);e2=max(e2,np.abs(M-M.T).max())
        C,D=Cmat(q,qd,P);Md=sum(D[k]*qd[k] for k in range(6));N=Md-2*C;e3=max(e3,np.abs(N+N.T).max())
    print("EL vs Newton-Euler max err [Nm]:",e1,"| M symmetry",e2,"| Mdot-2C skew err",e3)
    q=np.array([30,20,-40,10,50,-15])*d2r
    M,g=MG(q,P);print("M(q) sample\n",M);print("eig M",np.linalg.eigvalsh(M));print("g(q) no payload",g)
    Pp=link_params(payload=7.0);Mp,gp=MG(q,Pp);print("g(q) 7kg payload @100mm",gp)
    P0=link_params(scale=0.0,payload=7.0);print("payload-only gravity (expect 0 47.27 36.94 -1.55 10.59 0):",MG(q,P0)[1])
    h=1e-6;gn=np.array([(potential(q+h*np.eye(6)[k],P)-potential(q-h*np.eye(6)[k],P))/(2*h) for k in range(6)]);print("g vs dP/dq err",np.abs(gn-g).max())
    def f(x):
        q_,qd_=x[:6],x[6:];M_,g_=MG(q_,P);C_,_=Cmat(q_,qd_,P);return np.r_[qd_,np.linalg.solve(M_,-C_@qd_-g_)]
    x=np.r_[q,np.zeros(6)];dt=2e-3;E=lambda x:0.5*x[6:]@MG(x[:6],P)[0]@x[6:]+potential(x[:6],P);E0=E(x)
    for k in range(500):
        k1=f(x);k2=f(x+dt/2*k1);k3=f(x+dt/2*k2);k4=f(x+dt*k3);x=x+dt/6*(k1+2*k2+2*k3+k4)
    print("energy: E0=%.3f J, dE over 1 s free motion=%.2e J, max|qdot|=%.2f rad/s"%(E0,E(x)-E0,np.abs(x[6:]).max()))
