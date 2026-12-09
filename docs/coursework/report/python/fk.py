import numpy as np
d2r=np.pi/180
# model parameters [mm]
d1,a1,a2,a3,d4,d6=330.,50.,440.,35.,420.,80.
alpha=np.array([-90,0,-90,90,-90,0])*d2r
a=np.array([a1,a2,a3,0,0,0]); d=np.array([d1,0,0,d4,0,d6])
off=np.array([0,-90,0,0,0,0])*d2r
def Rz(t): c,s=np.cos(t),np.sin(t); return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]])
def Rx(t): c,s=np.cos(t),np.sin(t); return np.array([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]])
def Tz(z): T=np.eye(4);T[2,3]=z;return T
def Tx(x): T=np.eye(4);T[0,3]=x;return T
def std(q):
    Ts=[np.eye(4)];T=np.eye(4)
    for i in range(6):
        T=T@Rz(q[i]+off[i])@Tz(d[i])@Tx(a[i])@Rx(alpha[i]); Ts.append(T)
    return Ts
# modified: alpha_{i-1}, a_{i-1}
al_m=np.array([0,-90,0,-90,90,-90])*d2r; a_m=np.array([0,a1,a2,a3,0,0])
def mod(q):
    Ts=[np.eye(4)];T=np.eye(4)
    for i in range(6):
        T=T@Rx(al_m[i])@Tx(a_m[i])@Rz(q[i]+off[i])@Tz(d[i]); Ts.append(T)
    return Ts
if __name__=="__main__":
    np.set_printoptions(precision=4,suppress=True)
    q0=np.zeros(6); print("zero pose std\n",std(q0)[-1]); print("mod\n",mod(q0)[-1])
    q=np.array([30,20,-40,10,50,-15])*d2r
    Ts=std(q);Tm=mod(q);print("sample std\n",Ts[-1]);print("diff std-mod",np.abs(Ts[-1]-Tm[-1]).max())
    # wrist center reach, horizontal arm: q2=90, q3=-90
    q=np.array([0,90,-90,0,0,0])*d2r;T=std(q);print("reach pose flange",T[-1][:3,3],"J5 origin",T[5][:3,3],"horiz J5",T[5][0,3])
    # also q3 sign test
    for q3 in (-90,90):
        q=np.array([0,90,q3,0,0,0])*d2r;print(q3,std(q)[4][:3,3])
    # per-frame origins zero pose
    for i,T in enumerate(std(np.zeros(6))):print(i,T[:3,3],T[:3,2])
