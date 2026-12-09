import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from dyn import *
from traj import quintic,poly
np.set_printoptions(precision=4,suppress=True,linewidth=150)
# 2R planar check of closed-form (Spong) vs generic Jacobian-based E-L
m1=m2=1.;l1=1.;lc1=lc2=.5;I1=I2=1/12.;gg=9.81
def two_r(q,qd):
    c2,s2=np.cos(q[1]),np.sin(q[1]);c1,c12=np.cos(q[0]),np.cos(q[0]+q[1])
    M=np.array([[m1*lc1**2+m2*(l1**2+lc2**2+2*l1*lc2*c2)+I1+I2, m2*(lc2**2+l1*lc2*c2)+I2],[m2*(lc2**2+l1*lc2*c2)+I2, m2*lc2**2+I2]])
    h=-m2*l1*lc2*s2;C=np.array([[h*qd[1],h*(qd[0]+qd[1])],[-h*qd[0],0]]);g=np.array([(m1*lc1+m2*l1)*gg*c1+m2*lc2*gg*c12,m2*lc2*gg*c12]);return M,C,g
def two_r_generic(q,qd):  # numeric E-L: K,P by finite differences
    def pc(q): return [np.array([lc1*np.cos(q[0]),lc1*np.sin(q[0])]),np.array([l1*np.cos(q[0])+lc2*np.cos(q[0]+q[1]),l1*np.sin(q[0])+lc2*np.sin(q[0]+q[1])])]
    def Mq(q):
        M=np.zeros((2,2));h=1e-7
        J1=np.zeros((2,2));J2=np.zeros((2,2))
        for k in range(2):
            e=np.zeros(2);e[k]=h;J1[:,k]=(pc(q+e)[0]-pc(q-e)[0])/(2*h);J2[:,k]=(pc(q+e)[1]-pc(q-e)[1])/(2*h)
        w1=np.array([1,0]);w2=np.array([1,1])
        return m1*J1.T@J1+m2*J2.T@J2+I1*np.outer(w1,w1)+I2*np.outer(w2,w2)
    return Mq(q)
q=np.array([.4,.9]);qd=np.array([.3,-.5]);M,C,g=two_r(q,qd);print("2R M err",np.abs(M-two_r_generic(q,qd)).max(),"M",M,"g",g)
# trajectory torques: quintic joint-space qA->qB, T=2 s, payload 7 kg
qA=np.array([-20,25,-55,10,60,-30])*d2r;qB=np.array([25,35,-75,-15,70,40])*d2r;T=2.0;ts=np.linspace(0,T,201)
Pp=link_params(payload=7.0);P0=link_params()
def traj_tau(P):
    out=[];gout=[];err=0
    for t in ts:
        q=np.array([poly(quintic(qA[i],qB[i],T),t) for i in range(6)]);qd=np.array([poly(quintic(qA[i],qB[i],T),t,1) for i in range(6)]);qdd=np.array([poly(quintic(qA[i],qB[i],T),t,2) for i in range(6)])
        a=tau_EL(q,qd,qdd,P);out.append(a);gout.append(MG(q,P)[1])
        if abs(t-ts[::20][0])<1e-9 or int(round(t/(T/200)))%25==0: err=max(err,np.abs(a-rnea(q,qd,qdd,P)).max())
    return np.array(out),np.array(gout),err
tp,gp,e1=traj_tau(Pp);t0,g0,e0=traj_tau(P0)
print("EL-NE along traj:",e1,e0)
print("peak |tau| with 7kg [N m]:",np.abs(tp).max(0));print("peak |tau| no payload:",np.abs(t0).max(0));print("peak |gravity| with 7kg:",np.abs(gp).max(0))
print("tau at t=0 w/ payload",tp[0],"at T",tp[-1])
fig,axs=plt.subplots(1,2,figsize=(7.4,2.9))
for i in range(6): axs[0].plot(ts,tp[:,i],label=f"$\\tau_{i+1}$")
axs[0].set_xlabel("t [s]");axs[0].set_ylabel("N m");axs[0].set_title("Inverse dynamics (7 kg payload)",fontsize=9);axs[0].grid(alpha=.3);axs[0].legend(fontsize=6,ncol=2)
for i in range(6): axs[1].plot(ts,gp[:,i],label=f"$g_{i+1}$")
axs[1].set_xlabel("t [s]");axs[1].set_title("Gravity part $\\mathbf{g}(\\mathbf{q})$",fontsize=9);axs[1].grid(alpha=.3)
fig.tight_layout();fig.savefig("figs/f15_torques.pdf",bbox_inches="tight");plt.close()
q=np.array([30,20,-40,10,50,-15])*d2r;M,g=MG(q,P0);print(np.array2string(M,precision=4,suppress_small=True));
for t_ in (0,): pass
