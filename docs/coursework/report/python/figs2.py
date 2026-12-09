import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from traj import *
plt.rcParams.update({"font.size":9,"mathtext.fontset":"cm","axes.linewidth":0.6})
D=d2r
def clean3(ax):
    ax.set_xticks([]);ax.set_yticks([]);ax.set_zticks([])
    for p in (ax.xaxis,ax.yaxis,ax.zaxis): p.pane.set_visible(False); p.line.set_linewidth(0)
    ax.grid(False)
def stick(ax,q,col="#2e8b57",lw=4,alpha=1):
    Ts=std(q);P=np.array([Ts[i][:3,3] for i in (0,1,2,3,4,6)])
    ax.plot(*P.T,color=col,lw=lw,alpha=alpha,solid_capstyle="round");ax.scatter(*P[:5].T,color="k",s=10,zorder=5,alpha=alpha)
    T=Ts[6];o=T[:3,3]
    for k,c in zip(range(3),["#c0392b","#27ae60","#2980b9"]): ax.plot(*zip(o,o+60*T[:3,k]),color=c,lw=1.3)
def setax(ax,lim=((-300,800),(-500,500),(0,1000))):
    ax.set_xlim(*lim[0]);ax.set_ylim(*lim[1]);ax.set_zlim(*lim[2]);ax.set_box_aspect((lim[0][1]-lim[0][0],lim[1][1]-lim[1][0],lim[2][1]-lim[2][0]));clean3(ax)
# ---- F9 planar IK geometry
q=np.array([30,20,-40,10,50,-15])*D;Ts=std(q);pw=Ts[4][:3,3];rho=np.hypot(pw[0],pw[1]);zw=pw[2]
S=np.array([a1,d1]);dr,dz=rho-a1,zw-d1;r=np.hypot(dr,dz);C=(r*r-a2**2-L3**2)/(2*a2*L3)
def arm(be):
    k1=a2+L3*np.cos(be);k2=L3*np.sin(be);q2=np.arctan2(k1*dr-k2*dz,k1*dz+k2*dr);E=S+a2*np.array([np.sin(q2),np.cos(q2)]);return q2,E
be1=np.arccos(C);q2a,Ea=arm(be1);q2b,Eb=arm(-be1)
fig,ax=plt.subplots(figsize=(5.2,4.8));ax.set_aspect("equal");ax.axis("off")
W=np.array([rho,zw])
ax.annotate("",(0,1250),(0,-30),arrowprops=dict(arrowstyle="->",color="gray"));ax.text(10,1240,r"$z_0$")
ax.annotate("",(700,0),(-30,0),arrowprops=dict(arrowstyle="->",color="gray"));ax.text(690,-40,r"$\rho$")
for E,ls,lab in ((Ea,"-","elbow A"),(Eb,":","elbow B")):
    ax.plot(*zip(S,E),ls,color="#2e8b57",lw=3);ax.plot(*zip(E,W),ls,color="#2e8b57",lw=3);ax.scatter(*E,color="w",ec="k",zorder=5)
ax.plot(*zip(S,W),"--",color="#c0392b",lw=1.2);ax.scatter(*S,color="k",zorder=5);ax.scatter(*W,color="k",zorder=5)
ax.plot([0,a1,a1],[0,0,0],"k",lw=0)  # keep
ax.plot([a1,a1],[0,1100],"-.",color="gray",lw=.7);ax.plot([0,a1],[d1,d1],color="#e67e22",lw=2);ax.text(a1/2-8,d1+25,"$a_1$",color="#e67e22")
ax.plot([-20,-20],[0,d1],color="#e67e22",lw=2);ax.text(-85,d1/2,"$d_1$",color="#e67e22")
ax.text(S[0]-60,S[1]-35,"S ($J_2$)");ax.text(W[0]+12,W[1]-10,r"W ($\mathbf{p}_w$)");ax.text(Ea[0]-70,Ea[1]+15,"E (elbow)")
mid=lambda a,b:(a+b)/2;ax.text(*(mid(S,Ea)+[-55,0]),"$a_2$");ax.text(*(mid(Ea,W)+[10,18]),r"$L_3=\sqrt{a_3^2+d_4^2}$",fontsize=8);ax.text(*(mid(S,W)+[18,-45]),"$r$",color="#c0392b")
ax.plot([S[0],S[0]],[S[1],S[1]+250],":",color="gray");t=np.linspace(np.pi/2,np.pi/2-q2a,20);ax.plot(S[0]+170*np.cos(t),S[1]+170*np.sin(t),"k",lw=.8);ax.text(S[0]+40,S[1]+185,"$q_2$")
ax.set_xlim(-140,720);ax.set_ylim(-80,1260);fig.savefig("figs/f9_ik_plane.pdf",bbox_inches="tight");plt.close()
# ---- F10 eight solutions
rng=np.random.default_rng(5)
for _ in range(5000):
    qq=rng.uniform(QMIN*.8,QMAX*.8);qq[4]=rng.uniform(.4,1.5)*rng.choice([-1,1]);S8=ik(std(qq)[-1])
    if len(S8)==8: break
T8=std(qq)[-1];S8=ik(T8);np.save("q8_target.npy",qq)
fig=plt.figure(figsize=(7.2,3.9))
for i,(s,l) in enumerate(S8):
    ax=fig.add_subplot(2,4,i+1,projection="3d");stick(ax,s,col="#2e8b57" if np.all((s>=QMIN)&(s<=QMAX)) else "#999999",lw=3);setax(ax,((-500,800),(-600,600),(0,1100)));ax.view_init(18,-55)
    ax.set_title(f"{l[0]}{l[1]}{l[2]}",fontsize=8)
fig.tight_layout();fig.savefig("figs/f10_ik8.pdf",bbox_inches="tight");plt.close()
print("8-sol target q deg",np.round(qq/D,1));print([ (l,np.round(s/D,1).tolist(),bool(np.all((s>=QMIN)&(s<=QMAX)))) for s,l in S8])
# ---- F11 singularities
cfg=[("Elbow (arm stretched)\n$q_3=-\\delta$",np.array([0,90-5,-DELTA/D+0,0,50,0])*D),("Shoulder ($\\rho_w=0$)",np.array([0,0,-92.04,0,50,0])*D),("Wrist ($q_5=0$)",np.array([0,30,-60,0,0,0])*D)]
cfg[0]=(cfg[0][0],np.array([0,85,-DELTA/D,0,50,0])*D)
fig=plt.figure(figsize=(7,2.8))
for i,(t,qq_) in enumerate(cfg):
    ax=fig.add_subplot(1,3,i+1,projection="3d");stick(ax,qq_);setax(ax,((-300,1000),(-500,500),(0,1300)));ax.view_init(15,-60);ax.set_title(t,fontsize=8)
fig.tight_layout();fig.savefig("figs/f11_singular.pdf",bbox_inches="tight");plt.close()
# ---- F12 point-to-point profiles
T=2.0;t=np.linspace(0,T,801);q0,qf=-30.,45.
c=cubic(q0,qf,T);a5=quintic(q0,qf,T);f,tb,acc=lspb(q0,qf,T,60.);ql,vl,al=f(t)
fig,axs=plt.subplots(3,1,figsize=(5.2,5.8),sharex=True)
for d,(lab,ylab) in enumerate([("",r"$q$ [deg]"),("",r"$\dot q$ [deg/s]"),("",r"$\ddot q$ [deg/s$^2$]")]):
    axs[d].plot(t,poly(c,t,d),label="cubic",color="#2980b9");axs[d].plot(t,poly(a5,t,d),label="quintic",color="#c0392b")
    axs[d].plot(t,[ql,vl,al][d],"--",label="LSPB ($\\dot q_c=60$)",color="#27ae60");axs[d].set_ylabel(ylab);axs[d].grid(alpha=.3)
axs[0].legend(fontsize=8);axs[2].set_xlabel("t [s]");fig.tight_layout();fig.savefig("figs/f12_p2p.pdf",bbox_inches="tight");plt.close()
# ---- F13 waypoints
qs=np.array([-30,10,60,45.]);ts=np.array([0,1,2.5,4.]);tt=np.linspace(0,4,801)
v=spline_vel(qs,ts,0,0);sp=eval_pw(pw_cubic(qs,ts,v),ts,tt)
cv=pw_cubic(qs,ts,np.array([0,40,-10,0.]));cp=eval_pw(cv,ts,tt)
s434=seg434(qs,np.diff(ts));p434=np.zeros((3,len(tt)))
for i,x in enumerate(tt):
    k=min(np.searchsorted(ts,x,side='right')-1,2)
    for d in range(3): p434[d,i]=poly(s434[k],x-ts[k],d)
fb=blends(qs,ts,np.array([0,.4,.4,0]));pb=np.array([fb(x) for x in tt])
fig,axs=plt.subplots(1,2,figsize=(7.2,3.0))
axs[0].plot(tt,sp[0],label="cubic spline ($C^2$)",color="#c0392b");axs[0].plot(tt,cp[0],label="cubic, given $\\dot q_k$",color="#2980b9");axs[0].plot(tt,p434[0],label="4-3-4",color="#8e44ad");axs[0].plot(tt,pb,"--",label="parabolic blends",color="#27ae60")
axs[0].scatter(ts,qs,color="k",zorder=5);axs[0].set_xlabel("t [s]");axs[0].set_ylabel("$q$ [deg]");axs[0].legend(fontsize=7);axs[0].grid(alpha=.3)
axs[1].plot(tt,sp[2],color="#c0392b",label="spline");axs[1].plot(tt,cp[2],color="#2980b9",label="given $\\dot q_k$");axs[1].plot(tt,p434[2],color="#8e44ad",label="4-3-4");axs[1].set_xlabel("t [s]");axs[1].set_ylabel("$\\ddot q$ [deg/s$^2$]");axs[1].legend(fontsize=7);axs[1].grid(alpha=.3)
fig.tight_layout();fig.savefig("figs/f13_waypoints.pdf",bbox_inches="tight");plt.close()
# ---- F14 cartesian
qA=np.array([-20,25,-55,10,60,-30])*D;qB=np.array([25,35,-75,-15,70,40])*D;TA,TB=std(qA)[-1],std(qB)[-1];qa_,qb_=rot2q(TA[:3,:3]),rot2q(TB[:3,:3])
Ttot=2.;N=201;tq=np.linspace(0,Ttot,N);s_=10*(tq/Ttot)**3-15*(tq/Ttot)**4+6*(tq/Ttot)**5
prev=qA.copy();Q=[];Pp=[]
for sv in s_:
    Tt=np.eye(4);Tt[:3,3]=TA[:3,3]+sv*(TB[:3,3]-TA[:3,3]);Tt[:3,:3]=q2R(slerp(qa_,qb_,sv))
    best=min(ik(Tt,q4_ref=prev[3]),key=lambda x:np.abs(wrap(x[0]-prev)).max());prev=best[0];Q.append(prev);Pp.append(Tt[:3,3])
Q=np.array(Q);Pp=np.array(Pp)
# angular speed: slerp vs linear WPR
w_ang=[];Rs=[q2R(slerp(qa_,qb_,sv)) for sv in s_]
wprA=wpr(TA[:3,:3]);wprB=wpr(TB[:3,:3]);Re=[Rz3(a[2])@Ry3(a[1])@Rx3(a[0]) if False else None for a in []]
def Ry3(t):c,s=np.cos(t),np.sin(t);return np.array([[c,0,s],[0,1,0],[-s,0,c]])
Rl=[Rz3(a[2])@Ry3(a[1])@Rx3(a[0]) for a in [wprA+sv*(wprB-wprA) for sv in s_]]
Rlw=[Rz3(a[2])@Ry3(a[1])@Rx3(a[0]) for a in [wprA+sv*wrap(wprB-wprA) for sv in s_]]
def angspeed(Rs): return np.array([np.linalg.norm(logR(Rs[i+1]@Rs[i].T)) for i in range(len(Rs)-1)])/(tq[1]-tq[0])
fig=plt.figure(figsize=(7.4,2.9))
ax=fig.add_subplot(1,3,1,projection="3d")
for sv in (0,.5,1):
    k=int(round(sv*(N-1)));stick(ax,Q[k],alpha=.35+.65*sv,lw=3)
ax.plot(*Pp.T,color="#e67e22",lw=2);setax(ax,((-100,900),(-400,500),(0,1200)));ax.view_init(18,-50);ax.set_title("TCP line + robot",fontsize=8)
a2_=fig.add_subplot(1,3,2);
for i in range(6): a2_.plot(tq,Q[:,i]/D,label=f"$q_{i+1}$")
a2_.set_xlabel("t [s]");a2_.set_ylabel("deg");a2_.legend(fontsize=6,ncol=2);a2_.grid(alpha=.3);a2_.set_title("IK along the line",fontsize=8)
a3_=fig.add_subplot(1,3,3);a3_.plot(tq[:-1],angspeed(Rs)/D,label="SLERP",color="#27ae60");a3_.plot(tq[:-1],angspeed(Rlw)/D,label="linear $W,P,R$ (shortest)",color="#c0392b");a3_.plot(tq[:-1],angspeed(Rl)/D,":",label="linear $W,P,R$ (naive)",color="#7f8c8d");a3_.set_xlabel("t [s]");a3_.set_ylabel("$\\|\\omega\\|$ [deg/s]");a3_.legend(fontsize=7);a3_.grid(alpha=.3);a3_.set_title("Orientation interpolation",fontsize=8)
fig.tight_layout();fig.savefig("figs/f14_cartesian.pdf",bbox_inches="tight");plt.close()
print("peak ang speed slerp",angspeed(Rs).max()/D,"linear WPR naive",angspeed(Rl).max()/D,"wrapped",angspeed(Rlw).max()/D,"end err wrapped",np.abs(Rlw[-1]-TB[:3,:3]).max())
