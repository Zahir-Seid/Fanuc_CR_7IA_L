import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from fk import *
plt.rcParams.update({"font.size":9,"mathtext.fontset":"cm","axes.linewidth":0.6})
C=["#c0392b","#27ae60","#2980b9"]
def eq(ax,lo,hi):
    ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);ax.set_zlim(lo[2],hi[2]);ax.set_box_aspect((hi[0]-lo[0],hi[1]-lo[1],hi[2]-lo[2]))
def clean(ax):
    ax.set_xticks([]);ax.set_yticks([]);ax.set_zticks([])
    for p in (ax.xaxis,ax.yaxis,ax.zaxis): p.pane.set_visible(False); p.line.set_linewidth(0)
    ax.grid(False)
def triad(ax,T,L,name,lab=True,lw=1.6,fs=9):
    o=T[:3,3]
    for k,c,n in zip(range(3),C,"xyz"):
        e=o+L*T[:3,k]; ax.plot(*zip(o,e),color=c,lw=lw)
        if lab: ax.text(*(o+1.18*L*T[:3,k]),f"${n}_{{{name}}}$",color=c,fontsize=fs,ha="center",va="center")
def arc(ax,c,u,v,r,t0,t1,col="k",n=30):
    t=np.linspace(t0,t1,n);pts=np.array([c+r*(np.cos(a)*u+np.sin(a)*v) for a in t]);ax.plot(*pts.T,color=col,lw=0.9)
def vec(ax,o,v,col="k",lw=1.4,ls="-"):
    ax.quiver(*o,*v,color=col,lw=lw,arrow_length_ratio=0.12,linestyle=ls)
I4=np.eye(4)
# ---------- F1 frames A,B and vector
fig=plt.figure(figsize=(4.6,3.8));ax=fig.add_subplot(111,projection="3d")
TA=I4.copy();TB=Rz(0.6)@Rx(0.25)@Ry if False else None
def Ry(t): c,s=np.cos(t),np.sin(t);return np.array([[c,0,s,0],[0,1,0,0],[-s,0,c,0],[0,0,0,1]])
TB=Tx(2.0)@Tz(0.0);TB=Rz(0.55)@Ry(-0.25)@np.eye(4);TB[:3,3]=[2.2,1.4,1.1]
triad(ax,TA,1.2,"A");triad(ax,TB,1.2,"B")
p=np.array([3.4,2.6,2.3]);vec(ax,[0,0,0],TB[:3,3],"k");vec(ax,[0,0,0],p,"#8e44ad");vec(ax,TB[:3,3],p-TB[:3,3],"#e67e22")
ax.scatter(*p,color="#8e44ad",s=18)
ax.text(*(TB[:3,3]*0.5+[0.15,-0.3,0.0]),r"${}^{A}\mathbf{P}_{B\,org}$",fontsize=9)
ax.text(*(p*0.55+[-0.9,0.2,0.4]),r"${}^{A}\mathbf{p}$",color="#8e44ad",fontsize=9)
ax.text(*(TB[:3,3]+(p-TB[:3,3])*0.5+[0.2,0.1,0.25]),r"${}^{B}\mathbf{p}$",color="#e67e22",fontsize=9)
ax.text(*(p+[0.1,0.1,0.2]),"P",fontsize=10)
eq(ax,(-.3,-.3,-.3),(4,3.2,3));clean(ax);ax.view_init(22,-58);fig.tight_layout();fig.savefig("figs/f1_frames.pdf",bbox_inches="tight");plt.close()
# ---------- F2 cylindrical & spherical
fig=plt.figure(figsize=(6.4,3.1))
for k,(ttl) in enumerate(["Cylindrical $(\\rho,\\varphi,z)$","Spherical $(r,\\theta,\\varphi)$"]):
    ax=fig.add_subplot(1,2,k+1,projection="3d");ax.set_title(ttl,fontsize=9)
    for e,c,n in zip(np.eye(3),C,"xyz"): ax.plot(*zip([0,0,0],1.9*e),color="gray",lw=0.8);ax.text(*(2.05*e),f"${n}$",ha="center")
    ph=0.9
    if k==0:
        rho,z=1.5,1.2;P=np.array([rho*np.cos(ph),rho*np.sin(ph),z]);Q=np.array([P[0],P[1],0])
        ax.plot(*zip([0,0,0],Q),color=C[2]);ax.plot(*zip(Q,P),color=C[0]);ax.plot(*zip([0,0,0],P),"k--",lw=0.8)
        arc(ax,np.zeros(3),np.array([1,0,0]),np.array([0,1,0]),0.6,0,ph);ax.text(0.75,0.25,0,r"$\varphi$")
        ax.text(*(Q/2+[0.1,-0.25,0]),r"$\rho$",color=C[2]);ax.text(*(Q+[0.2,0,z/2]),"$z$",color=C[0])
    else:
        r,th=1.9,0.8;P=r*np.array([np.sin(th)*np.cos(ph),np.sin(th)*np.sin(ph),np.cos(th)]);Q=np.array([P[0],P[1],0])
        ax.plot(*zip([0,0,0],P),color=C[0]);ax.plot(*zip([0,0,0],Q),"k--",lw=0.8);ax.plot(*zip(Q,P),"k--",lw=0.8)
        u=np.array([0,0,1.0]);v=np.array([np.cos(ph),np.sin(ph),0]);arc(ax,np.zeros(3),u,v,0.7,0,th)
        arc(ax,np.zeros(3),np.array([1,0,0]),np.array([0,1,0]),0.6,0,ph)
        ax.text(0.2,0.1,0.85,r"$\theta$");ax.text(0.75,0.25,0,r"$\varphi$");ax.text(*(P/2+[0.15,-0.1,0.1]),"$r$",color=C[0])
    ax.scatter(*P,color="k",s=14);ax.text(*(P+[0.1,0.1,0.15]),"P")
    eq(ax,(-.1,-.1,-.1),(2.2,2.2,2.2));clean(ax);ax.view_init(22,-55)
fig.tight_layout();fig.savefig("figs/f2_coords.pdf",bbox_inches="tight");plt.close()
# ---------- F3 rotation: mapping vs operator (2D)
fig,axs=plt.subplots(1,2,figsize=(6.4,2.8))
th=np.deg2rad(35);R=np.array([[np.cos(th),-np.sin(th)],[np.sin(th),np.cos(th)]]);p=np.array([1.4,0.5])
for ax in axs: ax.set_aspect("equal");ax.axis("off");ax.set_xlim(-.4,2);ax.set_ylim(-.4,1.9)
ax=axs[0];ax.set_title("Operator: rotate the vector",fontsize=9)
ax.annotate("",(1.8,0),(0,0),arrowprops=dict(arrowstyle="->",color="gray"));ax.annotate("",(0,1.7),(0,0),arrowprops=dict(arrowstyle="->",color="gray"))
q=R@p;ax.annotate("",p,(0,0),arrowprops=dict(arrowstyle="->",color=C[2]));ax.annotate("",q,(0,0),arrowprops=dict(arrowstyle="->",color=C[0]))
ax.text(*(p+[.05,-.12]),r"$\mathbf{p}_1$",color=C[2]);ax.text(*(q+[-.2,.08]),r"$\mathbf{p}_2=R_K(\theta)\mathbf{p}_1$",color=C[0],fontsize=8)
t=np.linspace(np.arctan2(p[1],p[0]),np.arctan2(q[1],q[0]),20);ax.plot(0.7*np.cos(t),0.7*np.sin(t),"k",lw=.8);ax.text(.75,.55,r"$\theta$")
ax=axs[1];ax.set_title("Mapping: same point, rotated frame",fontsize=9)
ax.annotate("",(1.8,0),(0,0),arrowprops=dict(arrowstyle="->",color="gray"));ax.annotate("",(0,1.7),(0,0),arrowprops=dict(arrowstyle="->",color="gray"))
ax.text(1.85,-.12,"$x_A$");ax.text(.05,1.7,"$y_A$")
ex=R@[1.6,0];ey=R@[0,1.5];ax.annotate("",ex,(0,0),arrowprops=dict(arrowstyle="->",color=C[0]));ax.annotate("",ey,(0,0),arrowprops=dict(arrowstyle="->",color=C[1]))
ax.text(*(ex+[.03,.05]),"$x_B$",color=C[0]);ax.text(*(ey+[-.2,.0]),"$y_B$",color=C[1]);ax.scatter(*p,color="k",s=12);ax.text(*(p+[.06,-.05]),"P")
ax.text(.55,-.35,r"${}^{A}\mathbf{p}={}^{A}_{B}R\;{}^{B}\mathbf{p}$",fontsize=8)
fig.tight_layout();fig.savefig("figs/f3_operator_mapping.pdf",bbox_inches="tight");plt.close()
# ---------- F4 ZYX Euler stages
fig=plt.figure(figsize=(6.6,2.5))
a,b,c_=0.6,0.5,0.7
Ts=[I4,Rz(a),Rz(a)@Ry(b),Rz(a)@Ry(b)@Rx(c_)];names=["{0}","after $R_z(\\alpha)$","after $R_{y'}(\\beta)$","after $R_{x''}(\\gamma)$"]
for k in range(4):
    ax=fig.add_subplot(1,4,k+1,projection="3d");ax.set_title(names[k],fontsize=8)
    triad(ax,I4,1,"",lab=False,lw=0.8);
    for e in np.eye(3): pass
    triad(ax,Ts[k],1.0,"",lab=False,lw=1.8);eq(ax,(-1.2,)*3,(1.2,)*3);clean(ax);ax.view_init(20,-50)
fig.tight_layout();fig.savefig("figs/f4_euler_zyx.pdf",bbox_inches="tight");plt.close()
# ---------- F5 DH parameter definitions
def dhfig(mod):
    fig=plt.figure(figsize=(4.8,4.0));ax=fig.add_subplot(111,projection="3d")
    th,al,dd,aa=np.deg2rad(40),np.deg2rad(65),1.3,1.6
    ex,ez=np.array([1,0,0.]),np.array([0,0,1.])
    if not mod:
        P1=dd*ez;xi=np.array([np.cos(th),np.sin(th),0]);Oi=P1+aa*xi
        zi=(Rz(th)@Rx(al))[:3,2];yi=np.cross(zi,xi)
        ax.plot(*zip([0,0,-.5],[0,0,dd+.9]),color="gray",lw=.8);ax.text(0,0,dd+1.0,r"$z_{i-1}$",ha="center")
        ax.plot(*zip(Oi-1.0*zi,Oi+1.5*zi),color="gray",lw=.8);ax.text(*(Oi+1.65*zi),r"$z_i$",ha="center")
        vec(ax,[0,0,0],ex*1.3,C[0]);ax.text(1.5,0,0,r"$x_{i-1}$",color=C[0])
        ax.plot(*zip([0,0,0],P1),color="#e67e22",lw=2);ax.text(-.25,0,dd/2,"$d_i$",color="#e67e22")
        ax.plot(*zip(P1,Oi),color="#16a085",lw=2);ax.text(*(P1+aa*xi/2+[0,-.05,.18]),"$a_i$",color="#16a085")
        vec(ax,Oi,xi*1.0,C[0]);ax.text(*(Oi+1.15*xi),r"$x_i$",color=C[0])
        ax.plot(*zip(P1,P1+1.1*ex),color="gray",ls="--",lw=.7)
        arc(ax,P1,ex,np.array([0,1,0]),.7,0,th);ax.text(*(P1+[.85,.25,0]),r"$\theta_i$")
        ax.plot(*zip(Oi,Oi+1.0*ez),color="gray",ls="--",lw=.7)
        arc(ax,Oi,ez,yi if False else np.cross(xi,ez)*-1,0.75,0,al) if False else None
        # alpha arc in plane perpendicular to xi: from ez to zi
        u=ez;v=np.cross(xi,ez);v=v/np.linalg.norm(v);ang=np.arccos(np.clip(ez@zi,-1,1))
        if (zi@v)<0: v=-v
        arc(ax,Oi,u,v,.8,0,ang);ax.text(*(Oi+0.95*(np.cos(ang/2)*u+np.sin(ang/2)*v)+[0,0,.05]),r"$\alpha_i$",ha="left")
        ax.scatter(*[[0],[0],[0]],color="k",s=12);ax.scatter(*Oi,color="k",s=12);ax.text(0.1,0.1,-0.25,r"$O_{i-1}$");ax.text(*(Oi+[0.1,0.1,-.3]),r"$O_i$")
    else:
        zi=(Rx(al))[:3,2];P1=aa*ex;Oi=P1+dd*zi;xi=(Rx(al)@Rz(th))[:3,0]
        ax.plot(*zip([0,0,-.5],[0,0,1.6]),color="gray",lw=.8);ax.text(0,0,1.7,r"$z_{i-1}$",ha="center")
        ax.plot(*zip(Oi-1.0*zi,Oi+0.9*zi),color="gray",lw=.8);ax.text(*(Oi+1.05*zi),r"$z_i$",ha="center")
        vec(ax,[0,0,0],ex*1.0,C[0]);ax.text(1.1,0,-.2,r"$x_{i-1}$",color=C[0])
        ax.plot(*zip([0,0,0],P1),color="#16a085",lw=2);ax.text(*(P1/2+[0,0,-.25]),"$a_{i-1}$",color="#16a085")
        ax.plot(*zip(P1,Oi),color="#e67e22",lw=2);ax.text(*(P1+dd*zi/2+[.15,0,0]),"$d_i$",color="#e67e22")
        vec(ax,Oi,xi*1.0,C[0]);ax.text(*(Oi+1.15*xi),r"$x_i$",color=C[0])
        ax.plot(*zip(P1,P1+1.2*ez),color="gray",ls="--",lw=.7)
        u=ez;v=np.array([0,-1.,0]);arc(ax,P1,u,v,.9,0,al);ax.text(*(P1+[0.1,-.75,0.75]),r"$\alpha_{i-1}$")
        arc(ax,Oi,ex,np.cross(zi,ex),.7,0,th);ax.text(*(Oi+0.95*ex+[0,.2,0.0]),r"$\theta_i$")
        ax.scatter(0,0,0,color="k",s=12);ax.scatter(*Oi,color="k",s=12);ax.text(0.1,0.1,-0.25,r"$O_{i-1}$");ax.text(*(Oi+[0.1,0.1,-.3]),r"$O_i$")
    eq(ax,(-.8,-1.0,-.6),(2.8,1.6,3.3));clean(ax);ax.view_init(24,(-48 if not mod else 25));fig.tight_layout()
    fig.savefig("figs/f5_dh_%s.pdf"%("mod" if mod else "std"),bbox_inches="tight");plt.close()
dhfig(False);dhfig(True)
# ---------- F6 robot side view with dimensions (zero pose)
fig,ax=plt.subplots(figsize=(4.8,4.4));ax.set_aspect("equal");ax.axis("off")
P=[(0,0),(50,330),(50,770),(50,805),(470,805),(550,805)]
ax.add_patch(plt.Rectangle((-110,-25),220,25,color="#555"));ax.add_patch(plt.Rectangle((-45,0),90,330,fc="#d5d8dc",ec="k",lw=.8))
ax.add_patch(plt.Rectangle((20,330),60,440,fc="#2e8b57",ec="k",lw=.8,alpha=.85));ax.add_patch(plt.Rectangle((50,775),420,60,fc="#2e8b57",ec="k",lw=.8,alpha=.85))
ax.add_patch(plt.Rectangle((470,785),80,40,fc="#d5d8dc",ec="k",lw=.8))
for (x,z),n in zip([(0,330),(50,330),(50,770),(50,805),(470,805),(470,805)],["J1","J2","J3","","J4/5","J6"]): pass
for (x,z,n,dx,dy) in [(50,330,"J2",-45,0),(50,770,"J3",-45,0),(470,805,"J5",0,-48),(520,805,"J6",0,-60)]:
    ax.add_patch(plt.Circle((x,z),16,fc="w",ec="k",lw=1));ax.text(x+dx,z+dy,n,ha="center",va="center",fontsize=8,color="#c0392b")
ax.plot([0,0],[-40,330],"-.",color="#c0392b",lw=.8);ax.text(8,-62,"J1 axis ($z_0$)",fontsize=8,color="#c0392b")
ax.plot([100,520],[805,805],"-.",color="#c0392b",lw=.8)
def dim(x0,z0,x1,z1,t,off=(0,0),ha="center"):
    ax.annotate("",(x1,z1),(x0,z0),arrowprops=dict(arrowstyle="<->",lw=.8));ax.text((x0+x1)/2+off[0],(z0+z1)/2+off[1],t,ha=ha,va="center",fontsize=8,bbox=dict(fc="w",ec="none",pad=.5))
dim(-170,0,-170,330,r"$d_1=330$",(0,0));dim(0,-95,50,-95,r"$a_1=50$",(25,-28))
dim(150,330,150,770,r"$a_2=440$",(0,0));dim(-30,770,-30,805,r"$a_3=35$",(-52,0))
dim(50,900,470,900,r"$d_4=420$",(0,25));dim(470,900,550,900,r"$d_6=80$",(0,25))
ax.plot([550,550],[790,900],":",color="gray",lw=.7);ax.plot([470,470],[790,900],":",color="gray",lw=.7);ax.plot([50,50],[835,900],":",color="gray",lw=.7)
ax.text(300,-205,"Zero pose, side view (dimensions in mm)",fontsize=8,ha="center",style="italic")
ax.set_xlim(-260,620);ax.set_ylim(-230,980);fig.savefig("figs/f6_side.pdf",bbox_inches="tight");plt.close()
# ---------- F7/F8 robot 3D with frames
def robot3d(q,fn,view,title):
    Ts=std(q);fig=plt.figure(figsize=(5.4,4.6));ax=fig.add_subplot(111,projection="3d")
    pts=np.array([T[:3,3] for T in Ts]);
    pts2=[Ts[0][:3,3],Ts[1][:3,3],Ts[2][:3,3],Ts[3][:3,3],Ts[4][:3,3],Ts[6][:3,3]]
    ax.plot(*np.array(pts2).T,color="#2e8b57",lw=5,solid_capstyle="round");ax.scatter(*np.array(pts2[:5]).T,color="k",s=22,zorder=5)
    for i,T in enumerate(Ts):
        triad(ax,T,70,str(i),lab=True,lw=1.3,fs=7.5)
    ax.plot([-150,150,150,-150,-150],[-150,-150,150,150,-150],[0]*5,color="gray",lw=.8)
    eq(ax,(-200,-350,0),(700,350,1000)) if False else None
    ax.set_xlim(-200,700);ax.set_ylim(-450,450);ax.set_zlim(0,900);ax.set_box_aspect((900,900,900));clean(ax);ax.view_init(*view);ax.set_title(title,fontsize=9)
    fig.tight_layout();fig.savefig(fn,bbox_inches="tight");plt.close()
robot3d(np.zeros(6),"figs/f7_frames_zero.pdf",(18,-60),r"Frames $\{0\}\ldots\{6\}$, $q=0$")
robot3d(np.array([30,20,-40,10,50,-15])*d2r,"figs/f8_frames_pose.pdf",(22,-48),r"Frames, $q=[30,20,-40,10,50,-15]^\circ$")
print("ok")
