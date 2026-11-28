"""Re-creates the illustration figures used in the synopsis and slides (docs/figures)."""
import numpy as np, heapq, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle
from matplotlib.colors import LinearSegmentedColormap
import os
OUT=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "figures") + os.sep
NAVY="#1F4E9C"; ORANGE="#D9622B"; MAROON="#8B1E1E"; INK="#222222"; MUTED="#666666"; GRID="#DDDDDD"
plt.rcParams.update({"font.family":"DejaVu Sans","font.size":11,"axes.edgecolor":"#999999",
  "axes.labelcolor":INK,"xtick.color":MUTED,"ytick.color":MUTED,"axes.spines.top":False,"axes.spines.right":False})

# ---------- risk world ----------
N=60
yy,xx=np.mgrid[0:N,0:N]
def blob(cx,cy,s): return np.exp(-((xx-cx)**2+(yy-cy)**2)/(2*s*s))
fire=np.clip(1.0*blob(30,30,7)+0.8*blob(22,40,5),0,1)
smoke=np.clip(0.55*blob(38,24,9),0,1)
R=np.maximum(fire,smoke)
nfz=(xx>=44)&(xx<=52)&(yy>=36)&(yy<=46)
R[nfz]=1.0
obst=np.zeros((N,N),bool)
for (x0,y0,w,h) in [(10,8,6,10),(14,44,8,5),(46,8,5,12),(5,26,5,6),(52,26,4,6)]:
    obst[y0:y0+h,x0:x0+w]=True
start=(5,54); goal=(55,5)   # (x,y)

def plan(R,obst,rho,start,goal):
    INF=1e18; d=np.full((N,N),INF); prev={}
    sx,sy=start; d[sy,sx]=0; pq=[(0,0,start)]
    moves=[(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]
    while pq:
        f,g,(x,y)=heapq.heappop(pq)
        if (x,y)==goal: break
        if g>d[y,x]: continue
        for dx,dy in moves:
            nx,ny=x+dx,y+dy
            if 0<=nx<N and 0<=ny<N and not obst[ny,nx]:
                c=np.hypot(dx,dy)*np.exp(rho*R[ny,nx])
                ng=g+c
                if ng<d[ny,nx]:
                    d[ny,nx]=ng; prev[(nx,ny)]=(x,y)
                    h=np.hypot(goal[0]-nx,goal[1]-ny)
                    heapq.heappush(pq,(ng+h,ng,(nx,ny)))
    p=[goal]
    while p[-1]!=start: p.append(prev[p[-1]])
    return np.array(p[::-1])

cmap=LinearSegmentedColormap.from_list("risk",["#FFFFFF","#FDE3C8","#F5A15B","#D9622B","#8B1E1E"])
def draw_world(ax,R,obst,title):
    ax.imshow(R,cmap=cmap,vmin=0,vmax=1,origin="upper")
    o=np.ma.masked_where(~obst,obst)
    ax.imshow(o,cmap=LinearSegmentedColormap.from_list("o",["#4A4A4A","#4A4A4A"]),origin="upper")
    ax.add_patch(Rectangle((43.5,35.5),9,11,fill=False,hatch="///",ec="#555555",lw=1.2))
    ax.text(48,47.8,"No-fly zone",ha="center",va="top",fontsize=9,color=INK)
    ax.plot(*start,"o",ms=10,color=INK); ax.text(start[0]+1.5,start[1]+1.5,"Base",fontsize=10,fontweight="bold",color=INK,va="top")
    ax.plot(*goal,"*",ms=16,color=INK); ax.text(goal[0],goal[1]+3.2,"Victims",fontsize=10,fontweight="bold",color=INK,ha="center",va="top")
    ax.set_xticks([]); ax.set_yticks([]); ax.set_title(title,fontsize=12,color=INK,loc="left",fontweight="bold")
    for s in ax.spines.values(): s.set_visible(True); s.set_color("#BBBBBB")

def halo(ax,p,color,ls="-",lw=2.6):
    ax.plot(p[:,0],p[:,1],color="white",lw=lw+2.5,solid_capstyle="round")
    ax.plot(p[:,0],p[:,1],color=color,lw=lw,ls=ls,solid_capstyle="round",dash_capstyle="round")

p0=plan(R,obst,0,start,goal); p2=plan(R,obst,3,start,goal)
def stats(p):
    L=np.sum(np.hypot(*np.diff(p,axis=0).T)); risk=R[p[:,1],p[:,0]]
    return L,risk.max(),risk.mean()
print("rho0",stats(p0)); print("rho3",stats(p2))

# Fig A: risk-blind vs risk-aware
fig,ax=plt.subplots(figsize=(6.4,6.0),dpi=200)
draw_world(ax,R,obst,"Same map, two planners")
halo(ax,p0,INK,"--",2.2); halo(ax,p2,NAVY,"-",3)
from matplotlib.lines import Line2D
ax.legend(handles=[Line2D([],[],color=INK,ls="--",lw=2.2,label="Shortest path (A*, ρ = 0) – cuts through fire"),
  Line2D([],[],color=NAVY,lw=3,label="Risk-aware path (ρ = 3) – goes around fire")],loc="upper center",bbox_to_anchor=(0.5,-0.02),frameon=False,fontsize=10)
sm=plt.cm.ScalarMappable(cmap=cmap,norm=plt.Normalize(0,1))
cb=fig.colorbar(sm,ax=ax,fraction=0.04,pad=0.02); cb.set_label("Risk R(x)  (0 = safe, 1 = deadly)",color=INK); cb.outline.set_visible(False)
fig.tight_layout(); fig.savefig(OUT+"costmap_paths.png",bbox_inches="tight"); plt.close()

# Fig B: replanning when new hazard appears
R2=R.copy(); newfire=np.clip(blob(14,30,5)*1.0,0,1); R2=np.maximum(R2,newfire)
k=int(len(p2)*0.25); cur=tuple(p2[k])
p_new=plan(R2,obst,3,cur,goal)
fig,axs=plt.subplots(1,2,figsize=(11,5.2),dpi=200)
draw_world(axs[0],R,obst,"1. Planned route at take-off"); halo(axs[0],p2,NAVY)
draw_world(axs[1],R2,obst,"2. New fire appears → route repaired")
halo(axs[1],p2[:k+1],NAVY); halo(axs[1],p2[k:],"#8C8C8C",":",2)
halo(axs[1],p_new,NAVY)
axs[1].plot(*cur,"o",ms=9,color=NAVY,mec="white",mew=2)
axs[1].text(cur[0]+1.5,cur[1]+1.5,"Drone here",fontsize=9.5,color=NAVY,fontweight="bold",va="top")
axs[1].text(14,30,"New\nfire",fontsize=9,color="white",fontweight="bold",ha="center",va="center")
fig.tight_layout(); fig.savefig(OUT+"replanning.png",bbox_inches="tight"); plt.close()

# Fig C: utility decay
T=10; t=np.linspace(0,12,300); M=np.maximum(0,1-(t/T)**2)
fig,ax=plt.subplots(figsize=(6.4,3.8),dpi=200)
ax.plot(t,M,color=NAVY,lw=2.4)
for tt,lab in [(4,"Fast but safe"),(8,"Long detour")]:
    v=max(0,1-(tt/T)**2); ax.plot(tt,v,"o",ms=8,color=NAVY,mec="white",mew=2)
    ax.annotate(f"{lab}\nM = {v:.2f}",(tt,v),xytext=(10,8),textcoords="offset points",fontsize=10,color=INK)
ax.axvline(T,color="#999999",ls="--",lw=1); ax.text(T+0.15,0.85,"Deadline T",fontsize=10,color=MUTED)
ax.set_xlabel("Delivery time t (minutes)"); ax.set_ylabel("Mission value M(t)")
ax.set_ylim(0,1.12); ax.set_xlim(0,12); ax.grid(axis="y",color=GRID,lw=0.8)
ax.set_title("M(t) = max(0, 1 − (t/T)²): value drops as time passes",loc="left",fontsize=12,color=INK,fontweight="bold")
fig.tight_layout(); fig.savefig(OUT+"utility.png",bbox_inches="tight"); plt.close()

# Fig D: hypothesis trade-off (illustrative)
rho=np.array([0,0.5,1,2,5]); succ=np.array([0.55,0.75,0.88,0.95,0.98]); score=np.array([0.48,0.66,0.74,0.70,0.45])
fig,axs=plt.subplots(1,2,figsize=(10,3.8),dpi=200,sharey=True)
for ax,y,ttl in [(axs[0],succ,"Success rate keeps rising with ρ"),(axs[1],score,"Mission score peaks at a moderate ρ")]:
    ax.plot(range(5),y,color=NAVY,lw=2.2,marker="o",ms=8,mec="white",mew=2)
    ax.set_xticks(range(5)); ax.set_xticklabels([str(r) for r in rho]); ax.set_xlabel("Risk weight ρ")
    ax.set_ylim(0,1.05); ax.grid(axis="y",color=GRID,lw=0.8); ax.set_title(ttl,loc="left",fontsize=11.5,fontweight="bold",color=INK)
axs[1].annotate("best ρ",(2,0.74),xytext=(0,12),textcoords="offset points",ha="center",fontsize=10,color=INK)
fig.text(0.01,-0.03,"Illustrative shape of the hypothesis only – not measured results.",fontsize=9.5,color=MUTED,style="italic")
fig.tight_layout(); fig.savefig(OUT+"hypothesis.png",bbox_inches="tight"); plt.close()

# Fig E: timeline
phases=[("Review I and tool setup","2026-11-25","2026-11-28",False),("Environment and risk engine","2026-11-29","2026-12-04",False),
 ("Planner and SITL integration","2026-12-05","2026-12-10",False),("Benchmarks and report","2026-12-11","2026-12-18",False),("Final Review window","2026-12-14","2026-12-19",True)]
import datetime as dt
d0=dt.date(2026,11,25); D=lambda s:(dt.date.fromisoformat(s)-d0).days
fig,ax=plt.subplots(figsize=(10,3.4),dpi=200)
for i,(n,a,b,hl) in enumerate(phases):
    y=len(phases)-1-i; x=D(a); w=D(b)-x+1
    ax.add_patch(FancyBboxPatch((x,y-0.3),w,0.6,boxstyle="round,pad=0,rounding_size=0.25",fc=NAVY if hl else "#AFC3E3",ec="none"))
    lab=f"{dt.date.fromisoformat(a):%d %b} – {dt.date.fromisoformat(b):%d %b}"
    ax.text(x+w+0.4,y,lab,va="center",fontsize=9.5,color=INK,fontweight="bold" if hl else "normal")
ax.set_yticks(range(len(phases))); ax.set_yticklabels([p[0] for p in phases][::-1],fontsize=10.5,color=INK)
ticks=[0,7,14,21]; ax.set_xticks(ticks); ax.set_xticklabels(["25 Nov","2 Dec","9 Dec","16 Dec"])
ax.set_xlim(0,31); ax.set_ylim(-0.7,len(phases)-0.3); ax.grid(axis="x",color=GRID,lw=0.8); ax.tick_params(axis="y",length=0)
ax.spines["left"].set_visible(False)
ax.set_title("Build work ends 10 Dec, leaving time for benchmarks before the Final Review",loc="left",fontsize=12,fontweight="bold",color=INK)
fig.tight_layout(); fig.savefig(OUT+"timeline.png",bbox_inches="tight"); plt.close()

# Fig F: architecture / pipeline for docx
def box(ax,x,y,w,h,title,body,fc):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle="round,pad=0.02,rounding_size=0.08",fc=fc,ec="none"))
    ax.text(x+w/2,y+h-0.22,title,ha="center",va="top",fontsize=12,fontweight="bold",color="white")
    ax.text(x+w/2,y+h-0.62,body,ha="center",va="top",fontsize=9.5,color="white",linespacing=1.4)
fig,ax=plt.subplots(figsize=(10,3),dpi=200); ax.set_xlim(0,10); ax.set_ylim(0,2.4); ax.axis("off")
cols=["#3A6FB8",NAVY,"#16305F"]
items=[("1. Perception","Hazard zones placed on the map:\nfire, smoke, collapse, no-fly\n→ risk grid R(x)"),
       ("2. Cognition","Risk-Weighted D* Lite finds\na safe route → a few\nGPS waypoints"),
       ("3. Operation","Waypoints uploaded over\nMAVLink; the simulated drone\nflies in Mission Planner")]
for i,(t_,b_) in enumerate(items):
    x=0.1+i*3.35; box(ax,x,0.2,2.9,2.0,t_,b_,cols[i])
    if i<2: ax.annotate("",xy=(x+3.3,1.2),xytext=(x+2.95,1.2),arrowprops=dict(arrowstyle="-|>",color=INK,lw=1.8))
fig.savefig(OUT+"architecture.png",bbox_inches="tight"); plt.close()

# Fig G: simulation loop (Mission Planner)
fig,ax=plt.subplots(figsize=(10,3.2),dpi=200); ax.set_xlim(0,10); ax.set_ylim(0,2.6); ax.axis("off")
box(ax,0.05,0.3,2.5,2.0,"Python planner","Risk map + D* Lite\n(pymavlink script)","#3A6FB8")
box(ax,3.75,0.3,2.5,2.0,"ArduPilot SITL","Virtual quadcopter\n(physics + autopilot)\nstarted by\nMission Planner",NAVY)
box(ax,7.45,0.3,2.5,2.0,"Mission Planner","Map, flight path,\ntelemetry and\nGUIDED / AUTO modes","#16305F")
ax.annotate("",xy=(3.68,1.5),xytext=(2.62,1.5),arrowprops=dict(arrowstyle="-|>",color=INK,lw=1.8))
ax.annotate("",xy=(2.62,1.0),xytext=(3.68,1.0),arrowprops=dict(arrowstyle="-|>",color=MUTED,lw=1.4))
ax.text(3.15,1.6,"waypoints",ha="center",va="bottom",fontsize=9,color=INK)
ax.text(3.15,0.9,"position",ha="center",va="top",fontsize=9,color=MUTED)
ax.annotate("",xy=(7.38,1.3),xytext=(6.32,1.3),arrowprops=dict(arrowstyle="<|-|>",color=INK,lw=1.8))
ax.text(6.85,1.42,"MAVLink",ha="center",va="bottom",fontsize=9,color=INK)
fig.savefig(OUT+"simloop.png",bbox_inches="tight"); plt.close()

# Fig H: cost multiplier
r=np.linspace(0,1,100)
fig,ax=plt.subplots(figsize=(6.4,3.8),dpi=200)
for rr,ls in [(0,":"),(1,"--"),(3,"-")]:
    ax.plot(r,np.exp(rr*r),color=NAVY,lw=2.2,ls=ls)
    ax.text(1.02,np.exp(rr),f"ρ = {rr}",va="center",fontsize=10,color=INK)
ax.set_xlabel("Risk of the cell R(x)"); ax.set_ylabel("Cost multiplier  e^(ρ·R)")
ax.set_xlim(0,1.15); ax.grid(axis="y",color=GRID,lw=0.8)
ax.set_title("Bigger ρ makes risky cells 'more expensive'",loc="left",fontsize=12,fontweight="bold",color=INK)
fig.tight_layout(); fig.savefig(OUT+"costmult.png",bbox_inches="tight"); plt.close()

# Fig I: methodology flow (6 steps)
fig,ax=plt.subplots(figsize=(10,4.6),dpi=200); ax.set_xlim(0,10); ax.set_ylim(0,4.6); ax.axis("off")
steps=[("1. Set up scenario","Area around SITL home;\nhazard zones with GPS\ncoordinates + geofences"),
 ("2. Build risk grid","10 m cells;\nR(x) = max of all\nhazard layers"),
 ("3. Find safe route","Risk-Weighted D* Lite;\ncost = length × e^(ρ·R)"),
 ("4. Make waypoints","Line-of-sight pruning;\ncells → latitude/longitude\nat 30 m altitude"),
 ("5. Simulated flight","Mission Planner + SITL;\nupload mission over\nMAVLink; AUTO mode"),
 ("6. Re-route","Hazard spreads → repair\nroute → new waypoints\n(GUIDED mode)")]
cols=["#3A6FB8","#3A6FB8",NAVY,NAVY,"#16305F","#8B1A1A"]
pos=[(0.1,2.45),(3.45,2.45),(6.8,2.45),(6.8,0.15),(3.45,0.15),(0.1,0.15)]
for (t_,b_),c,(x,y) in zip(steps,cols,pos):
    ax.add_patch(FancyBboxPatch((x,y),3.0,2.0,boxstyle="round,pad=0.02,rounding_size=0.08",fc=c,ec="none"))
    ax.text(x+1.5,y+1.78,t_,ha="center",va="top",fontsize=12,fontweight="bold",color="white")
    ax.text(x+1.5,y+1.3,b_,ha="center",va="top",fontsize=10,color="white",linespacing=1.4)
A=dict(arrowstyle="-|>",color=INK,lw=1.8)
ax.annotate("",xy=(3.42,3.45),xytext=(3.13,3.45),arrowprops=A)
ax.annotate("",xy=(6.77,3.45),xytext=(6.48,3.45),arrowprops=A)
ax.annotate("",xy=(8.3,2.2),xytext=(8.3,2.43),arrowprops=A)
ax.annotate("",xy=(6.48,1.15),xytext=(6.77,1.15),arrowprops=A)
ax.annotate("",xy=(3.13,1.15),xytext=(3.42,1.15),arrowprops=A)
ax.annotate("",xy=(1.6,2.43),xytext=(1.6,2.2),arrowprops=dict(arrowstyle="-|>",color="#8B1A1A",lw=1.8,ls="--"))
ax.text(1.75,2.32,"loop while flying",fontsize=8.5,color="#8B1A1A",va="center")
fig.savefig(OUT+"method_flow.png",bbox_inches="tight"); plt.close()
