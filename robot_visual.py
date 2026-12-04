"""Solid-body front elevations of the visual twin; geometry is illustrative only."""
import numpy as np
from matplotlib.patches import Polygon, Circle, Rectangle
from model import L, WALL, FLOOR, TARGET, points

def link(ax,a,b,width):
    a=np.asarray(a); b=np.asarray(b); d=(b-a)/np.linalg.norm(b-a); n=np.array([-d[1],d[0]])
    def strip(start,end,lo,hi,color,edge='none',lw=.4,z=3):
        p=[a+d*start+n*lo,a+d*end+n*lo,a+d*end+n*hi,a+d*start+n*hi]
        ax.add_patch(Polygon(p,closed=True,facecolor=color,edgecolor=edge,linewidth=lw,zorder=z))
    strip(.035,L-.035,-width/2,width/2,'#1b527e','#142c43',.6)
    strip(.055,L-.055,-width*.23,width*.38,'#4e97c0',z=4)
    strip(.07,L-.07,width*.31,width*.39,'#b0c8d7',z=5)
    for s in [.10,L-.10]: ax.add_patch(Circle(a+d*s,width*.085,facecolor='#263b4a',edgecolor='#b8c5cd',lw=.35,zorder=6))

def motor(ax,p,r):
    for rad,fc,ec in [(r,'#293847','#18222b'),(.80*r,'#b3c2cd','#5c6c79'),(.50*r,'#46596a','#1c2d3d'),(.23*r,'#d7a447','#735b31')]:
        ax.add_patch(Circle(p,rad,fc=fc,ec=ec,lw=.55,zorder=7))
    for a in np.arange(4)*np.pi/2:
        ax.add_patch(Circle(np.asarray(p)+.66*r*np.array([np.cos(a),np.sin(a)]),.065*r,fc='#293847',zorder=8))

def draw_robot(ax,q,limits=(-.65,.35,-.14,1.10),title='',labels=False):
    e,p=points(q); o=np.zeros(2); x0,x1,y0,y1=limits
    ax.add_patch(Rectangle((x0,y0),WALL-x0,y1-y0,facecolor='#e5e8ec',edgecolor='none',zorder=0))
    ax.add_patch(Rectangle((WALL,y0),x1-WALL,FLOOR-y0,facecolor='#e5e8ec',edgecolor='none',zorder=0))
    ax.axvline(WALL,color='#657380',ls='--',lw=.85,zorder=1); ax.axhline(FLOOR,color='#657380',lw=.85,zorder=1)
    ax.add_patch(Rectangle((-.075,FLOOR),.15,.035,fc='#263746',ec='#142331',lw=.5,zorder=2)); ax.add_patch(Rectangle((-.045,-.065),.09,.065,fc='#a5b2bf',ec='#3c4c59',lw=.5,zorder=2))
    link(ax,o,e,.073); link(ax,e,p,.058)
    d=(p-e)/L; n=np.array([-d[1],d[0]])
    a=p-.065*d; b=p-.020*d
    ax.add_patch(Polygon([a-.032*n,b-.032*n,b+.032*n,a+.032*n],fc='#293847',ec='#14222d',lw=.5,zorder=6))
    a=b; b=p-.004*d; ax.add_patch(Polygon([a-.020*n,b-.020*n,b+.020*n,a+.020*n],fc='#b3c2cd',ec='#526573',lw=.5,zorder=6))
    motor(ax,o,.057); motor(ax,e,.048)
    ax.plot(*p,'o',color='#176ee0',ms=3,zorder=10); ax.plot(*TARGET,'*',color='#cf292d',ms=6,mew=.4,mec='white',zorder=11)
    ax.set(xlim=(x0,x1),ylim=(y0,y1),aspect='equal',title=title)
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values(): s.set_color('#cbd2d9'); s.set_linewidth(.6)
    if labels:
        ax.set_xlabel('Wall: x = −0.3 m; floor: y = −0.1 m',fontsize=9)
        ax.plot([],[],'*',color='#cf292d',label='Target'); ax.plot([],[],'o',color='#176ee0',label='Tip center'); ax.legend(loc='upper right',fontsize=8)
    return e,p

def snapshot_panel(fig,ax,t,x,times):
    spec=ax.get_subplotspec(); ax.remove(); inner=spec.subgridspec(2,1,height_ratios=[.11,1],hspace=.02)
    heading=fig.add_subplot(inner[0]); heading.axis('off'); heading.text(.5,.5,'(d) Solid-body arm snapshots',ha='center',va='center',fontsize=11)
    row=inner[1].subgridspec(1,len(times),wspace=.025)
    for k,tt in enumerate(times):
        a=fig.add_subplot(row[k]); j=np.argmin(abs(t-tt)); draw_robot(a,x[j,:2],title=f'{t[j]:.2f} s'); a.title.set_fontsize(8)
        if k==0: a.set_xlabel('Wall / floor',fontsize=7)
        if k==len(times)-1: a.set_xlabel('Red ★: target',fontsize=7)
    return heading
