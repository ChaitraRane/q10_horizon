"""Required four panels for completed and aborted closed-loop runs."""
import numpy as np
import matplotlib.pyplot as plt
from model import *
from robot_visual import snapshot_panel

def plot_run(run,path,show=False):
    t,x=run.t,run.x; e,p=points(x[:,:2]); m=run.metrics
    fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    end=max(t[-1],DT); ax=axs[0,0]
    for i in range(2):
        line,=ax.plot(t,x[:,i],marker='o' if len(t)==1 else None,label=rf'$q_{i+1}$'); ax.axhline(run.controller.qref[i],color=line.get_color(),ls=':',lw=.8)
    ax.set(xlabel='Time (s)',ylabel='Angle (rad)',title='(a) Joint angles',xlim=(0,end)); ax.legend()
    ax=axs[0,1]
    if len(run.u):
        tc=np.r_[run.tc,t[-1]]; u=np.vstack([run.u,run.u[-1]])
        for i in range(2):
            line,=ax.step(tc,u[:,i],where='post',label=rf'$\tau_{i+1}$');
            for s in [-1,1]: ax.axhline(s*LIMIT[i],ls=':',color=line.get_color(),lw=.9)
        ax.legend()
    else:
        for v in [-7,-4,4,7]: ax.axhline(v,ls=':',color='0.5',lw=.8)
        ax.text(.5,.5,'Initial optimization failed;\nno torque applied',transform=ax.transAxes,ha='center',va='center')
    ax.set(xlabel='Time (s)',ylabel='Torque (Nm)',title='(b) Applied torques',xlim=(0,end))
    ax=axs[1,0]; ax.plot(t,e[:,0],marker='o' if len(t)==1 else None,label='Elbow'); ax.plot(t,p[:,0],marker='o' if len(t)==1 else None,label='Tip'); ax.axhline(WALL,color='k',ls='--',label='Wall'); tm=m['tip_x_min_time_s']; xm=m['min_position_m']['tip_x']; ax.plot(tm,xm,'ko',ms=3); ax.text(.03,.12,f'Min. tip clearance: {1000*(xm-WALL):.3f} mm',transform=ax.transAxes,fontsize=9,bbox=dict(facecolor='white',alpha=.85,edgecolor='none'))
    ax.set(xlabel='Time (s)',ylabel='Horizontal position (m)',title='(c) Wall clearance',xlim=(0,end)); ax.legend()
    times=[0] if len(t)==1 else np.unique(np.clip([0,t[-1]/4,tm,t[-1]/2,t[-1]],0,t[-1])).tolist()
    snapshot_panel(fig,axs[1,1],t,x,times)
    for ax in [axs[0,0],axs[0,1],axs[1,0]]: ax.grid(alpha=.17)
    status='SUCCESS' if m['success'] else ('STOP: solver failure at %.2f s'%m['failure']['time_s'] if m['failure'] else 'FAIL: safety or terminal test')
    fig.suptitle(f'Q10 — N={m["N"]}, horizon={m["horizon_s"]:.2f} s | {status}',fontsize=14,fontweight='bold'); fig.savefig(path,dpi=180,bbox_inches='tight')
    if show: plt.show()
    plt.close(fig)
