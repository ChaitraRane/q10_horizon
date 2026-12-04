"""Replay or replot the saved full nonlinear simulation without re-solving it."""
import argparse,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from model import target_pose

def load(folder):
    folder=Path(folder); a=np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,ndmin=2); u=np.loadtxt(folder/'torques.csv',delimiter=',',skiprows=1,ndmin=2); u=u.reshape(-1,3); m=json.loads((folder/'metrics.json').read_text()); return SimpleNamespace(t=a[:,0],x=a[:,1:5],tc=u[:,0],u=u[:,1:3],metrics=m,events=m.get('first_boundary_crossing_s',{}),controller=SimpleNamespace(qref=target_pose()))

def main():
    ap=argparse.ArgumentParser(description=__doc__); ap.add_argument('--results',type=Path,default=Path(__file__).parent/'results_seeded'/'N04'); ap.add_argument('--gui',action='store_true'); ap.add_argument('--speed',type=float,default=1.); ap.add_argument('--no-hold',action='store_true'); ap.add_argument('--show',action='store_true'); ap.add_argument('--gif',action='store_true',help='Save an animated solid-body front elevation'); args=ap.parse_args(); r=load(args.results)
    from plotting import plot_run
    stem='q10'
    plot_run(r,args.results/(stem+'.png'),args.show)
    if args.gif:
        from robot_visual import draw_robot
        from matplotlib import pyplot as plt
        from matplotlib.animation import FuncAnimation,PillowWriter
        from model import WALL,FLOOR
        fig,ax=plt.subplots(figsize=(5,5.5),layout='constrained')
        frames=np.linspace(0,r.t[-1],round(r.t[-1]*20)+1)
        def update(t):
            ax.clear(); j=np.argmin(abs(r.t-t)); e,p=draw_robot(ax,r.x[j,:2],labels=True,title=f'{"MPC" if "N" in r.metrics else "Clipped LQR"}  |  t = {r.t[j]:.2f} s'); ok=min(e[0],p[0])>=WALL and min(e[1],p[1])>=FLOOR; ax.text(.5,.02,'Centerline clear' if ok else 'WALL / FLOOR VIOLATION',transform=ax.transAxes,ha='center',va='bottom',color='#176a42' if ok else '#bd2228',fontsize=10,fontweight='bold'); return []
        ani=FuncAnimation(fig,update,frames=frames,interval=50,blit=False); ani.save(args.results/(stem+'_robot.gif'),writer=PillowWriter(fps=20),dpi=90); plt.close(fig)
    if args.gui:
        from viewer import view
        view(r,args.speed,not args.no_hold)
if __name__=='__main__': main()
