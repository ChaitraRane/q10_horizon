"""PyBullet visualization of the exact nonlinear simulation; no contact response."""
from pathlib import Path
import time
import numpy as np
from model import *

def view(run,speed=1.,hold=True):
    try:
        import pybullet as pb
    except ImportError as exc:
        raise RuntimeError('PyBullet missing. Install with: python -m pip install pybullet') from exc
    if speed<=0: raise ValueError('speed must be positive')
    cid=pb.connect(pb.GUI)
    if cid<0: raise RuntimeError('Could not open PyBullet GUI (desktop display required)')
    try:
        pb.configureDebugVisualizer(pb.COV_ENABLE_GUI,0)
        pb.configureDebugVisualizer(pb.COV_ENABLE_SHADOWS,1)
        pb.resetDebugVisualizerCamera(cameraDistance=1.85,cameraYaw=0,cameraPitch=0,cameraTargetPosition=[-.12,0,.55])
        def box(half,pos,rgba):
            vis=pb.createVisualShape(pb.GEOM_BOX,halfExtents=half,rgbaColor=rgba)
            return pb.createMultiBody(baseMass=0,baseVisualShapeIndex=vis,basePosition=pos)
        box([.8,.24,.015],[.2,0,-.015],[.55,.60,.65,1])
        box([.015,.12,.65],[WALL-.015,.07,.65],[.70,.74,.78,.35])
        marker=pb.createVisualShape(pb.GEOM_SPHERE,radius=.009,rgbaColor=[.9,.05,.05,1])
        pb.createMultiBody(baseMass=0,baseVisualShapeIndex=marker,basePosition=[TARGET[0],-.075,TARGET[1]-FLOOR])
        robot=pb.loadURDF(str(Path(__file__).parent/'assets'/'two_link.urdf'),[0,0,-FLOOR],useFixedBase=True)
        pb.setJointMotorControlArray(robot,[0,1],pb.VELOCITY_CONTROL,forces=[0,0])
        # The exact assignment ODE includes separate rotor inertia; do not step Bullet's
        # rigid-body plant or add wall contacts, as either would change that ODE.
        pb.addUserDebugText('wall x = -0.30 m',[WALL-.16,0,1.18],textColorRGB=[.2,.2,.2],textSize=1.1)
        pb.addUserDebugText('target p*',[TARGET[0]-.07,0,TARGET[1]-FLOOR-.05],textColorRGB=[.9,.1,.1],textSize=1.0)
        status=-1; start=time.monotonic(); last=-1; prev_tip=None
        while pb.isConnected(cid):
            t=min((time.monotonic()-start)*speed,run.t[-1]); j=min(np.searchsorted(run.t,t),len(run.t)-1)
            if j!=last:
                q=run.x[j,:2]; v=run.x[j,2:]; e,p=points(q)
                for i in range(2): pb.resetJointState(robot,i,float(q[i]),float(v[i]))
                violated=min(e[0],p[0])<WALL or min(e[1],p[1])<FLOOR
                u=run.u[min(int(t/DT),len(run.u)-1)] if len(run.u) else np.array([np.nan,np.nan])
                text=f't={t:.2f} s | torque=({u[0]:+.2f}, {u[1]:+.2f}) Nm | '+('CENTERLINE VIOLATION' if violated else 'centerline clear')
                status=pb.addUserDebugText(text,[-.53,0,1.26],textColorRGB=[.9,.1,.1] if violated else [.1,.35,.1],textSize=1.2,replaceItemUniqueId=status)
                tip=[float(p[0]),-.085,float(p[1]-FLOOR)]
                if prev_tip is not None: pb.addUserDebugLine(prev_tip,tip,[.9,.1,.1] if violated else [.1,.3,.85],lineWidth=1.5)
                prev_tip=tip; last=j
            if t>=run.t[-1]: break
            time.sleep(1/60)
        if hold:
            while pb.isConnected(cid): time.sleep(.1)
    except KeyboardInterrupt:
        pass
    finally:
        if pb.isConnected(cid): pb.disconnect(cid)
