"""Multiple-shooting NMPC with five RK4 substeps."""
import numpy as np
import casadi as ca
from scipy.linalg import solve_discrete_are
from model import *
class MPC:
    def __init__(self,N=20,Rscale=1.,margin=.001):
        self.N=N; self.Q=np.diag([100.,100.,10.,10.]); self.R=np.eye(2)*Rscale; self.margin=margin
        self.qref=target_pose(); self.ref=np.r_[self.qref,0.,0.]
        mi=np.linalg.inv(mass(self.qref)); A=np.block([[np.eye(2),DT*np.eye(2)],[np.zeros((2,2)),np.eye(2)]]); B=np.vstack([DT**2/2*mi,DT*mi]); self.P=solve_discrete_are(A,B,self.Q,self.R)
        z=ca.SX.sym('z',4); u=ca.SX.sym('u',2); a,b,v,w=ca.vertsplit(z)
        M=ca.vertcat(ca.horzcat(ALPHA+2*BETA*ca.cos(b),DELTA+BETA*ca.cos(b)),ca.horzcat(DELTA+BETA*ca.cos(b),DELTA))
        G=G0/4*ca.vertcat(3*ca.cos(a)+ca.cos(a+b),ca.cos(a+b)); C=BETA*ca.sin(b)*ca.vertcat(-w*(2*v+w),v*v)
        f=ca.Function('f',[z,u],[ca.vertcat(v,w,ca.solve(M,u-C-G))]); grav=ca.Function('grav',[z],[G]); self.f=f
        pos=ca.Function('pos',[z],[ca.vertcat(L*ca.cos(a)-WALL,L*(ca.cos(a)+ca.cos(a+b))-WALL,L*ca.sin(a)-FLOOR,L*(ca.sin(a)+ca.sin(a+b))-FLOOR)])
        h=DT/5; t=z; clear=[]
        for _ in range(5):
            k1=f(t,u); k2=f(t+h/2*k1,u); k3=f(t+h/2*k2,u); k4=f(t+h*k3,u); t=t+h/6*(k1+2*k2+2*k3+k4); clear.append(pos(t))
        self.step=ca.Function('step',[z,u],[t,ca.vertcat(*clear)])
        opt=ca.Opti(); X=opt.variable(4,N+1); U=opt.variable(2,N); x0=opt.parameter(4); opt.subject_to(X[:,0]==x0)
        opt.subject_to(opt.bounded(-7,U[0,:],7)); opt.subject_to(opt.bounded(-4,U[1,:],4)); opt.subject_to(pos(X[:,0])>=0)
        J=0
        for k in range(N):
            end,cl=self.step(X[:,k],U[:,k]); opt.subject_to(X[:,k+1]==end); opt.subject_to(cl>=margin)
            e=X[:,k]-self.ref; d=U[:,k]-grav(X[:,k]); J+=ca.mtimes([e.T,self.Q,e])+ca.mtimes([d.T,self.R,d])
        e=X[:,-1]-self.ref; J+=ca.mtimes([e.T,self.P,e]); opt.minimize(J)
        opt.solver('ipopt',{'expand':True,'print_time':False},{'print_level':0,'sb':'yes','max_iter':300,'tol':1e-8,'acceptable_tol':1e-7,'bound_relax_factor':0.0})
        self.opt,self.X,self.U,self.x0=opt,X,U,x0; self.prev=None; self.initial_plan=None
    def control(self,x):
        self.opt.set_value(self.x0,x)
        if self.prev is None and self.initial_plan is not None:
            X,U=self.initial_plan; self.opt.set_initial(self.X,X[:,:self.N+1]); self.opt.set_initial(self.U,U[:,:self.N])
        elif self.prev is None:
            self.opt.set_initial(self.X,np.linspace(x,self.ref,self.N+1).T); self.opt.set_initial(self.U,np.tile(gravity(self.qref)[:,None],(1,self.N)))
        else:
            X,U=self.prev; self.opt.set_initial(self.X,np.column_stack([x,X[:,2:],X[:,-1]])); self.opt.set_initial(self.U,np.column_stack([U[:,1:],U[:,-1]]))
        sol=self.opt.solve(); X=sol.value(self.X); U=sol.value(self.U).reshape(2,self.N); self.prev=X,U
        return np.clip(U[:,0],-LIMIT,LIMIT),sol.stats()['iter_count']
