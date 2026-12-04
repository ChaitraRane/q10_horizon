"""Offline diagnostic: maximize the worst predicted tip clearance at the failed N=3 state.
This is a local NLP solved from several guesses, not a global infeasibility certificate.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'; os.environ['OMP_NUM_THREADS']='1'
from pathlib import Path
import json, numpy as np, casadi as ca
from model import *
from mpc import MPC
root=Path(__file__).parent/'results_seeded'; m=json.loads((root/'N03/metrics.json').read_text()); xf=np.array(m['failure']['state'])
seed=MPC(6); seed.control(INITIAL); c=MPC(3); c.initial_plan=seed.prev; c.control(INITIAL); X,U=c.prev
plan=[]
for k,x in enumerate(X.T):
    a,b,v,w=x; p=points(x[:2])[1]; plan.append({'t_s':k*DT,'tip_x_m':float(p[0]),'tip_vx_m_s':float(-L*(np.sin(a)*v+np.sin(a+b)*(v+w)))})
opt=ca.Opti(); u=opt.variable(2,3); s=opt.variable(); z=ca.DM(xf)
opt.subject_to(opt.bounded(-7,u[0,:],7)); opt.subject_to(opt.bounded(-4,u[1,:],4))
for k in range(3):
    z,cl=c.step(z,u[:,k]); opt.subject_to(cl[1::4]>=s); opt.subject_to(cl[0::4]>=.001); opt.subject_to(cl[2::4]>=.001); opt.subject_to(cl[3::4]>=.001)
opt.minimize(-s); opt.solver('ipopt',{'expand':True,'print_time':False},{'print_level':0,'sb':'yes','tol':1e-9,'max_iter':300,'bound_relax_factor':0.0})
guesses=[np.column_stack([U[:,1:],U[:,-1]]),np.zeros((2,3)),np.tile([[-7.],[-4.]],(1,3)),np.tile([[-7.],[4.]],(1,3)),np.tile([[7.],[-4.]],(1,3))]
rng=np.random.default_rng(1); guesses += [rng.uniform(-LIMIT[:,None],LIMIT[:,None],size=(2,3)) for _ in range(10)]
vals=[]
for g in guesses:
    opt.set_initial(u,g); opt.set_initial(s,-.1)
    try:
        sol=opt.solve(); vals.append({'min_tip_clearance_m':float(sol.value(s)),'torque_Nm':sol.value(u).tolist()})
    except RuntimeError: pass
out={'first_N3_plan':plan,'first_N3_plan_torques':U.tolist(),'failed_state':xf.tolist(),'failed_time_s':m['failure']['time_s'],'best_local_min_tip_clearance_m':max(v['min_tip_clearance_m'] for v in vals) if vals else None,'solved_starts':len(vals),'attempted_starts':len(guesses),'local_results':vals,'note':'Offline 3-step optimization; not a global infeasibility proof or a closed-loop run.'}
(root/'N03'/'diagnostic.json').write_text(json.dumps(out,indent=2)); print(json.dumps({k:v for k,v in out.items() if k!='local_results'},indent=2))
