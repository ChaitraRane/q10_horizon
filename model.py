"""Exact assignment dynamics; angles measured from +x, +y upward."""
import numpy as np

L = 0.5
G0 = 9.81
ALPHA, BETA, DELTA = 13/24, 1/8, 7/48
DT = 0.05
LIMIT = np.array([7., 4.])
WALL, FLOOR = -0.3, -0.1
TARGET = np.array([-0.27, 0.12])
INITIAL = np.array([np.pi/2, 0., 2., 0.])

def mass(q):
    c = np.cos(q[1])
    return np.array([[ALPHA+2*BETA*c, DELTA+BETA*c], [DELTA+BETA*c, DELTA]])

def coriolis(q, v):
    a,b = v
    return BETA*np.sin(q[1])*np.array([-b*(2*a+b), a*a])

def gravity(q):
    a,b = q
    return G0/4*np.array([3*np.cos(a)+np.cos(a+b), np.cos(a+b)])

def rhs(x, tau):
    q,v = x[:2], x[2:]
    return np.r_[v, np.linalg.solve(mass(q), tau-coriolis(q,v)-gravity(q))]

def points(q):
    a,b = np.asarray(q)[...,0], np.asarray(q)[...,1]
    elbow = L*np.stack([np.cos(a),np.sin(a)],axis=-1)
    tip = elbow+L*np.stack([np.cos(a+b),np.sin(a+b)],axis=-1)
    return elbow,tip

def ik(target=TARGET):
    x,y = target
    c = (x*x+y*y-2*L*L)/(2*L*L)
    if abs(c)>1: raise ValueError('Unreachable target')
    out=[]
    for b in [np.arccos(c),-np.arccos(c)]:
        a = np.arctan2(y,x)-np.arctan2(L*np.sin(b),L+L*np.cos(b))
        a=(a+np.pi)%(2*np.pi)-np.pi
        out.append(np.array([a,b]))
    return out

def target_pose():
    for q in ik():
        e,t=points(q)
        if min(e[0],t[0])>=WALL and min(e[1],t[1])>=FLOOR and np.all(np.abs(gravity(q))<=LIMIT):
            return q
    raise ValueError('No admissible equilibrium')
