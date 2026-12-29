import numpy as np
from pathlib import Path
O = Path(__file__).parent / 'out'
raw = np.load(O/'raw.npz'); tf = np.load(O/'tf.npy', allow_pickle=True)
def run(n, i=2):
    d = np.load(O/f'{n}.npz'); k = sorted((k for k in d if k[0]=='c'), key=lambda k:int(k.split('_')[1]))[i]; return d[k], int(k[1:].split('_')[0])
def scan(n, i=2):
    d = np.load(O/f'{n}.npz'); k = sorted((k for k in d if k[0]=='s'), key=lambda k:int(k.split('_')[1]))[i]; return d[k]
def quat(q):
    x,y,z,w = q; return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def look(child, t):
    """child -> base_footprint, live joints interpolated at t"""
    T = np.eye(4)
    while child != 'base_footprint':
        e = [r for r in tf if r[2]==child]; e.sort(key=lambda r:r[0]); par = e[0][1]
        ts = np.array([r[0] for r in e], 'i8'); v = np.array([r[3:] for r in e], 'f8')
        v = v[0] if len(e)==1 else np.array([np.interp(t-ts[0], ts-ts[0], v[:,j]) for j in range(7)])
        M = np.eye(4); M[:3,:3] = quat(v[3:]/np.linalg.norm(v[3:])); M[:3,3] = v[:3]; T = M@T; child = par
    return T
NAMES = ['front','rear','left_front']
_, STAMP = run('merged')
RAW = []
for n in NAMES:
    ks = [k for k in raw if k.split('|')[0]==n]; k = min(ks, key=lambda k: abs(int(k.split('|')[1])-STAMP))
    p = raw[k]; RAW.append((p[np.isfinite(p).all(1)], look(f'{n}_lidar_link', int(k.split('|')[1]))))
