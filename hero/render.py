"""Four-step story of one polka tick. Every point is real polka_node input or output (see capture.py)."""
import sys, os, numpy as np
from multiprocessing import Pool
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R, Slerp
from data import *

W, H, FPS = 800, 450, 10; SS = float(os.environ.get('SCALE', 1.75))   # layout units; pixels = units * SS, no smoothing
PW, PH = round(W * SS), round(H * SS)
BG = np.array([13, 17, 23.]); INK = (240, 246, 252); MUTE = (139, 148, 158); ACC = (88, 166, 255)
COL = np.array([[86, 180, 255], [255, 150, 90], [120, 220, 150.]]); RED = np.array([255, 70, 80.])
F = lambda s, b=False: ImageFont.truetype(os.environ['FONT_B' if b else 'FONT'], round(s * SS))

M, _ = run('merged'); D, _ = run('deskew'); S_, _ = run('selff'); V, _ = run('voxel')
A = np.concatenate([p for p, _ in RAW]); LAB = np.repeat(range(3), [len(p) for p, _ in RAW])
BOX = [((-.75, -.42, -.1), (.1, .42, .62)), ((.1, -.45, -.1), (.80, .62, .62))]
hit = np.any([((D >= a) & (D <= b)).all(1) for a, b in BOX], 0)
assert np.abs(np.concatenate([p @ T[:3, :3].T + T[:3, 3] for p, T in RAW]) - M).max() < 1e-3   # merge = node output
assert (~hit).sum() == len(S_) and np.abs(D[~hit] - S_).max() < 1e-6                            # self-filter = node output
near = V[cKDTree(V).query(S_)[1]]
CEIL = 2.05; show = M[:, 2] < CEIL                    # ceiling hidden so the room can be seen from above
s = scan('voxel'); r = s[2:]; a = s[0] + s[1] * np.arange(len(r)); g = np.isfinite(r) & (r < 5)
SC = np.c_[r[g] * np.cos(a[g]), r[g] * np.sin(a[g]), np.full(g.sum(), .35)]
def height(z):
    t = np.clip(z / CEIL, 0, 1)[:, None]; lo, mid, hi = np.array([[70, 90, 190.], [60, 190, 200], [235, 235, 150]])
    return np.where(t < .5, lo + (mid - lo) * t * 2, mid + (hi - mid) * (t * 2 - 1))
HC_S, HC_V = height(S_[:, 2]), height(V[:, 2])
band = (D[:, 2] > .5) & (D[:, 2] < 1.9)             # wall height, kept bright in the deskew close-up

ease = lambda t: (lambda t: t * t * (3 - 2 * t))(np.clip(t, 0, 1))
# x, y, z, azimuth, elevation, log distance, log zoom. A far camera with a long lens is close to orthographic: no parallax in the close-up.
view = lambda x, y, z, az, el, dist, span: np.array([x, y, z, az, el, np.log(dist), np.log(.95 * dist / span)])
MAIN = view(-.85, 1.2, .55, -98, 40, 6.6, 5.9); TOP = view(-2.35, 1.35, 1.2, -90, 89.9, 60, 2.9); JUMBLE = view(-.35, .3, 1.1, -98, 24, 8, 6.4)
END = MAIN + [0, 0, 0, 26, -4, 0, 0]
def cam(c):
    az, el = np.radians(c[3:5]); f = -np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    rt = np.array([-np.sin(az), np.cos(az), 0]); return np.stack([rt, np.cross(rt, f), f]), c[:3] - f * np.exp(c[5])
def proj(p, c):
    Rm, o = cam(c); q = (p - o) @ Rm.T; k = np.exp(c[6]) * H * SS / q[:, 2:].clip(.05)
    return np.c_[W * SS / 2 + q[:, 0] * k[:, 0], H * SS * .47 - q[:, 1] * k[:, 0]], q[:, 2]
def splat(img, p, col, c, size=2):
    uv, z = proj(p, c); o = np.argsort(-z); uv = uv[o].astype(int); col = col[o] * np.clip(1.25 - (z[o] - np.exp(c[5]) + 7) / 16, .45, 1)[:, None]; z = z[o]
    for dx in range(size):
        for dy in range(size):
            x, y = uv[:, 0] + dx, uv[:, 1] + dy; k = (x >= 0) & (x < PW) & (y >= 0) & (y < PH) & (z > .1); img[y[k], x[k]] = col[k]

STEPS = 4
N = lambda n: f'{n:,} points'
def sc(step, title, sub, count, **k): return dict(step=step, title=title, sub=sub, count=count, **k)
raw_ = lambda **k: sc(-1, 'Three lidars', 'Each in its own frame', N(len(A)), legend=1, **k)
mer_ = lambda **k: sc(0, 'Merge', 'One robot frame, from live TF', N(len(M)), legend=1, **k)
des_ = lambda gap, **k: sc(1, 'Deskew', 'Undo the motion inside each scan', gap, **k)
fil_ = lambda n, **k: sc(2, 'Filter', 'Clear the footprint, thin to a 5 cm grid', N(n), **k)
pub_ = lambda **k: sc(3, 'Publish', 'One cloud and one scan', N(len(V)), **k)
# (seconds, scene); scene functions get t in 0..1
TL = [(1.5, lambda t: raw_(tf=0, c=JUMBLE)),
      (1.4, lambda t: mer_(tf=ease(t), c=JUMBLE + (MAIN - JUMBLE) * ease(t))),
      (1.3, lambda t: mer_(tf=1, c=MAIN)),
      (0.9, lambda t: des_('', tf=1, dk=0, dim=ease(t), c=MAIN + (TOP - MAIN) * ease(t))),
      (1.2, lambda t: des_('walls 8.1 cm apart', tf=1, dk=0, dim=1, c=TOP)),
      (0.8, lambda t: des_('', tf=1, dk=ease(t), dim=1, c=TOP)),
      (1.4, lambda t: des_('walls 4.5 cm apart', tf=1, dk=1, dim=1, c=TOP)),
      (0.9, lambda t: fil_(len(D), tf=1, dk=1, dim=1 - ease(t), c=TOP + (MAIN - TOP) * ease(t))),
      (1.1, lambda t: fil_(len(D), tf=1, dk=1, red=1, box=1, c=MAIN)),
      (0.4, lambda t: fil_(len(S_), tf=1, dk=1, red=1, gone=ease(t), c=MAIN)),
      (0.9, lambda t: fil_(len(S_), vx=ease(t), c=MAIN)),
      (1.0, lambda t: fil_(len(V), vx=2, c=MAIN)),
      (0.9, lambda t: pub_(vx=2, sweep=ease(t), c=MAIN)),
      (1.2, lambda t: pub_(vx=2, sweep=1, c=MAIN + (END - MAIN) * ease(t))),
      (1.7, lambda t: pub_(vx=2, sweep=1, c=END))]
FR = [(f, i / max(1, round(d * FPS) - 1)) for d, f in TL for i in range(round(d * FPS))]

def frame(i):
    f, t = FR[i]; k = f(t); c = k['c']; img = np.tile(BG, (PH, PW, 1))
    if 'vx' in k:
        if k['vx'] < 2:
            u = k['vx']; m = S_[:, 2] < CEIL; mix = COL[LAB[~hit]] * (1 - u) + HC_S * u
            splat(img, (S_ + (near - S_) * u)[m], mix[m], c)
        else: m = V[:, 2] < CEIL; splat(img, V[m], HC_V[m] * (.55 if 'sweep' in k else 1), c, 3)
    else:
        u = k['tf']
        if u == 0: p = A
        elif u < 1:
            q = []
            for pp, T in RAW:
                rot = Slerp([0, 1], R.from_matrix([np.eye(3), T[:3, :3]]))(u).as_matrix(); q.append(pp @ rot.T + T[:3, 3] * u)
            p = np.concatenate(q)
        else: p = M + (D - M) * k.get('dk', 0)
        col = COL[LAB].copy(); m = show.copy()
        if k.get('dim'): col[~band] = col[~band] * (1 - .88 * k['dim']) + BG * .88 * k['dim']
        if k.get('red'): col[~hit] *= .55; col[hit] = RED
        gone = k.get('gone', 0)
        if gone == 1: m &= ~hit
        elif gone: col[hit] = RED * (1 - gone) + BG * gone
        if k.get('dim'): splat(img, p[m & ~band], col[m & ~band], c); m &= band
        splat(img, p[m], col[m], c)
        if k.get('red') and gone < 1: splat(img, p[hit], col[hit], c, 3)
    if 'sweep' in k:
        th = np.arctan2(SC[:, 1], SC[:, 0]); m = (th + np.pi) / (2 * np.pi) <= k['sweep']; splat(img, SC[m], np.full((m.sum(), 3), [600, 600, 600.]), c, 6)
    im = Image.fromarray(img.clip(0, 255).astype('u1')); d = ImageDraw.Draw(im)
    if k.get('box'):
        for a_, b_ in BOX:
            v = np.array([[(a_, b_)[(j >> n) & 1][n] for n in range(3)] for j in range(8)]); uv, _ = proj(v, c)
            for x in range(8):
                for n in range(3):
                    if not x >> n & 1: d.line([*uv[x], *uv[x | 1 << n]], fill=(255, 120, 125), width=round(SS))
    # header and progress line sit on solid bands so text never fights the points
    bg = tuple(BG.astype(int)); d.rectangle([0, 0, PW, 66 * SS], fill=bg); d.rectangle([0, (H - 18) * SS, PW, PH], fill=bg)
    d.text((24 * SS, 10 * SS), k['title'], INK, F(24, 1)); d.text((24 * SS, 41 * SS), k['sub'], MUTE, F(15))
    d.text(((W - 24) * SS, 17 * SS), k['count'], INK, F(17, 1), anchor='ra')
    if k.get('legend'):
        x = (W - 24) * SS
        for n, cc in zip(['left front', 'rear', 'front'], COL[[2, 1, 0]]):
            w = d.textlength(n, F(14)); d.text((x - w, 41 * SS), n, MUTE, F(14)); d.ellipse([x - w - 14 * SS, 47 * SS, x - w - 6 * SS, 55 * SS], fill=tuple(cc.astype(int))); x -= w + 28 * SS
    cw = (W - 48 + 6) / STEPS
    for j in range(STEPS):
        x0 = 24 + j * cw; d.rectangle([x0 * SS, (H - 12) * SS, (x0 + cw - 6) * SS, (H - 10) * SS], fill=ACC if j <= k['step'] else (48, 54, 61))
    im.save(f'frames/{i:04d}.png')

if __name__ == '__main__':
    os.makedirs('frames', exist_ok=True); [os.remove(f'frames/{f}') for f in os.listdir('frames')]
    ids = range(len(FR))
    if sys.argv[1:] == ['key']:                 # one still per timeline entry
        n = np.cumsum([round(d * FPS) for d, _ in TL]); ids = [int(x - round(d * FPS) // 2 - 1) for x, (d, _) in zip(n, TL)]
    with Pool(6) as p: p.map(frame, ids, 4)
    print(len(FR), 'frames', len(FR) / FPS, 's')
