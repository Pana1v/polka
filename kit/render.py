"""polka media kit: hero GIF frames, README banner, social card. Every point is polka_node input or output (capture.py).

python3 render.py [gif | key | banner | social]      key = one still per scene
"""
import os, sys, numpy as np
from multiprocessing import Pool
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from data import *

W, H, FPS = 800, 450, 12.5
SS = float(os.environ.get('SCALE', 1.6))       # layout units to pixels; points are never smoothed
PW, PH = round(W * SS), round(H * SS)
WHITE, GREY, FAINT, RED = (255, 255, 255), (150, 150, 150), (58, 58, 58), (255, 59, 48)
COL = np.array([[238, 238, 238], [255, 59, 48], [64, 150, 255.]])      # front, rear, left front
CEIL = 2.05                                     # ceiling hidden so the room is visible

A = np.concatenate([p for p, _ in RAW]); LAB = np.repeat(range(3), [len(p) for p, _ in RAW])
M, _ = run('merged'); D, _ = run('deskew'); V, _ = run('voxel')
SELF = [((-.75, -.42, -.1), (.1, .42, .62)), ((.1, -.45, -.1), (.80, .62, .62))]
inside = lambda lo, hi: ((D >= lo) & (D <= hi)).all(1)
yaw = np.degrees(np.arctan2(D[:, 1], D[:, 0])) % 360; sector = (yaw >= 90) & (yaw <= 180); rng = np.linalg.norm(D, axis=1)
BOX = ((-1.6, -.6, .05), (1.4, 2.2, 1.8)); SLAB = ((-3.3, -.5, .1), (1.6, 3.4, 1.0))
FILTERS = [  # name, setting, points kept, outline
    ('range', 'RANGE', '0.1 TO 2.0 M', (rng >= .1) & (rng <= 2), 'ring'),
    ('angular', 'ANGLE', 'KEEP 90 TO 180°', sector, 'wedge'),
    ('invert', 'ANGLE INVERTED', 'DROP 90 TO 180°', ~sector, 'wedge'),
    ('box', 'BOX', '3.0 × 2.8 × 1.75 M', inside(*BOX), [BOX]),
    ('height', 'HEIGHT', '0.1 TO 1.0 M', (D[:, 2] >= .1) & (D[:, 2] <= 1), [SLAB]),
    ('footprint', 'FOOTPRINT', 'CLEAR THE ROBOT', ~(inside(*SELF[0]) | inside(*SELF[1])), SELF),
    ('voxel', 'VOXEL', '10 CM GRID', np.ones(len(D), bool), None)]
assert np.abs(np.concatenate([p @ T[:3, :3].T + T[:3, 3] for p, T in RAW]) - M).max() < 1e-3
for k, _, _, keep, _ in FILTERS[:-1]:           # what is drawn as kept is exactly what the node published
    o, _ = run(k); assert keep.sum() == len(o) and np.abs(D[keep] - o).max() < 1e-5, (k, keep.sum(), len(o))
NEAR = V[cKDTree(V).query(D)[1]]
s = scan('deskew'); r = s[2:]; a = s[0] + s[1] * np.arange(len(r)); g = np.isfinite(r) & (r < 5)
SCAN = np.c_[r[g] * np.cos(a[g]), r[g] * np.sin(a[g]), np.full(g.sum(), .35)]
show = D[:, 2] < CEIL; band = (D[:, 2] > .5) & (D[:, 2] < 1.9)
ramp = lambda z: (.26 + .74 * np.clip(z / 1.9, 0, 1))[:, None]          # light rises with height
MONO = 245 * ramp(D[:, 2]) * np.ones(3); TINT = COL[LAB] * (.45 + .55 * ramp(D[:, 2]))

ease = lambda t: (lambda t: t * t * (3 - 2 * t))(np.clip(t, 0, 1))
# x, y, z, azimuth, elevation, log distance, log zoom. The deskew view uses a far camera and long lens: no parallax.
view = lambda x, y, z, az, el, dist, span: np.array([x, y, z, az, el, np.log(dist), np.log(.95 * dist / span)])
RAWV = view(-.35, .3, .75, -98, 24, 8, 6.7); MAIN = view(-.85, 1.2, .3, -98, 40, 6.6, 6.0)
TOP = view(-2.55, 1.15, 1.2, -90, 89.9, 60, 3.3); LIST = view(-1.75, 1.2, .35, -98, 42, 6.6, 6.2)

def proj(p, c, w=PW, h=PH):
    az, el = np.radians(c[3:5]); f = -np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    rt = np.array([-np.sin(az), np.cos(az), 0]); q = (p - c[:3] + f * np.exp(c[5])) @ np.stack([rt, np.cross(rt, f), f]).T
    k = np.exp(c[6]) * h / q[:, 2:].clip(.05); return np.c_[w / 2 + q[:, 0] * k[:, 0], h * .44 - q[:, 1] * k[:, 0]], q[:, 2]
def splat(img, p, col, c, size=2):
    h, w = img.shape[:2]; uv, z = proj(p, c, w, h); o = np.argsort(-z); uv, z, col = uv[o].astype(int), z[o], col[o]
    for dx in range(size):
        for dy in range(size):
            x, y = uv[:, 0] + dx, uv[:, 1] + dy; k = (x >= 0) & (x < w) & (y >= 0) & (y < h) & (z > .1); img[y[k], x[k]] = col[k]
def font(px, light=False): return ImageFont.truetype(os.environ['FONT_L' if light else 'FONT'], round(px))
def type_(d, x, y, text, px, fill, track=.12, right=False, light=False):
    """Letter-spaced text, y = baseline."""
    f = font(px, light); gap = px * track; wd = sum(d.textlength(ch, f) + gap for ch in text) - gap; x = x - wd if right else x
    for ch in text: d.text((x, y), ch, fill, f, anchor='ls'); x += d.textlength(ch, f) + gap
def outline(d, what, c, alpha):
    if alpha < .1: return
    col = tuple(int(v * alpha) for v in RED); ln = lambda P, close=False: d.line([tuple(q) for q in proj(np.array(P, float), c)[0]], fill=col, width=round(SS * 1.2))
    if what == 'ring': t = np.linspace(0, 2 * np.pi, 90); ln(np.c_[2 * np.cos(t), 2 * np.sin(t), 0 * t])
    elif what == 'wedge': ln([(0, 3.2, 0), (0, 0, 0), (-3.2, 0, 0)])
    elif what:
        for lo, hi in what:
            v = [[(lo, hi)[(j >> n) & 1][n] for n in range(3)] for j in range(8)]
            for j in range(8):
                for n in range(3):
                    if not j >> n & 1: ln([v[j], v[j | 1 << n]])

STEPS = 4
def S(step, title, sub, num, unit, **k): return dict(step=step, title=title, sub=sub, num=num, unit=unit, **k)
P = lambda n: f'{n:,}'
raw_ = lambda **k: S(0, 'THREE LIDARS', 'EACH IN ITS OWN FRAME', P(len(A)), 'POINTS', legend=1, **k)
mer_ = lambda **k: S(1, 'MERGE', 'ONE ROBOT FRAME, FROM LIVE TF', P(len(M)), 'POINTS', legend=1, **k)
des_ = lambda gap, **k: S(2, 'DESKEW', 'UNDO THE MOTION INSIDE EACH SCAN', gap, 'WALL GAP' if gap else '', **k)
pub_ = lambda **k: S(3, 'PUBLISH', 'ONE CLOUD, ONE SCAN', P(len(D)), 'POINTS', tf=1, dk=1, **k)
def fil_(i, t):
    u = ease(t / .42); j = i if u >= .5 else i - 1       # the count changes hands with the highlighted name
    n = len(D) if j < 0 else len(V) if FILTERS[j][0] == 'voxel' else int(FILTERS[j][3].sum())
    return S(4, 'FILTER', 'SWITCH ANY OF THEM LIVE', P(n), 'POINTS KEPT', pick=(i, u), c=LIST)
TL = [(1.4, lambda t: raw_(tf=0, c=RAWV)),
      (1.4, lambda t: mer_(tf=ease(t), c=RAWV + (MAIN - RAWV) * ease(t))),
      (1.2, lambda t: mer_(tf=1, c=MAIN)),
      (.9, lambda t: des_('', tf=1, dk=0, dim=ease(t), c=MAIN + (TOP - MAIN) * ease(t))),
      (1.1, lambda t: des_('8.1 CM', tf=1, dk=0, dim=1, c=TOP)),
      (.7, lambda t: des_('', tf=1, dk=ease(t), dim=1, c=TOP)),
      (1.2, lambda t: des_('4.5 CM', tf=1, dk=1, dim=1, c=TOP)),
      (.9, lambda t: pub_(dim=1 - ease(t), mono=ease(t), c=TOP + (LIST - TOP) * ease(t))),
      (.9, lambda t: pub_(mono=1, sweep=ease(t), c=LIST)),
      (.9, lambda t: pub_(mono=1, sweep=1, c=LIST))] + \
     [(.95, lambda t, i=i: fil_(i, t)) for i in range(len(FILTERS))] + [(1.0, lambda t: fil_(len(FILTERS) - 1, 1))]
FR = [(f, i / max(1, round(d * FPS) - 1)) for d, f in TL for i in range(round(d * FPS))]

def cloud(img, k):
    c = k['c']
    if 'pick' in k:
        i, u = k['pick']; name = FILTERS[i][0]; was = FILTERS[i - 1][3] if i else np.ones(len(D), bool); w = was + (FILTERS[i][3] * 1. - was) * u
        if name == 'voxel' and u == 1: m = V[:, 2] < CEIL; splat(img, V[m], (245 * ramp(V[:, 2]) * np.ones(3))[m], c, 4); return
        p = D + (NEAR - D) * u if name == 'voxel' else D; col = MONO * (.13 + .87 * w[:, None])
        for m in (show & (w < .5), show & (w >= .5)): splat(img, p[m], col[m], c)       # cut points stay behind as ghosts
        return
    u = k['tf']
    if u == 0: p = A
    elif u < 1: p = np.concatenate([q @ Slerp([0, 1], Rotation.from_matrix([np.eye(3), T[:3, :3]]))(u).as_matrix().T + T[:3, 3] * u for q, T in RAW])
    else: p = M + (D - M) * k.get('dk', 0)
    mono = k.get('mono', 0); col = TINT * (1 - mono) + MONO * mono; dim = k.get('dim', 0)
    if 'sweep' in k: col = col * .5
    if dim: rest = show & ~band; splat(img, p[rest], col[rest] * (1 - .88 * dim), c)
    m = show & band if dim else show; splat(img, p[m], col[m], c)
    if 'sweep' in k:
        th = np.arctan2(SCAN[:, 1], SCAN[:, 0]); m = (th + np.pi) / (2 * np.pi) <= k['sweep']; splat(img, SCAN[m], np.full((m.sum(), 3), RED), c, 6)

def draw(k):
    img = np.zeros((PH, PW, 3)); cloud(img, k)
    if 'pick' in k:
        i, t = k['pick']; im = Image.fromarray(img.clip(0, 255).astype('u1')); outline(ImageDraw.Draw(im), FILTERS[i][4], k['c'], max(0, 2 * t - 1)); img = np.array(im, float)
    img *= np.clip((PH * .985 - np.arange(PH)) / (PH * .30), .0, 1)[:, None, None] ** .8         # fade to black under the type
    if 'pick' in k: img *= np.clip((np.arange(PW) - PW * .16) / (PW * .2), .12, 1)[None, :, None]
    im = Image.fromarray(img.clip(0, 255).astype('u1')); d = ImageDraw.Draw(im); u = SS
    if 'pick' in k:
        i, t = k['pick']; pos = i - 1 + t if i else 0
        for j, (_, name, setting, _, _) in enumerate(FILTERS):
            y = 170 + (j - pos) * 40 + 20 * np.clip(j - pos, 0, 1); v = max(0, 1 - abs(j - pos) * .36)
            if v <= .05: continue
            type_(d, 32 * u, y * u, name, 24 * u, tuple([int(255 * v ** 1.5)] * 3), .1)
            near = max(0, 1 - 2.2 * abs(j - pos))
            if near: type_(d, 33 * u, (y + 17) * u, setting, 11 * u, tuple(int(x * near) for x in RED), .16)
    if k.get('legend'):
        for j, n in enumerate(['FRONT', 'REAR', 'LEFT FRONT']):
            y = (34 + 18 * j) * u; d.rectangle([32 * u, y - 7 * u, 39 * u, y], fill=tuple(COL[j].astype(int))); type_(d, 48 * u, y, n, 11 * u, GREY, .16)
    type_(d, 32 * u, 378 * u, k['title'], 34 * u, WHITE, .1); type_(d, 33 * u, 399 * u, k['sub'], 11 * u, GREY, .18)
    if k['num']: type_(d, 768 * u, 378 * u, k['num'], 34 * u, WHITE, .04, right=True, light=True); type_(d, 768 * u, 399 * u, k['unit'], 11 * u, GREY, .18, right=True)
    x0, x1, y = 32 * u, 768 * u, 424 * u; at = lambda j: x0 + (x1 - x0) * j / STEPS; d.line([x0, y, x1, y], fill=FAINT, width=round(u))
    d.line([x0, y, at(k['step']), y], fill=WHITE, width=round(u * 1.4))
    for j in range(STEPS + 1): q = 3.2 * u; d.ellipse([at(j) - q, y - q, at(j) + q, y + q], fill=(RED if j == k['step'] else WHITE) if j <= k['step'] else FAINT)
    return im
def still(w, h, cam, logo_h, text=None):
    """Logo on the left, the merged cloud on the right, both on black."""
    img = np.zeros((h, w, 3)); m = show; splat(img, D[m], MONO[m], cam, max(2, round(h / 330)))
    x, y = np.arange(w) / w, np.arange(h) / h; img *= (np.clip((x - .36) / .2, 0, 1)[None] * np.clip((1.02 - y) / .25, 0, 1)[:, None])[..., None]
    logo = Image.open('logo.png').convert('RGB'); logo = logo.resize((round(logo.width * logo_h / logo.height), logo_h), Image.LANCZOS)
    pad = np.zeros_like(img); top = (h - logo_h) // 2 - (h // 14 if text else 0); pad[top:top + logo_h, w // 40:w // 40 + logo.width] = np.array(logo)
    im = Image.fromarray(np.maximum(img, pad).clip(0, 255).astype('u1'))
    if text: type_(ImageDraw.Draw(im), w // 40 + logo.width * .057, top + logo_h + h * .05, text, h * .036, WHITE, .14)
    return im
def frame(i): f, t = FR[i]; draw(f(t)).save(f'frames/{i:04d}.png')

if __name__ == '__main__':
    mode = (sys.argv[1:] or ['gif'])[0]
    if mode == 'banner': still(1600, 480, view(-2.9, 1.25, .75, -98, 32, 6.6, 4.2), 440).save('banner.png'); sys.exit()
    if mode == 'social': still(1280, 640, view(-3.05, 1.25, .75, -98, 34, 6.6, 6.0), 400, 'EVERY LIDAR ON YOUR ROBOT. ONE CLEAN CLOUD.').save('social.png'); sys.exit()
    os.makedirs('frames', exist_ok=True); [os.remove(f'frames/{f}') for f in os.listdir('frames')]
    ids = range(len(FR))
    if mode == 'key': e = np.cumsum([round(d * FPS) for d, _ in TL]); ids = [int(x - 2) for x in e]
    with Pool(6) as p: p.map(frame, ids, 4)
    print(len(FR), 'frames', len(FR) / FPS, 's')
