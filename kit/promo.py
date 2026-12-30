"""polka promo film: fast cuts of the same real clouds as render.py, monochrome, on a synthesized 120 BPM track.

python3 promo.py [film | key]      writes promo/%04d.jpg and promo.wav; encode.sh turns them into promo.mp4
"""
import os, sys, wave, numpy as np
from functools import lru_cache
from multiprocessing import Pool
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter
from render import A, D, M, SCAN, RAW, FILTERS, NEAR, Rotation, Slerp, ease, font, view

W, H, FPS, BEAT = 1920, 1080, 30, 15            # one beat = 15 frames = 0.5 s
KEEP = {k: keep for k, _, _, keep, _ in FILTERS}
low = lambda p: np.where(p[:, 2] < 2.05, .35 + .65 * np.clip(p[:, 2] / 1.9, 0, 1), 0)
LD = low(D)
mix = lambda a, b, t: a + (b - a) * t

def merge(u): return np.concatenate([q @ Slerp([0, 1], Rotation.from_matrix([np.eye(3), T[:3, :3]]))(u).as_matrix().T + T[:3, 3] * u for q, T in RAW])
def cut(name, t):                               # the filter bites on the off-beat
    return D, LD * np.where(KEEP[name], 1.25, 1 if t < .3 else .05)
WIDE = lambda a, b, el=38, sp=5.6: (view(-.85, 1.2, .5, a, el, 6.2, sp), view(-.85, 1.2, .5, b, el - 4, 5.6, sp * .92))
# beats, word, black on white?, camera from and to, focus blur, points(t) -> xyz, brightness
SHOTS = [
    (2, 'THREE LIDARS', 0, (view(-.7, .1, 1.2, -60, 12, 3.2, 2.6), view(-.5, .2, 1.0, -80, 16, 3.8, 3.4)), 1.0, lambda t: (A, LD * .9)),
    (2, 'THREE FRAMES', 0, (view(-.2, .4, 1.4, 150, 20, 4, 3.0), view(-.2, .3, 1.2, 120, 28, 4.6, 4.2)), .8, lambda t: (A, LD * .9)),
    (2, 'MERGE', 0, (view(-.4, .6, .8, -70, 24, 6, 5.4), view(-.85, 1.2, .5, -100, 40, 6.2, 5.6)), .3, lambda t: (merge(ease(t * 1.5)), LD)),
    (1, 'ONE CLOUD', 1, WIDE(-104, -86), .2, lambda t: (D, LD * 1.3)),
    (2, 'DESKEW', 0, (view(-2.3, 2.0, 1.2, -90, 89.9, 30, 1.7), view(-2.35, 1.9, 1.2, -84, 89.9, 30, 1.35)), 0, lambda t: (M + (D - M) * ease(t * 2.2 - .7), LD * ((D[:, 2] > .5) & (D[:, 2] < 1.9)) * 1.3)),
    (1, 'EVERY POINT', 0, (view(1.15, 1.25, .55, 190, 6, 1.5, 1.1), view(1.15, 1.15, .5, 205, 9, 1.2, .85)), 2.2, lambda t: (D, LD)),
    (2, '3.3 NS|DESKEW PER POINT', 0, (view(1.15, 1.2, .5, 170, 10, 2.0, 1.5), view(1.15, 1.2, .5, 182, 7, 1.5, 1.1)), 1.6, lambda t: (D, LD)),
    (4, 'BARS', 0, (view(-2.5, 1.3, .8, -20, 12, 2.4, 1.9), view(-2.5, 1.3, .8, -2, 10, 2.0, 1.6)), 1.8, lambda t: (D, LD)),
    (1, '7X FASTER|THAN LIO-SAM DESKEW', 1, WIDE(-130, -112, 30, 4.6), .3, lambda t: (D, LD * 1.2)),
    (1, 'RANGE', 0, WIDE(-120, -112, 46), .3, lambda t: cut('range', t)),
    (1, 'ANGLE', 0, WIDE(-80, -88, 52), .3, lambda t: cut('angular', t)),
    (1, 'INVERT', 1, WIDE(-88, -96, 52), .3, lambda t: cut('invert', t)),
    (1, 'BOX', 0, WIDE(-60, -70, 30, 4.8), .5, lambda t: cut('box', t)),
    (1, 'HEIGHT', 0, WIDE(-110, -102, 14, 4.4), .7, lambda t: cut('height', t)),
    (1, 'FOOTPRINT', 0, (view(0, .1, .2, -95, 55, 3.4, 2.6), view(0, .1, .2, -85, 60, 2.8, 2.1)), .5, lambda t: cut('footprint', t)),
    (1, 'VOXEL', 1, (view(-1.2, 1.6, .5, -100, 22, 3.0, 2.2), view(-1.2, 1.7, .5, -92, 24, 2.4, 1.7)), .6, lambda t: (D + (NEAR - D) * ease(t * 2.5), LD * mix(1, .35, ease(t * 2.5)))),
    (1, 'LASERSCAN', 0, WIDE(-70, -84, 62, 5.0), .1, lambda t: (np.concatenate([D, np.repeat(SCAN, 60, 0) + np.random.default_rng(1).normal(0, .009, (len(SCAN) * 60, 3))]), np.r_[LD * .10, np.full(len(SCAN) * 60, .5)])),
    (1, 'CUDA', 0, (view(-.6, 1.4, .9, -96, 5, 5.5, 5.0), view(-.6, 1.9, 1.0, -96, 4, 1.4, 1.5)), 2.0, lambda t: (D, LD)),
    (1, 'TUNE IT LIVE', 0, (view(-.3, 1.5, .8, -120, 8, 1.7, 1.3), view(-.3, 1.5, .85, -100, 10, 1.5, 1.1)), 1.8, lambda t: cut(['range', 'box', 'height', 'invert'][min(3, int(t * 4))], 1)),
] + [(.5, d, i % 2, (view(-.85, 1.2, .5, -150 + 24 * i, 34, 6.0, 5.0), view(-.85, 1.2, .5, -132 + 24 * i, 33, 5.8, 4.8)), .3, lambda t: (D, LD * 1.1)) for i, d in enumerate(['HUMBLE', 'JAZZY', 'KILTED', 'LYRICAL', 'ROLLING'])] + [
    (1.5, 'ONE NODE', 1, (view(-.85, 1.2, .5, -98, 89.9, 30, 3.0), view(-.85, 1.2, .5, -90, 89.9, 30, 5.2)), 0, lambda t: (D, LD * 1.2)),
    (6, None, 0, None, 0, None)]
FR = [(s, i, round(n * BEAT)) for s, (n, *_) in enumerate(SHOTS) for i in range(round(n * BEAT))]
yy, xx = np.mgrid[0:H, 0:W]; VIG = 1 - .55 * (((xx / W - .5) * 1.25) ** 2 + ((yy / H - .5) * 1.1) ** 2) * 2

def film(p, w, c, dof):
    """Additive light, blurred by distance from the focus plane like a lens."""
    az, el = np.radians(c[3:5]); f = -np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]); rt = np.array([-np.sin(az), np.cos(az), 0])
    q = (p - c[:3] + f * np.exp(c[5])) @ np.stack([rt, np.cross(rt, f), f]).T; z = q[:, 2]; ok = (z > .15) & (w > 0); q, z, w = q[ok], z[ok], w[ok]
    k = np.exp(c[6]) * H / z; x, y = W / 2 + q[:, 0] * k, H / 2 - q[:, 1] * k; ok = (x >= 0) & (x < W - 1) & (y >= 0) & (y < H - 1); x, y, z, w = x[ok].astype(int), y[ok].astype(int), z[ok], w[ok]
    size = np.clip(3.2 * np.exp(c[5]) / z * (5.6 / 4) / max(1, np.exp(c[5]) / 5) * .62, .7, 2.4); soft = np.hypot(size, dof * 16 * abs(1 - np.exp(c[5]) / z)); img = np.zeros((H, W))
    for lo, hi, sig in ((0, 1.15, .75), (1.15, 1.8, 1.3), (1.8, 3, 2.2), (3, 6, 4.2), (6, 12, 8.5), (12, 1e9, 16)):
        m = (soft >= lo) & (soft < hi)
        if m.any(): img += gaussian_filter(np.bincount(y[m] * W + x[m], w[m] * 2 * np.pi * min(sig, 5) ** 2 * .9, W * H).reshape(H, W), sig, truncate=3)
    return img
@lru_cache(4)
def meter(s):                                   # one exposure per shot, read from its middle frame, so walls keep their scan lines
    _, _, _, cams, dof, pts = SHOTS[s]; img = film(*pts(0), mix(*cams, .5), dof); return np.percentile(img[img > .02 * img.max()], 93)
def develop(img, ref):
    v = 1 - np.exp(-3.0 * (img / ref) ** .85); small = gaussian_filter(v[::4, ::4], 10); return v + .30 * np.kron(small, np.ones((4, 4)))     # bloom

def middle(im, text, px, y, v):
    d = ImageDraw.Draw(im); f = font(px); gap = px * .16; wd = sum(d.textlength(ch, f) + gap for ch in text) - gap; x = (W - wd) / 2
    for ch in text: d.text((x, y), ch, v, f, anchor='lm'); x += d.textlength(ch, f) + gap
# ns per point, from https://polka-ros.github.io/performance.html: 85,248-point scan, one core, median of 3 runs
BENCH = [('POLKA', 3.3), ('POLKA 6-DOF', 4.4), ('GLIM', 6.4), ('RKO_LIO', 8.3), ('LIO-SAM', 22.8)]
def bars(im, i):
    d = ImageDraw.Draw(im); now = i / 20 * 22.8                             # every bar grows at the same speed and stops at its own time
    for j, (name, ns) in enumerate(BENCH):
        y = 230 + j * 138; v = min(ns, now); x = 560 + v * 45; ours = j < 2
        d.text((130, y), name, (255,) * 3, font(62), anchor='lm'); d.rectangle([560, y - 40, x, y + 40], fill=(255,) * 3 if ours else (105,) * 3)
        if ours and not (i >= 22 and (i - 22) % 14 < 7):                    # polka is hatched, and blinks solid at about 2 Hz once the race is over
            hatch = Image.fromarray((((xx[:81, :int(x) - 559] + yy[:81, :int(x) - 559]) % 26 < 11) * 255).astype('u1')); im.paste((0, 0, 0), (560, y - 40), hatch); d.rectangle([560, y - 40, x, y + 40], outline=(255,) * 3, width=4)
        d.text((x + 28, y), f'{v:.1f}', (255,) * 3, font(76), anchor='lm')
    middle(im, 'DESKEW. NS PER POINT. ONE CORE.', 30, 930, (190,) * 3)
def frame(n):
    s, i, N = FR[n]; _, word, inv, cams, dof, pts = SHOTS[s]; t = i / max(1, N - 1); rs = np.random.default_rng(n)
    if word is None:                            # end card: the logo, then nothing
        logo = Image.open('logo.png').convert('RGB').resize((780, 440), Image.LANCZOS); im = Image.new('RGB', (W, H)); im.paste(logo, ((W - 780) // 2 - 10, 270))
        middle(im, 'EVERY LIDAR ON YOUR ROBOT. ONE CLEAN CLOUD.', 26, 780, (225,) * 3); middle(im, 'GITHUB.COM/POLKA-ROS/POLKA', 20, 836, (130,) * 3)
        a = np.array(im, float) * min(1, i / 5) * np.clip((N - i) / 22, 0, 1)
    else:
        v = develop(film(*pts(t), mix(cams[0], cams[1], 1 - (1 - t) ** 1.7), dof), meter(s)); hit = np.exp(-i / 2.2)              # exposure kick and shake on every cut
        v = np.roll(v * (1 + .9 * hit), tuple((rs.normal(0, 9 * hit, 2)).astype(int)), (0, 1))
        a = (.93 - .9 * v.clip(0, 1) if inv else .02 + v.clip(0, 1) * .96) * VIG * 255
        shade = np.exp(-(((yy - H / 2) / 210) ** 2 + ((xx - W / 2) / (260 + 30 * min(len(word), 16))) ** 2))          # keeps the word readable
        a = a + (235 - a) * shade * .55 if inv else a * (1 - .66 * shade); im = Image.fromarray(np.repeat(a.clip(0, 255).astype('u1')[..., None], 3, 2)); ink = (8,) * 3 if inv else (255,) * 3
        if word == 'BARS': im = Image.fromarray((np.array(im) * .16).astype('u1')); bars(im, i)
        elif '|' in word: big, sub = word.split('|'); middle(im, big, 290, H / 2 - 40, ink); middle(im, sub, 46, H / 2 + 165, ink)
        else: middle(im, word, 62, H / 2, ink)
        if '|' not in word and word != 'BARS': middle(im, 'REAL LIDAR DATA. RENDERED FROM POLKA_NODE OUTPUT.', 15, 948, (70,) * 3 if inv else (165,) * 3)
        a = np.array(im, float)
    g = gaussian_filter(rs.normal(0, 1, (H // 2, W // 2)), .5); a = a + np.kron(g, np.ones((2, 2)))[..., None] * (9 if word else 3)
    Image.fromarray(a.clip(0, 255).astype('u1')).save(f'promo/{n:04d}.jpg', quality=93)

def track():
    sr = 48000; b = sr // 2; total = len(FR) / FPS; n = int(total * sr); t = np.arange(n) / sr; out = np.zeros(n); rs = np.random.default_rng(0)
    beats = np.cumsum([0] + [s[0] for s in SHOTS]); end = int(beats[-2] * b)
    def put(x, at, g=1.0): at = int(at); m = min(len(x), n - at); out[at:at + m] += g * x[:m]
    env = lambda d, k: np.exp(-np.arange(int(d * sr)) / sr * k); hp = lambda x: x - np.convolve(x, np.ones(24) / 24, 'same')
    e = env(.42, 9); kick = np.sin(2 * np.pi * np.cumsum(46 + 130 * env(.42, 38)) / sr) * e + .25 * hp(rs.normal(0, 1, len(e))) * env(.42, 160)
    hat = hp(rs.normal(0, 1, int(.07 * sr))) * env(.07, 70); boom = np.sin(2 * np.pi * np.cumsum(34 + 60 * env(2.6, 9)) / sr) * env(2.6, 1.7)
    hiss = hp(rs.normal(0, 1, int(1.1 * sr))) * env(1.1, 5); clap = hp(rs.normal(0, 1, int(.2 * sr))) * env(.2, 26)
    duck = np.ones(n)
    for k in range(4, int(beats[-2])): put(kick, k * b, .95); i = k * b; m = min(b, n - i); duck[i:i + m] = np.minimum(duck[i:i + m], np.clip(np.arange(m) / (b * .6), .12, 1))
    for k in range(8, int(beats[-2] * 4)):
        if k % 4 == 2 or k > 48: put(hat, k * b / 4, .30 if k % 4 == 2 else .13)
    for k in range(7, int(beats[-2]), 2): put(clap, k * b, .28)
    notes = [55, 55, 43.65, 49]; f = np.repeat([notes[(k // 4) % 4] for k in range(int(total * 2) + 2)], b)[:n]; ph = np.cumsum(f) / sr
    saw = sum(np.sin(2 * np.pi * ph * h * d) / h for h in range(1, 9) for d in (1, 1.004)); gate = .55 + .45 * (np.sin(2 * np.pi * t * 8 - np.pi / 2) > 0)
    rise = np.clip(t / 2, 0, 1) ** 2; bass = np.tanh(saw * .8) * duck * gate * rise; bass[end:] = 0; out += .20 * np.convolve(bass, np.ones(6) / 6, 'same')
    up = hp(rs.normal(0, 1, 2 * sr)) * np.linspace(0, 1, 2 * sr) ** 3; put(up, 0, .5); put(up[sr:], end - sr, .5)
    for s, at in zip(SHOTS, beats):
        if s[2] and s[0] >= 1: put(boom, at * b, .5); put(hiss, at * b, .22)
    put(boom, 0, .5); put(boom, end, 1.2); put(hiss, end, .35)
    tail = rs.normal(0, 1, int(1.6 * sr)) * env(1.6, 3.6); m = len(out) + len(tail); wet = np.fft.irfft(np.fft.rfft(out, m) * np.fft.rfft(tail, m), m)[:n]; out += .16 * wet / np.abs(wet).max() * np.abs(out).max()
    out = np.tanh(1.5 * out / np.percentile(np.abs(out), 99.7)); out *= .84 * np.clip((total - t) / .7, 0, 1)
    with wave.open('promo.wav', 'wb') as w: w.setparams((1, 2, sr, n, 'NONE', '')); w.writeframes((out * 32767).astype('<i2').tobytes())

if __name__ == '__main__':
    os.makedirs('promo', exist_ok=True); [os.remove(f'promo/{f}') for f in os.listdir('promo')]
    ids = range(len(FR))
    if sys.argv[1:] == ['key']: e = np.cumsum([round(s[0] * BEAT) for s in SHOTS]); ids = [int(x - round(s[0] * BEAT) * .3) for x, s in zip(e, SHOTS)]
    else: track()
    with Pool(10) as p: p.map(frame, ids, 4)
    print(len(FR), 'frames', len(FR) / FPS, 's')
