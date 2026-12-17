"""Pick one screenshot per robot and exercise and build report panels:
top row = RViz 3D view (cropped), bottom row = control GUI (cropped)."""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analysis as A  # noqa: E402
from models import rot_err  # noqa: E402

S = A.S
ROB = ['kr16', 'turret']   # UR-10 screenshots not captured
OUT = os.path.join(S, 'report', 'figures')
SHOTS = os.path.join(S, 'report', 'screenshots')
os.makedirs(SHOTS, exist_ok=True)
# RViz 3D viewport as fractions of the window (left, top, right, bottom)
VIEW = {'kr16': (0.200, 0.059, 0.848, 0.895), 'ur10': (0.200, 0.060, 0.848, 0.890),
        'turret': (0.220, 0.055, 0.995, 0.900)}
FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 30) \
    if os.path.exists('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf') else ImageFont.load_default()


def crop_rviz(robot, path):
    im = Image.open(path).convert('RGB')
    w, h = im.size
    l, t, r, b = VIEW[robot]
    return im.crop((int(l * w), int(t * h), int(r * w), int(b * h)))


def crop_gui(path):
    im = Image.open(path).convert('RGB')
    w, h = im.size
    if w > 2500:   # fixed GUI layout: content sits in the top-left of the window
        return im.crop((0, 0, int(0.645 * w), int(0.905 * h)))
    a = np.asarray(im).astype(int)
    bg = a[-5, -5]
    mask = np.abs(a - bg).sum(axis=2) > 30
    ys, xs = np.where(mask)
    return im.crop((max(xs.min() - 10, 0), max(ys.min() - 10, 0), xs.max() + 10, ys.max() + 10))


def shot_times(robot):
    _, events = A.load(robot)
    return {e.split()[1]: t for t, e in events if e.startswith('shot')}


def err_at(data, t):
    d = min(data, key=lambda d: abs(d['t'] - t))
    if 'pt' not in d:
        return None
    return np.linalg.norm(d['p'] - d['pt']), np.linalg.norm(rot_err(d['Rt'].T @ d['R']))


def pick(robot, ex, data, times):
    if ex == 1:
        return 'ex1_a'
    if ex == 2:
        return 'ex2_ang' if robot == 'turret' else 'ex2_lin'
    labels = sorted(k for k in times if k.startswith(f'ex{ex}_'))
    errs = {k: err_at(data, times[k]) for k in labels}
    use_rot = robot == 'ur10'          # UR-10 targets differ only in orientation
    val = {k: (e[1] if use_rot else e[0]) for k, e in errs.items() if e}
    if ex == 3:
        ok = [k for k in labels[4:] if val.get(k, 1) < (0.01 if use_rot else 1e-3)]
        return ok[0] if ok else labels[-1]
    # mid-motion frame: error between 20 % and 80 % of the largest error seen
    top = max(val.values())
    mid = [k for k in labels[4:] if 0.2 * top < val[k] < 0.8 * top]
    return mid[-1] if mid else labels[len(labels) // 2]


def label(im, text):
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, im.width, 46), fill=(255, 255, 255))
    d.text((12, 8), text, fill=(20, 40, 90), font=FONT)
    return im


def panel(ex, picks):
    W = 1100
    tops, bots = [], []
    for r in ROB:
        base = os.path.join(S, 'runs', r, picks[r])
        rv = crop_rviz(r, base + '_rviz.png')
        gu = crop_gui(base + '_gui.png')
        rv = rv.resize((W, int(rv.height * W / rv.width)))
        gu = gu.resize((W, int(gu.height * W / gu.width)))
        rv.save(os.path.join(SHOTS, f'ex{ex}_{r}_rviz.jpg'), quality=88)
        gu.save(os.path.join(SHOTS, f'ex{ex}_{r}_gui.jpg'), quality=88)
        tops.append(rv)
        bots.append(gu)
    th = min(t.height for t in tops)
    bh = max(b.height for b in bots)
    gap = 16
    canvas = Image.new('RGB', (len(ROB) * W + (len(ROB) - 1) * gap, 46 + th + gap + bh), 'white')
    for i, (t, b, r) in enumerate(zip(tops, bots, ROB)):
        x = i * (W + gap)
        hdr = Image.new('RGB', (W, 46), 'white')
        canvas.paste(label(hdr, A.NAMES[r]), (x, 0))
        canvas.paste(t.crop((0, (t.height - th) // 2, W, (t.height - th) // 2 + th)), (x, 46))
        canvas.paste(b, (x, 46 + th + gap))
    canvas.thumbnail((2400, 2400))
    canvas.save(os.path.join(OUT, f'ex{ex}_panel.jpg'), quality=85)


def main():
    chosen = {}
    for ex in range(1, 7):
        picks = {}
        for r in ROB:
            data, _ = A.load(r)
            picks[r] = pick(r, ex, data, shot_times(r))
        chosen[ex] = picks
        panel(ex, picks)
        print(ex, picks)
    # gain comparison frame for Ex6 (lambda = 5) on the KR16
    import json
    json.dump(chosen, open(os.path.join(S, 'report', 'chosen_shots.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
