#!/usr/bin/env python3
"""Uji logika navigasi TANPA Gazebo/ROS: robot diferensial + kamera sintetis + drift odometri.
Jalankan:  python3 sim_check.py            (dari folder tools, atau dari mana saja)
Opsi:      python3 sim_check.py --scale 1.05 --jitter 0.03 --seed 3
"""
import argparse
import math
import pathlib
import random
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / 'pj1_control'))
from pj1_control import field_layout as L                                  # noqa: E402
from pj1_control.geometry import base_to_pixel, pixel_to_base               # noqa: E402
from pj1_control.nav_core import NavCore, to_odom_frame                     # noqa: E402

W, H, HFOV, CAM_X, CAM_H, PITCH = 640, 480, 1.2217, 0.09, 0.102, 0.26
BODY = (-0.0775, 0.106, -0.064, 0.064)
WHEEL = (-0.085, -0.017, -0.0885, 0.0885)


def rect_dist(px, py, x0, x1, y0, y1):
    return math.hypot(px - min(max(px, x0), x1), py - min(max(py, y0), y1))


def footprint_pts(x, y, yaw):
    pts = []
    for x0, x1, y0, y1 in (BODY, WHEEL):
        for a in [x0 + (x1 - x0) * i / 4 for i in range(5)]:
            for b in [y0 + (y1 - y0) * j / 4 for j in range(5)]:
                if a in (x0, x1) or b in (y0, y1):
                    pts.append((x + a * math.cos(yaw) - b * math.sin(yaw), y + a * math.sin(yaw) + b * math.cos(yaw)))
    return pts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scale', type=float, default=1.05)     # odometri melebih-lebihkan jarak 5%
    ap.add_argument('--jitter', type=float, default=0.03)    # penempatan bola/kotak meleset +-3 cm
    ap.add_argument('--noise', type=float, default=1.0)      # derau piksel
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    rnd = random.Random(a.seed)

    reds, greens = L.balls()
    jit = lambda p: (p[0] + rnd.uniform(-a.jitter, a.jitter), p[1] + rnd.uniform(-a.jitter, a.jitter))
    reds_t, greens_t = [jit(p) for p in reds], [jit(p) for p in greens]
    box_b, box_g = jit(L.BOX_BLUE), jit(L.BOX_GREEN)
    pad_c, pad_h = L.START_PAD, (L.START_PAD_SIZE[0] / 2, L.START_PAD_SIZE[1] / 2)

    wps = [to_odom_frame(p) for p in L.WAYPOINTS + [(L.START[0], L.START[1])]]
    core = NavCore(wps, (to_odom_frame(L.BOX_BLUE), to_odom_frame(L.BOX_GREEN)))

    sx, sy, syaw = L.START
    xt, yt, yawt = sx, sy, syaw                    # pose NYATA (lapangan)
    xo = yo = yawo = 0.0                           # pose odometri
    v = w = 0.0
    dt, t = 0.05, 0.0
    min_ball = min_wall = min_box = 9.0
    where = {}
    cap_info = {}
    passed_phase = {}
    stuck = False
    ball_at = None
    pad_seen = 0

    def vis(px, py, z):
        dx, dy = px - xt, py - yt
        bx, by = dx * math.cos(yawt) + dy * math.sin(yawt), -dx * math.sin(yawt) + dy * math.cos(yawt)
        pix = base_to_pixel(bx, by, z, W, H, HFOV, CAM_X, CAM_H, PITCH)
        if not pix or not (8 < pix[0] < W - 8 and 8 < pix[1] < H - 8):
            return None
        return pixel_to_base(pix[0] + rnd.gauss(0, a.noise), pix[1] + rnd.gauss(0, a.noise), W, H, HFOV, CAM_X, CAM_H, PITCH, z)

    while not core.f.done and t < 240:
        ph = core.phase
        passed_phase.setdefault(ph, round(t, 1))
        dets = []
        if ph == 'balls':
            for cls, lst in ((0, reds_t), (1, greens_t)):
                for p in lst:
                    r = vis(p[0], p[1], 0.02)
                    if r:
                        dets.append((cls, r[0], r[1], 0))
        elif ph == 'capture':
            hx, hy = L.BOX_SIZE[0] / 2, L.BOX_SIZE[1] / 2
            for cls, p in ((3, box_b), (2, box_g)):
                us, vs = [], []
                for sx_ in (-1, 1):
                    for sy_ in (-1, 1):
                        dx, dy = p[0] + sx_ * hx - xt, p[1] + sy_ * hy - yt
                        bx, by = dx * math.cos(yawt) + dy * math.sin(yawt), -dx * math.sin(yawt) + dy * math.cos(yawt)
                        pix = base_to_pixel(bx, by, 0.002, W, H, HFOV, CAM_X, CAM_H, PITCH)
                        if pix:
                            us.append(pix[0]); vs.append(pix[1])
                if len(us) < 4 or max(us) < 4 or min(us) > W - 4 or max(vs) < 4 or min(vs) > H - 4:
                    continue
                cut = min(us) < 2 or max(us) > W - 2
                u_c = (max(min(us), 0) + min(max(us), W)) / 2.0
                v_c = (max(min(vs), 0) + min(max(vs), H)) / 2.0
                r = pixel_to_base(u_c + rnd.gauss(0, a.noise), v_c + rnd.gauss(0, a.noise), W, H, HFOV, CAM_X, CAM_H, PITCH, 0.002)
                if r:
                    dets.append((cls, r[0], r[1], 1.0 if cut else 0.0))
            # kotak biru area START ikut terlihat kamera -> harus ditolak (vision menyaring lewat /capture/targets)
            tg = core.box_targets((xo, yo, yawo))
            keep = []
            for d_ in dets:
                tx, ty = (tg[2], tg[3]) if d_[0] == 2 else (tg[0], tg[1])
                if math.hypot(d_[1] - tx, d_[2] - ty) < 0.45:
                    keep.append(d_)
            dets = keep
            pr = vis(pad_c[0], pad_c[1], 0.002)
            if pr:
                pad_seen += 1
        elif ph == 'finish':
            h = (math.cos(yawt), math.sin(yawt))
            tex = []
            for ax_, c_, hh, nrm in ((0, pad_c[0], pad_h[0], (1, 0)), (1, pad_c[1], pad_h[1], (0, 1))):
                o = (xt, yt)[ax_]
                hd = h[ax_]
                if abs(hd) > 1e-6:
                    for sgn in (-1, 1):
                        tt = (c_ + sgn * hh - o) / hd
                        if tt > 0:
                            tex.append((tt, ax_, sgn))
            inside = [e for e in tex if abs((xt, yt)[1 - e[1]] + e[0] * h[1 - e[1]] - (pad_c[1 - e[1]])) <= pad_h[1 - e[1]]]
            if inside:
                tt, ax_, sgn = max(inside, key=lambda e: e[0]) if rect_dist(xt, yt, pad_c[0] - pad_h[0], pad_c[0] + pad_h[0], pad_c[1] - pad_h[1], pad_c[1] + pad_h[1]) == 0 else max(inside, key=lambda e: e[0])
                m = [pad_c[0], pad_c[1]]
                m[ax_] += sgn * pad_h[ax_]
                dx, dy = m[0] - xt, m[1] - yt
                xf, yl = dx * math.cos(yawt) + dy * math.sin(yawt), -dx * math.sin(yawt) + dy * math.cos(yawt)
                if xf >= CAM_X + 0.108 and abs(yl) < 0.25:
                    dets.append((4, xf + rnd.gauss(0, 0.005), yl + rnd.gauss(0, 0.01), 0))
        core.observe((xo, yo, yawo), dets, t)
        for name in core.requests:
            cap_info[name] = (round(t, 1), core.f.idx, (round(xt, 2), round(yt, 2)))
        core.requests.clear()
        vc, wc = core.command((xo, yo, yawo), w, t)
        v += (vc - v) * dt / 0.2
        w += (wc - w) * dt / 0.2
        dx_ = v * dt
        dyaw = w * dt
        xt += dx_ * math.cos(yawt + dyaw / 2)
        yt += dx_ * math.sin(yawt + dyaw / 2)
        yawt += dyaw
        yawo = (yawt - syaw) + rnd.gauss(0, 0.005)
        xo += a.scale * dx_ * math.cos(yawo)
        yo += a.scale * dx_ * math.sin(yawo)
        t += dt

        pts = footprint_pts(xt, yt, yawt)
        for bx_, by_ in reds_t + greens_t:
            for px, py in pts:
                dd = math.hypot(px - bx_, py - by_) - L.BALL_R
                if dd < min_ball:
                    min_ball, ball_at = dd, (round(xt, 2), round(yt, 2), core.f.idx, round(t, 1))
        for px, py in pts:
            min_wall = min(min_wall, L.FIELD / 2 - max(abs(px), abs(py)))
            for bc in (box_b, box_g):
                pass
        # jarak bodi ke tepi kotak capture (kotak datar: bukan penghalang, hanya ukur 'melintas di tengah')
        for bc in (box_b, box_g):
            hx, hy = L.BOX_SIZE[0] / 2, L.BOX_SIZE[1] / 2
            d = min(rect_dist(px, py, bc[0] - hx, bc[0] + hx, bc[1] - hy, bc[1] + hy) for px, py in pts)
            min_box = min(min_box, d)

    ok = core.f.done
    inside_pad = (abs(xt - pad_c[0]) <= pad_h[0] and abs(yt - pad_c[1]) <= pad_h[1])
    print(f'[scale={a.scale} jitter={a.jitter} seed={a.seed}]')
    print('  selesai:', ok, f'| waktu {t:.0f} s | fase mulai:', passed_phase)
    print(f'  pusat robot akhir ({xt:.3f},{yt:.3f}) | pusat area biru ({pad_c[0]:.3f},{pad_c[1]:.3f}) | di dalam area biru: {inside_pad}')
    fx_, fy_ = to_field(xo, yo)
    print(f'  posisi akhir menurut odometri ({fx_:.3f},{fy_:.3f}) vs nyata ({xt:.3f},{yt:.3f}) -> selisih {math.hypot(fx_ - xt, fy_ - yt):.3f} m')
    print('  titik terdekat ke bola (x,y,idx,t):', ball_at)
    print(f'  celah min bodi->permukaan bola: {min_ball:.3f} m | jarak min ke dinding {min_wall:.3f} m | jarak min bodi->kotak capture {min_box:.3f} m')
    print('  capture (waktu, idx, posisi nyata):', cap_info, '| frame area start terlihat saat fase capture:', pad_seen)
    return ok and inside_pad and min_ball > 0.02 and len(cap_info) == 2


def to_field(xo, yo):
    sx, sy, syaw = L.START
    return sx + xo * math.cos(syaw) - yo * math.sin(syaw), sy + xo * math.sin(syaw) + yo * math.cos(syaw)


if __name__ == '__main__':
    sys.exit(0 if main() else 1)
