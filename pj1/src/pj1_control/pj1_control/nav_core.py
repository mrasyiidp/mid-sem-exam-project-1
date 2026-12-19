"""Inti navigasi (tanpa ROS): peta landmark bola/kotak dari kamera + koreksi waypoint + capture + finish.

Prinsip: kamera TIDAK menyetir langsung. Kamera hanya (1) mengukur posisi bola/kotak, (2) disimpan sebagai
landmark di frame odometri, (3) menggeser waypoint gerbang (maks 0.18 m) ke tengah pasangan bola. Robot
tetap mengikuti jalur (sama dengan /plan di RViz), jadi tidak 'bingung' bila satu bola tidak terlihat atau
ada bola jauh di sisi lain. Landmark tetap diingat walau bola sudah keluar dari bidang pandang kamera.
"""
import math

from pj1_control.field_layout import (BOX_BLUE, BOX_GREEN, CAP_IDX, CAP_LAT, CAP_TRIGGER, GAP_HALF,
                                      GATE_DIR, GATE_IDX, START, START_PAD_SIZE, phase_for_index)
from pj1_control.follower import PathFollower

RED, GREEN, BOX_G, BOX_B, PAD = 0, 1, 2, 3, 4


def _norm(a, b):
    n = math.hypot(a, b)
    return (a / n, b / n) if n > 1e-9 else (1.0, 0.0)


def to_odom_frame(p):
    """Titik lapangan -> frame odom (origin di start, sumbu x = arah hadap awal)."""
    sx, sy, syaw = START
    c, s = math.cos(syaw), math.sin(syaw)
    dx, dy = p[0] - sx, p[1] - sy
    return (dx * c + dy * s, -dx * s + dy * c)


def dir_to_odom(d):
    syaw = START[2]
    c, s = math.cos(syaw), math.sin(syaw)
    return (d[0] * c + d[1] * s, -d[0] * s + d[1] * c)


class LandmarkMap:
    def __init__(self, radius=0.07, cap=30.0):
        self.r, self.cap, self.items = radius, cap, []

    def add(self, x, y, w):
        best, bd = None, self.r
        for it in self.items:
            d = math.hypot(it[0] - x, it[1] - y)
            if d < bd:
                best, bd = it, d
        if best is None:
            self.items.append([x, y, w, 1])
            return
        tot = best[2] + w
        best[0] = (best[0] * best[2] + x * w) / tot
        best[1] = (best[1] * best[2] + y * w) / tot
        best[2] = min(tot, self.cap)
        best[3] += 1


class NavCore:
    def __init__(self, nominal_odom, boxes_odom, gate_idx=GATE_IDX, cap_idx=CAP_IDX, **follower_kw):
        self.nom = [tuple(p) for p in nominal_odom]
        self.eff = [tuple(p) for p in nominal_odom]
        self.f = PathFollower(self.eff, **follower_kw)
        self.gate_idx, self.cap_idx = list(gate_idx), cap_idx
        self.keys = set(self.gate_idx) | {cap_idx}
        self.off = {k: (0.0, 0.0) for k in self.keys}
        self.observed = set()
        self.box_nom = {'biru': boxes_odom[0], 'hijau': boxes_odom[1]}
        n = len(self.nom)
        self.dirs = []
        for j in range(n):
            a = self.nom[j - 1] if j > 0 else (0.0, 0.0)
            b = self.nom[j + 1] if j < n - 1 else self.nom[j]
            self.dirs.append(dir_to_odom(GATE_DIR[j]) if j in GATE_DIR else _norm(b[0] - a[0], b[1] - a[1]))
        self.red, self.green = LandmarkMap(), LandmarkMap()
        self.box_b, self.box_g = LandmarkMap(0.10), LandmarkMap(0.10)
        self.pad_stop = None
        self.sight = {n: {'n': 0, 't': -9.0, 'bx': 9.0, 'cut': False} for n in ('biru', 'hijau')}
        self.captured = set()
        self.requests = []
        self.last_balls = []
        self.ball_speed = 0.75

    @property
    def phase(self):
        return phase_for_index(self.f.idx)

    # ------------------------------------------------------------------ util
    def _carry_at_cap(self):
        return self.off[self.cap_idx]

    def _clamp(self, v, r):
        n = math.hypot(*v)
        return v if n <= r else (v[0] * r / n, v[1] * r / n)

    # ------------------------------------------------------------------ observe
    def _expected_box(self, name):
        o = self.off[self.cap_idx]
        return self.box_nom[name][0] + o[0], self.box_nom[name][1] + o[1]

    def box_targets(self, pose):
        """Posisi kotak biru & hijau yang DIHARAPKAN, di frame bodi: [bx_biru, by_biru, bx_hijau, by_hijau]."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for name in ('biru', 'hijau'):
            ex, ey = self._expected_box(name)
            dx, dy = ex - x, ey - y
            out += [dx * c + dy * s, -dx * s + dy * c]
        return out

    def observe(self, pose, dets, now):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        phase = self.phase
        self.last_balls = []
        for cls, bx, by, extra in dets:
            ox, oy = x + bx * c - by * s, y + bx * s + by * c
            w = 1.0 / (0.1 + max(bx, 0.0)) ** 2
            if phase == 'balls' and cls in (RED, GREEN):
                self.last_balls.append((bx, by, now))
                if 0.15 <= bx <= 0.9 and abs(by) < 0.7:
                    (self.red if cls == RED else self.green).add(ox, oy, w)
            elif phase == 'capture' and cls in (BOX_B, BOX_G):
                name = 'biru' if cls == BOX_B else 'hijau'
                ex, ey = self._expected_box(name)
                if math.hypot(ox - ex, oy - ey) < 0.40 and 0.0 <= bx <= 1.3:
                    cut = extra > 0.5                     # kotak terpotong tepi gambar
                    sg = self.sight[name]
                    sg['n'] = sg['n'] + 1 if now - sg['t'] < 0.4 else 1
                    sg['t'], sg['bx'], sg['cut'] = now, bx, cut
                    if not cut and 0.15 <= bx <= 1.0:
                        (self.box_b if cls == BOX_B else self.box_g).add(ox, oy, w)
            elif phase == 'finish' and cls == PAD:
                self._pad(x, y, yaw, bx, by)
        self._update_gates()
        self._update_capture(x, y, yaw, now)
        self._refresh()

    # ------------------------------------------------------------------ gerbang bola
    def _update_gates(self):
        if self.phase != 'balls':
            return
        idx = self.f.idx
        for g in self.gate_idx:
            if g < idx or g > idx + 4:
                continue
            R = (self.nom[g][0] + self.off[g][0], self.nom[g][1] + self.off[g][1])
            d = self.dirs[g]
            n = (-d[1], d[0])

            def coords(it):
                rx, ry = it[0] - R[0], it[1] - R[1]
                return rx * d[0] + ry * d[1], rx * n[0] + ry * n[1]

            reds = [(it,) + coords(it) for it in self.red.items if it[3] >= 2]
            greens = [(it,) + coords(it) for it in self.green.items if it[3] >= 2]
            reds = [r for r in reds if abs(r[1]) <= 0.13 and 0.04 <= r[2] <= 0.42]
            greens = [q for q in greens if abs(q[1]) <= 0.13 and -0.42 <= q[2] <= -0.04]
            best, bs = None, 1e9
            for r in reds:
                for q in greens:
                    sep = r[2] - q[2]
                    if abs(sep - 2 * GAP_HALF) > 0.12 or abs(r[1] - q[1]) > 0.10:
                        continue
                    sc = abs(sep - 2 * GAP_HALF) + abs(r[1] - q[1])
                    if sc < bs:
                        best, bs = (r, q), sc
            if best:
                r, q = best
                center = ((r[0][0] + q[0][0]) / 2.0, (r[0][1] + q[0][1]) / 2.0)
                tgt = self._clamp((center[0] - self.nom[g][0], center[1] - self.nom[g][1]), 0.18)
                k = 0.5
            elif reds or greens:                   # hanya satu sisi terlihat -> koreksi lateral saja
                if reds:
                    r = max(reds, key=lambda t: t[0][3])
                    lat = r[2] - GAP_HALF
                else:
                    q = max(greens, key=lambda t: t[0][3])
                    lat = q[2] + GAP_HALF
                center = (R[0] + n[0] * lat, R[1] + n[1] * lat)
                tgt = self._clamp((center[0] - self.nom[g][0], center[1] - self.nom[g][1]), 0.18)
                k = 0.25
            else:
                continue
            o = self.off[g]
            self.off[g] = (o[0] + k * (tgt[0] - o[0]), o[1] + k * (tgt[1] - o[1]))
            self.observed.add(g)

    # ------------------------------------------------------------------ capture
    def _update_capture(self, x, y, yaw, now):
        if self.phase != 'capture':
            return
        cap = self.cap_idx
        d = self.dirs[cap]
        n = (-d[1], d[0])
        ob = self.off[cap]
        R = (self.nom[cap][0] + ob[0], self.nom[cap][1] + ob[1])
        bl = [it for it in self.box_b.items if it[3] >= 2]
        gr = [it for it in self.box_g.items if it[3] >= 2]
        if self.f.idx <= cap and (bl or gr):
            if bl and gr:
                b = max(bl, key=lambda t: t[3])
                g = max(gr, key=lambda t: t[3])
                center = ((b[0] + g[0]) / 2.0, (b[1] + g[1]) / 2.0)
                k = 0.5
            else:
                if bl:
                    b = max(bl, key=lambda t: t[3])
                    lat = (b[0] - R[0]) * n[0] + (b[1] - R[1]) * n[1] - CAP_LAT
                else:
                    g = max(gr, key=lambda t: t[3])
                    lat = (g[0] - R[0]) * n[0] + (g[1] - R[1]) * n[1] + CAP_LAT
                center = (R[0] + n[0] * lat, R[1] + n[1] * lat)
                k = 0.25
            tgt = self._clamp((center[0] - self.nom[cap][0], center[1] - self.nom[cap][1]), 0.15)
            self.off[cap] = (ob[0] + k * (tgt[0] - ob[0]), ob[1] + k * (tgt[1] - ob[1]))
            self.observed.add(cap)
        for name in ('biru', 'hijau'):             # foto: kotak masih utuh (0.55-0.80 m) atau, jika terpotong, saat <0.55 m
            if name in self.captured:
                continue
            sg = self.sight[name]
            if sg['n'] >= 3 and now - sg['t'] < 0.4:
                if (not sg['cut'] and 0.55 <= sg['bx'] <= CAP_TRIGGER) or sg['bx'] < 0.55:
                    self.captured.add(name)
                    self.requests.append(name)

    # ------------------------------------------------------------------ finish di area biru
    def _pad(self, x, y, yaw, xf, yl):
        if not (0.19 <= xf <= 0.8):
            return
        half = START_PAD_SIZE[0] / 2.0
        uh = (math.cos(yaw), math.sin(yaw))
        lf = (-math.sin(yaw), math.cos(yaw))
        lat = max(-0.10, min(0.10, 0.5 * yl))
        stop = (x + (xf - half) * uh[0] + lat * lf[0], y + (xf - half) * uh[1] + lat * lf[1])
        end_nom = self.nom[-1]
        carry = self.off[self.cap_idx]
        ref = (end_nom[0] + carry[0], end_nom[1] + carry[1])
        dv = self._clamp((stop[0] - ref[0], stop[1] - ref[1]), 0.30)
        stop = (ref[0] + dv[0], ref[1] + dv[1])
        if self.pad_stop is None:
            self.pad_stop = stop
        else:
            self.pad_stop = (self.pad_stop[0] + 0.4 * (stop[0] - self.pad_stop[0]),
                             self.pad_stop[1] + 0.4 * (stop[1] - self.pad_stop[1]))

    # ------------------------------------------------------------------ terapkan koreksi ke waypoint
    def _refresh(self):
        carry = (0.0, 0.0)
        for k in sorted(self.keys):                # offset gerbang yang belum teramati = ikut offset gerbang sebelumnya
            if k not in self.observed:
                self.off[k] = carry
            carry = self.off[k]
        n = len(self.nom)
        last = (0.0, 0.0)
        for j in range(n):
            if j in self.keys:
                o = last = self.off[j]
            elif j + 1 in self.keys:               # titik masuk lurus ikut gerbang berikutnya
                o = self.off[j + 1]
            else:                                  # titik keluar & titik biasa ikut gerbang terakhir
                o = last
            e = (self.nom[j][0] + o[0], self.nom[j][1] + o[1])
            if j == n - 1 and self.pad_stop is not None:
                e = self.pad_stop
            if j >= self.f.idx:
                self.eff[j] = e

    # ------------------------------------------------------------------ perintah gerak
    def command(self, pose, gyro_z, now):
        x, y, yaw = pose
        v, w = self.f.command(x, y, yaw, gyro_z)
        if self.phase == 'balls':
            v *= self.ball_speed                    # pelan di section bola agar lebih presisi
        if not self.f.done:
            for bx, by, t in self.last_balls:       # pengaman: bola tepat di depan bodi
                if now - t < 0.3 and 0.0 < bx < 0.22 and abs(by) < 0.11:
                    w += -0.5 * (1.0 if by >= 0 else -1.0)
                    v *= 0.5
                    break
        return v, w
