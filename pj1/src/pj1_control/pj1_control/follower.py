"""Pengikut jalur murni (tanpa ROS): carrot/pure-pursuit + peredam laju yaw dari gyro IMU.
Daftar waypoint (self.wps) boleh diubah dari luar (koreksi kamera) - dibaca ulang tiap siklus."""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PathFollower:
    def __init__(self, waypoints, v_max=0.18, w_max=1.2, k_heading=1.8, lookahead=0.15,
                 k_gyro=0.3, tol=0.07, tol_last=0.04):
        self.wps = waypoints            # list yang sama (tidak disalin)
        self.v_max, self.w_max = v_max, w_max
        self.k_h, self.lookahead, self.k_gyro = k_heading, lookahead, k_gyro
        self.tol, self.tol_last = tol, tol_last
        self.idx = 0
        self.seg_start = (0.0, 0.0)
        self.done = False

    def command(self, x, y, yaw, gyro_z=0.0):
        if self.done:
            return 0.0, 0.0
        t = L = 0.0
        ax = ay = ux = uy = 0.0
        for _ in range(len(self.wps) + 1):
            wx, wy = self.wps[self.idx]
            ax, ay = self.seg_start
            L = math.hypot(wx - ax, wy - ay)
            last = self.idx == len(self.wps) - 1
            dist = math.hypot(wx - x, wy - y)
            if L < 1e-6:
                if last:
                    self.done = True
                    return 0.0, 0.0
                self.seg_start = (wx, wy)
                self.idx += 1
                continue
            ux, uy = (wx - ax) / L, (wy - ay) / L
            t = (x - ax) * ux + (y - ay) * uy
            if last:
                if dist < self.tol_last or t > L + 0.02:
                    self.done = True
                    return 0.0, 0.0
                break
            if dist < self.tol or t > L - 0.04:
                self.seg_start = (wx, wy)
                self.idx += 1
                continue
            break

        tc = min(max(t, 0.0) + self.lookahead, L)
        cx, cy = ax + ux * tc, ay + uy * tc
        herr = wrap(math.atan2(cy - y, cx - x) - yaw)
        if abs(herr) > 0.9:                       # putar di tempat
            v, w = 0.0, clamp(1.5 * herr, -0.8, 0.8)
        else:
            v = self.v_max * max(0.3, 1.0 - abs(herr) / 1.2)
            w = self.k_h * herr
        w = w + self.k_gyro * (w - gyro_z)         # umpan balik laju yaw dari gyro IMU
        w = clamp(w, -self.w_max, self.w_max)
        v *= (1.0 - 0.5 * min(abs(w) / self.w_max, 1.0))
        return v, w
