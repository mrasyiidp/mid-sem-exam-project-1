"""Geometri kamera <-> bodi robot (fungsi murni, mudah diuji)."""
import math


def focal(W, hfov):
    return (W / 2.0) / math.tan(hfov / 2.0)


def pixel_to_base(u, v, W, H, hfov, cam_x, cam_h, pitch, z_obj):
    """Piksel (u,v) -> titik di lantai/ketinggian z_obj, dalam frame base (x maju, y kiri)."""
    f = focal(W, hfov)
    dy = -(u - W / 2.0) / f
    dz = -(v - H / 2.0) / f
    c, s = math.cos(pitch), math.sin(pitch)
    bx = c + s * dz
    bz = -s + c * dz
    if bz > -1e-4:
        return None
    t = (z_obj - cam_h) / bz
    return cam_x + t * bx, t * dy


def base_to_pixel(x, y, z, W, H, hfov, cam_x, cam_h, pitch):
    f = focal(W, hfov)
    px, py, pz = x - cam_x, y, z - cam_h
    c, s = math.cos(pitch), math.sin(pitch)
    xc = px * c - pz * s
    zc = px * s + pz * c
    if xc <= 1e-3:
        return None
    return W / 2.0 - f * py / xc, H / 2.0 - f * zc / xc
