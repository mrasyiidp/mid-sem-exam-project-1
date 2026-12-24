"""Tata letak lapangan 3x3 m (satu-satunya sumber data: dipakai world generator, navigator, dan sim_check).

Koordinat lapangan: pusat = (0,0), x ke kanan, y ke atas (sama dengan world Gazebo).
Bentuk lintasan diambil dari gambar tugas lalu diskala 0.6 (5 m -> 3 m). Ukuran benda tidak diskala.
Lintasan berlawanan arah jarum jam: start (kanan bawah) -> naik -> atas ke kiri -> turun di kiri ->
bawah ke kanan (lewat TENGAH antara kotak biru & hijau, tanpa berhenti) -> kembali ke area biru start.
Aturan bola: MERAH di kiri robot, HIJAU di kanan robot.
"""
import math

S = 0.6
GAP_HALF = 0.20          # setengah jarak merah-hijau (celah 0.40 m)
BALL_R = 0.02
FIELD = 3.0


def _s(p):
    return (round(p[0] * S, 3), round(p[1] * S, 3))


START = (round(1.73 * S, 3), round(-2.09 * S, 3), 1.5708)

LEAD = 0.12     # titik masuk/keluar lurus sepanjang 0.12 m di tiap gerbang bola/capture


def _P(x, y):             # titik dari gambar 5x5 m -> diskala
    return _s((x, y))


def _Q(x, y):             # titik yang sudah dalam meter lapangan 3x3
    return (x, y)


UP, DOWN, LEFTW = (0.0, 1.0), (0.0, -1.0), (-1.0, 0.0)
_KEY = [   # (titik, tag, arah lewat gerbang)
    (_P(1.80, -1.46), None, None),
    (_P(1.72, -0.87), 'gate', UP), (_P(1.55, -0.33), 'gate', UP), (_P(1.77, 0.15), 'gate', UP),
    (_P(1.88, 0.51), None, None), (_P(1.77, 0.92), None, None), (_P(1.19, 1.30), None, None),
    (_P(0.53, 1.35), 'gate', LEFTW), (_P(-0.39, 1.35), 'gate', LEFTW),
    (_P(-0.92, 1.28), None, None), (_P(-1.46, 1.05), None, None),
    (_P(-1.73, 0.54), 'gate', DOWN), (_P(-1.97, 0.01), 'gate', DOWN), (_P(-2.01, -0.49), 'gate', DOWN),
    (_P(-2.00, -0.98), None, None), (_P(-1.89, -1.39), None, None), (_P(-1.59, -1.70), None, None),
    (_Q(-0.72, -1.03), 'cap_start', None), (_Q(-0.38, -1.04), None, None),
    (_Q(-0.02, -1.07), 'cap', None), (_Q(0.38, -1.14), None, None),
    (_Q(0.70, -1.20), 'finish_start', None),
]


def _unit(a, b):
    n = math.hypot(b[0] - a[0], b[1] - a[1])
    return ((b[0] - a[0]) / n, (b[1] - a[1]) / n)


WAYPOINTS, GATE_IDX, GATE_DIR = [], [], {}
CAP_IDX = CAP_START = FINISH_START = BALLS_END = None
for _i, (_p, _tag, _dir) in enumerate(_KEY):
    if _tag in ('gate', 'cap'):
        if _tag == 'cap':
            _dir = _unit(_KEY[_i - 1][0], _KEY[_i + 1][0])
        WAYPOINTS.append((round(_p[0] - _dir[0] * LEAD, 3), round(_p[1] - _dir[1] * LEAD, 3)))
        WAYPOINTS.append(_p)
        _idx = len(WAYPOINTS) - 1
        GATE_DIR[_idx] = _dir
        if _tag == 'gate':
            GATE_IDX.append(_idx)
            BALLS_END = _idx + 1
        else:
            CAP_IDX = _idx
        WAYPOINTS.append((round(_p[0] + _dir[0] * LEAD, 3), round(_p[1] + _dir[1] * LEAD, 3)))
    else:
        WAYPOINTS.append(_p)
        if _tag == 'cap_start':
            CAP_START = len(WAYPOINTS) - 1
        if _tag == 'finish_start':
            FINISH_START = len(WAYPOINTS) - 1
# start (titik terakhir) ditambahkan otomatis oleh navigator / sim_check

TOP_X = [round(x * S, 3) for x in (-0.39, -0.06, 0.25, 0.53)]
TOP_Y_MID = round(1.35 * S, 3)
RIGHT_PAIRS = [_s(p) for p in ((1.72, -0.87), (1.55, -0.33), (1.77, 0.15))]
LEFT_PAIRS = [_s(p) for p in ((-1.73, 0.54), (-1.97, 0.01), (-2.01, -0.49))]

CAP_LAT = 0.27      # jarak lateral pusat kotak ke jalur (biru di kiri/dalam, hijau di kanan/luar)
CAP_ALONG = 0.10    # biru 0.10 m SEBELUM pusat gerbang, hijau 0.10 m SESUDAH -> hijau lebih jauh 0.20 m
CAP_TRIGGER = 0.80  # foto diambil saat kotak masih utuh di dalam gambar (<= 0.80 m di depan bodi)
BOX_SIZE = (0.24, 0.16)
START_PAD = (START[0], START[1])
START_PAD_SIZE = (0.30, 0.33)    # (x, y)


def _capture_boxes():
    p18 = WAYPOINTS[CAP_IDX]
    d = GATE_DIR[CAP_IDX]
    left = (-d[1], d[0])
    blue = (p18[0] + CAP_LAT * left[0] - CAP_ALONG * d[0], p18[1] + CAP_LAT * left[1] - CAP_ALONG * d[1])
    green = (p18[0] - CAP_LAT * left[0] + CAP_ALONG * d[0], p18[1] - CAP_LAT * left[1] + CAP_ALONG * d[1])
    return (round(blue[0], 3), round(blue[1], 3)), (round(green[0], 3), round(green[1], 3))


BOX_BLUE, BOX_GREEN = _capture_boxes()


def phase_for_index(idx):
    """Fase berdasarkan indeks waypoint tujuan. Kamera hanya memproses warna sesuai fase."""
    if idx <= BALLS_END:
        return 'balls'       # 3 section bola (S-kanan, barisan atas, kiri): hanya bola merah/hijau
    if idx < CAP_START:
        return 'transit'     # tikungan tajam kiri-bawah: tidak ada deteksi
    if idx < FINISH_START:
        return 'capture'     # hanya kotak biru & hijau (capture tanpa berhenti)
    return 'finish'          # hanya area biru start (validasi berhenti)


def balls():
    reds, greens = [], []
    for x in TOP_X:
        reds.append((x, TOP_Y_MID - GAP_HALF))
        greens.append((x, TOP_Y_MID + GAP_HALF))
    for mx, my in RIGHT_PAIRS:
        reds.append((mx - GAP_HALF, my))
        greens.append((mx + GAP_HALF, my))
    for mx, my in LEFT_PAIRS:
        reds.append((mx + GAP_HALF, my))
        greens.append((mx - GAP_HALF, my))
    return reds, greens
