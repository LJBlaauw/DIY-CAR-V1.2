"""Analyse van randscan-logs: alfa uit het afstandsprofiel, midden uit de randen.

PC-script (geen MicroPython). Gebruik:
    python3 tests/analyse_randscan.py randscan_2026-11-29.csv [label ...]
Log ophalen van de Pico: mpremote cp :/randscan.csv .
"""
import csv
import math
import sys

TX, TY = 0.0, 3.6          # ToF t.o.v. wielasmidden (cm)
D0_OFF = 1.8               # m4 meet ~1,8 cm te kort
BIAS = 1.7                 # randcorrectie (graden), gekalibreerd bij alfa = 0
H = 5.5                    # halve breedte voorvlak (cm)
FLES = 3.0                 # fleshart achter het voorvlak (cm)
SPRONG = 4.0               # cm boven het vlak = rand


def ray_plane(th, a, D):
    """Afstand langs de ToF-straal tot het vlak (cm), kar gedraaid over th."""
    ar, t = math.radians(a), math.radians(th)
    px = TX * math.cos(t) + TY * math.sin(t)
    py = -TX * math.sin(t) + TY * math.cos(t)
    nx, ny = math.sin(ar), math.cos(ar)
    dperp = nx * (0 - px) + ny * (TY + D - py)
    c = math.cos(t - ar)
    return dperp / c if c > 0.05 else 1e9


def theta_naar(ex, ey, tx):
    rho = math.hypot(ex, ey)
    if rho <= abs(tx):
        return None
    phi = math.atan2(-ey, ex)
    d = math.acos(tx / rho)
    best = None
    for t in (phi + d, phi - d):
        t = math.atan2(math.sin(t), math.cos(t))
        if ex * math.sin(t) + ey * math.cos(t) <= TY:
            continue
        if best is None or abs(t) < abs(best):
            best = t
    return None if best is None else math.degrees(best)


def vlak(a, c, D):
    ar = math.radians(a)
    ux, uy = math.cos(ar), -math.sin(ar)
    px, py = TX, TY + D
    return (px + c * ux, py + c * uy), (ux, uy), (-uy, ux)


def randen(a, c, D):
    (cx, cy), (ux, uy), _ = vlak(a, c, D)
    return (theta_naar(cx - H * ux, cy - H * uy, TX),
            theta_naar(cx + H * ux, cy + H * uy, TX))


def analyse(rows, lab):
    rs = [(int(r[1]), float(r[2]), int(r[3])) for r in rows if r[0] == lab]
    if not rs:
        return
    geldig = [(y, m / 10.0 + D0_OFF) for _, y, m in rs if m > 0]
    d0 = sorted(m for y, m in geldig if abs(y) < 3)[len([1 for y, m in geldig if abs(y) < 3]) // 2]
    # randen: eerste punt (vanaf 0) waar de afstand > d0 + SPRONG of ongeldig
    def rand(kant):
        pts = sorted([(y, m) for s, y, m in rs if s == kant], key=lambda p: kant * p[0])
        laatste = 0.0
        for y, m in pts:
            if m <= 0 or m / 10.0 + D0_OFF > d0 + SPRONG:
                return 0.5 * (laatste + y)
            laatste = y
        return None
    tl, tr = rand(-1), rand(+1)
    # alfa en D uit het profiel binnen het vlak (5 graden van de randen af)
    pts = [(y, m) for y, m in geldig if tl + 5 < y < tr - 5]
    best = None
    for a10 in range(-500, 501, 5):
        a = a10 / 10.0
        for D10 in range(int((d0 - 2) * 10), int((d0 + 2) * 10) + 1):
            D = D10 / 10.0
            e = sum((ray_plane(t, a, D) - m) ** 2 for t, m in pts)
            if best is None or e < best[0]:
                best = (e, a, D)
    _, a, D = best
    rms = math.sqrt(best[0] / len(pts))
    # c uit de randen bij vaste alfa
    tlc, trc = tl + BIAS, tr - BIAS
    bc = None
    for c100 in range(-300, 301):
        c = c100 / 100.0
        ml, mr = randen(a, c, D)
        if ml is None or mr is None:
            continue
        e = (ml - tlc) ** 2 + (mr - trc) ** 2
        if bc is None or e < bc[0]:
            bc = (e, c)
    c = bc[1]
    (cx, cy), _, (nx, ny) = vlak(a, c, D)
    bx, by = cx + FLES * nx, cy + FLES * ny
    t_fles = theta_naar(bx, by, 0.0)
    print("%-10s randen %+5.1f/%+5.1f  d0 %.1f | profiel: alfa %+5.1f D %.1f rms %.2f (n=%d)"
          " | midden %+.2f cm | fles: draai %+.1f, %.1f cm van de wielas"
          % (lab, tl, tr, d0, a, D, rms, len(pts), c, t_fles, math.hypot(bx, by)))


rows = [r for r in csv.reader(open(sys.argv[1]))]
labels = sys.argv[2:] or sorted(set(r[0] for r in rows), key=lambda l: [r[0] for r in rows].index(l))
for lab in labels:
    analyse(rows, lab)
