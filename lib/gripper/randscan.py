# ================================================================
# lib/gripper/randscan.py
#
# Randscan: scheefstand van de lichtbak en richting naar de fles, met de ToF.
#
# Idee (gebruiker, 2026-11-25, handmatige meting tests/TOF_afstand_hoek.md):
# één ToF-afstand verraadt de scheefstand nauwelijks, maar als de kar op
# ~10 cm langzaam links en rechts draait, valt de ToF op een gegeven moment
# van het voorvlak af (de rand). Meetreeks 2026-11-29 (alfa 0/+-20/+-40,
# randscan_2026-11-29.csv, globale_specificatie_NL.md):
#   - Alleen de twee randen is ONVOLDOENDE: een scheve bak en een bak die
#     iets opzij staat verschuiven allebei vooral het midden tussen de randen.
#   - Wel goed: alfa uit het AFSTANDSPROFIEL binnen het vlak (fit_profiel()):
#     dat hangt alleen van alfa en de afstand af, niet van een zijwaartse
#     verschuiving. Daarna volgt het midden van het voorvlak uit de randen
#     (fit_midden()), en de fles staat FLES_ACHTER_CM daarachter.
# Resultaat: alfa op ~4 graden, richting naar de fles op ~1 graad herhaalbaar.
#
# Assen: kar-coördinaten bij theta = 0, oorsprong = midden van de wielas,
# x naar rechts, y vooruit, cm. theta + = naar rechts gedraaid. alfa + =
# rechterkant van het voorvlak dichterbij (kar staat rechts van de bundelas).
# De kar draait om de wielas, niet om de ToF: de ToF (TOF_X/Y_CM) verschuift
# daarbij zijwaarts; dat zit exact in theta_naar().
#
# De rekenfuncties (theta_naar t/m fles_richting) gebruiken alleen `math` en
# zijn ook op de pc te testen; scan() importeert de hardware pas bij gebruik.
# ================================================================

import math
import time

TOF_X_CM = 0.0             # ToF in het midden sinds 2026-11-25 (was +3,2 rechts)
TOF_Y_CM = 3.6             # ToF-voorkant vóór de wielas
HALVE_BREEDTE_CM = 5.5     # voorvlak lichtbak 110 mm breed
FLES_ACHTER_CM = 3.0       # fleshart achter het voorvlak
MAX_GRAD = 50.0            # verder draaien we niet per kant
SNELHEID_CM_S = 0.6        # wielsnelheid -> ~5 graden/s, ~0,2 graad per ToF-meting
SPRONG_MM = 40             # afstand > d0 + sprong (of ongeldig) = rand
N_BEVESTIG = 2             # zoveel opeenvolgende metingen voorbij de rand
RAND_BIAS_GRAD = 1.7       # kegel/drempel-correctie per rand (gemeten - model).
                           # Gekalibreerd 2026-11-29 bij alfa = 0, ToF op 10 cm:
                           # randen -23,2 / +24,4, model -22,1 / +22,1
D0_OFFSET_CM = 1.8         # ROI m4 meet ~1,8 cm te kort (kalibratie 2026-11-24);
                           # zonder deze correctie gaf de eerste randscan bij
                           # alfa = 0 een schijnbare alfa van +17,6 graden
ROI = (4, 4, 199)          # m4, middenvenster: hangt niet af van de ROI-oriëntatie
BUDGET_US = 33_000
PERIOD_MS = 40
PROFIEL_MARGE_GRAD = 5.0   # punten zo ver van de randen weg tellen voor het profiel
PROFIEL_MAX_PUNTEN = 80    # uitdunnen voor de rekentijd op de Pico (~1,1 s)
TOL_GRAD = 0.3             # tolerantie bij het terugdraaien naar theta = 0

# Netto (gyro-)draaihoek van de laatste scan(): uit en terug per kant, dus
# ~0 met de restfout van het terugdraaien. Voor het gegist bestek
# (lib/stepper/gegist.py, hervat()); ook gezet als scan() None teruggeeft.
netto_draai = 0.0


def theta_naar(ex, ey, tx=None):
    """Draaihoek (graden, + = rechts) waarbij de lijn vanaf een punt op
    (tx, TOF_Y_CM) in de kar, recht vooruit, door punt (ex, ey) gaat. Na
    draaien over t ligt E in kar-coördinaten op (ex cos t - ey sin t, ...);
    die x moet tx zijn: rho cos(t - phi) = tx."""
    if tx is None:
        tx = TOF_X_CM
    rho = math.sqrt(ex * ex + ey * ey)
    if rho <= abs(tx):
        return None
    phi = math.atan2(-ey, ex)
    d = math.acos(tx / rho)
    beste = None
    for t in (phi + d, phi - d):
        # normaliseer naar -pi..pi en eis dat het punt vóór de kar ligt
        t = math.atan2(math.sin(t), math.cos(t))
        if ex * math.sin(t) + ey * math.cos(t) <= TOF_Y_CM:
            continue
        if beste is None or abs(t) < abs(beste):
            beste = t
    return None if beste is None else math.degrees(beste)


def vlak(alfa_deg, c_cm, d0_cm):
    """Voorvlak bij scheefstand alfa en zijwaartse verschuiving c van het
    midden langs het vlak: (midden, eenheidsvector langs het vlak naar
    rechts, normaal het vlak in). Het vlak gaat door het punt dat de ToF bij
    theta = 0 op afstand d0 ziet."""
    a = math.radians(alfa_deg)
    ux, uy = math.cos(a), -math.sin(a)
    px, py = TOF_X_CM, TOF_Y_CM + d0_cm
    return (px + c_cm * ux, py + c_cm * uy), (ux, uy), (-uy, ux)


def rand_model(alfa_deg, c_cm, d0_cm):
    """Voorspelde (theta_links, theta_rechts) in graden."""
    (cx, cy), (ux, uy), _ = vlak(alfa_deg, c_cm, d0_cm)
    h = HALVE_BREEDTE_CM
    return (theta_naar(cx - h * ux, cy - h * uy),
            theta_naar(cx + h * ux, cy + h * uy))


def fit_profiel(punten):
    """alfa en D uit het afstandsprofiel binnen het voorvlak.

    punten: [(theta_graden, afstand_cm)], afstand al met D0_OFFSET_CM.
    Model: afstand langs de ToF-straal tot een vlak door (TOF_X, TOF_Y + D)
    met scheefstand alfa. Bij vaste alfa is r_i = v_i + D * u_i lineair in D,
    dus de beste D volgt exact (kleinste kwadraten); alleen alfa wordt
    doorzocht (grof per graad, dan fijn per 0,1 graad). Geeft
    (alfa, D, rms_cm) of None."""
    if len(punten) < 10:
        return None
    stap = max(1, len(punten) // PROFIEL_MAX_PUNTEN)
    pre = []
    for th, m in punten[::stap]:
        t = math.radians(th)
        ct, st = math.cos(t), math.sin(t)
        px = TOF_X_CM * ct + TOF_Y_CM * st
        py = -TOF_X_CM * st + TOF_Y_CM * ct
        pre.append((ct, st, px, py, m))

    def beste_d(a_deg):
        ar = math.radians(a_deg)
        nx, ny = math.sin(ar), math.cos(ar)
        su = suv = 0.0
        uv = []
        for ct, st, px, py, m in pre:
            den = ct * ny + st * nx               # cos(theta - alfa)
            if den < 0.1:
                return None
            u = ny / den
            v = (nx * (TOF_X_CM - px) + ny * (TOF_Y_CM - py)) / den
            uv.append((u, v, m))
            su += u * u
            suv += u * (m - v)
        d = suv / su
        e = 0.0
        for u, v, m in uv:
            r = v + d * u - m
            e += r * r
        return e, d

    beste = None
    a = -50.0
    while a <= 50.0:
        r = beste_d(a)
        if r is not None and (beste is None or r[0] < beste[0]):
            beste = (r[0], a, r[1])
        a += 1.0
    if beste is None:
        return None
    a0 = beste[1]
    a = a0 - 1.0
    while a <= a0 + 1.0:
        r = beste_d(a)
        if r is not None and r[0] < beste[0]:
            beste = (r[0], a, r[1])
        a += 0.1
    return beste[1], beste[2], math.sqrt(beste[0] / len(pre))


def fit_midden(theta_l, theta_r, alfa_deg, d_cm):
    """Zijwaartse verschuiving c van het voorvlak-midden bij bekende alfa en
    D, uit de randen (al gecorrigeerd met RAND_BIAS_GRAD). Geeft (c, rms)."""
    beste = None
    for c100 in range(-600, 601, 2):     # +-6 cm: na zoeken/naderen kan de kar
                                         # verder opzij staan dan bij de lichtbak
        c = c100 / 100.0
        tl, tr = rand_model(alfa_deg, c, d_cm)
        if tl is None or tr is None:
            continue
        e = (tl - theta_l) ** 2 + (tr - theta_r) ** 2
        if beste is None or e < beste[0]:
            beste = (e, c)
    if beste is None:
        return None, None
    return beste[1], math.sqrt(beste[0] / 2.0)


def fles_richting(alfa_deg, c_cm, d0_cm, grijper_x=0.0):
    """(draaihoek zodat de lijn x = grijper_x in de kar -- de as van de
    grijper, zie geometry.GRIJPER_X_CM -- door het fleshart gaat, afstand
    wielas -> fleshart in cm)."""
    (cx, cy), _, (nx, ny) = vlak(alfa_deg, c_cm, d0_cm)
    bx = cx + FLES_ACHTER_CM * nx
    by = cy + FLES_ACHTER_CM * ny
    return theta_naar(bx, by, tx=grijper_x), math.sqrt(bx * bx + by * by)


def bereken(theta_l, theta_r, log, grijper_x=0.0):
    """Van gemeten randen en log [(richting, theta, mm)] naar het resultaat.
    Geeft dict (alfa, d_cm, rms_cm, c_cm, fles_theta, fles_cm) of None."""
    punten = [(y, mm / 10.0 + D0_OFFSET_CM) for _, y, mm in log
              if mm > 0 and theta_l + PROFIEL_MARGE_GRAD < y < theta_r - PROFIEL_MARGE_GRAD]
    prof = fit_profiel(punten)
    if prof is None:
        print("! randscan: profielfit mislukt (%d punten)" % len(punten))
        return None
    alfa, d_cm, rms_cm = prof
    c, rms_rand = fit_midden(theta_l + RAND_BIAS_GRAD, theta_r - RAND_BIAS_GRAD,
                             alfa, d_cm)
    if c is None:
        print("! randscan: midden niet te bepalen uit de randen")
        return None
    t_fles, d_fles = fles_richting(alfa, c, d_cm, grijper_x)
    return dict(alfa=alfa, d_cm=d_cm, rms_cm=rms_cm, c_cm=c, rms_rand=rms_rand,
                n_punten=len(punten), fles_theta=t_fles, fles_cm=d_fles)


# ---------------- Hardware ----------------
def _mediaan(xs):
    xs = sorted(xs)
    n = len(xs)
    if n == 0:
        return None
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def _gyro_bias(gyro, ms=500):
    som, n, t0 = 0.0, 0, time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        som += gyro()
        n += 1
        time.sleep_ms(3)
    return som / n


def _zoek_rand(tof, gyro, richting, d0_mm, bias, log):
    """Draai langzaam in richting (-1 links, +1 rechts) tot de ToF van het
    voorvlak af valt. Geeft de gyrohoek van de rand (midden tussen de laatste
    goede en de eerste foute meting) of None. Draait daarna terug naar 0 en
    telt de netto draai (uit + terug, gyro) op bij netto_draai."""
    global netto_draai
    import stepper_ramp as sr
    from vl53l1x import RANGE_VALID
    yaw = 0.0
    tp = time.ticks_us()
    try:
        sr.rotate_deg(richting * MAX_GRAD, SNELHEID_CM_S)
        laatste_goed = 0.0
        fout_teller = 0
        eerste_fout = None
        rand = None
        while sr.busy():
            nu = time.ticks_us()
            yaw += (gyro() - bias) * time.ticks_diff(nu, tp) * 1e-6
            tp = nu
            if tof.data_ready():
                mm = tof.read(blocking=False)
                geldig = tof.range_status == RANGE_VALID
                log.append((richting, yaw, mm if geldig else -1))
                if geldig and mm <= d0_mm + SPRONG_MM:
                    laatste_goed = yaw
                    fout_teller = 0
                    eerste_fout = None
                else:
                    if eerste_fout is None:
                        eerste_fout = yaw
                    fout_teller += 1
                    if fout_teller >= N_BEVESTIG:
                        rand = 0.5 * (laatste_goed + eerste_fout)
                        sr.halt()
                        break
            time.sleep_ms(3)
        # wacht kort op stilstand en integreer de uitloop mee
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < 300:
            nu = time.ticks_us()
            yaw += (gyro() - bias) * time.ticks_diff(nu, tp) * 1e-6
            tp = nu
            time.sleep_ms(3)
        terug = sr.rotate_deg_gyro(-yaw, gyro, speed=3.0, tol_deg=TOL_GRAD, bias=bias)
        netto_draai += yaw + terug["gyro"]
    except sr.Gestopt as e:
        # STOP-knop: de tot dan gedraaide hoek (uit + al teruggedraaid, e.gyro
        # uit rotate_deg_gyro) meetellen, anders klopt het gegist bestek niet
        netto_draai += yaw + e.gyro
        raise
    print("  rand %s: %s graden (terug: rest %+.2f)"
          % ("links" if richting < 0 else "rechts",
             "%+.1f" % rand if rand is not None else "niet gevonden",
             terug["error"]))
    return rand


def scan(tof, gyro, eerst="l", log_csv=None, label="", grijper_x=0.0):
    """Randscan met een al geïnitialiseerde VL53L1X `tof` en een gyro-callable
    (graden/s, + = rechts, stepper_ramp.gyro_z_deg_s()). De kar staat met de
    ToF ~10 cm voor het voorvlak en draait alleen, rijdt niet; na afloop staat
    hij weer op theta = 0. eerst = 'l'/'r': welke rand eerst (bij een
    richtingswissel kan het zwenkwiel schuiven; dat bleek weinig uit te maken).

    LET OP: zet de ToF op ROI m4 en laat hem GESTOPT achter (stop_continuous());
    de aanroeper zet zijn eigen ROI/timing daarna weer terug.
    Geeft het resultaat van bereken() plus d0_mm/theta_l/theta_r, of None."""
    from vl53l1x import RANGE_VALID
    global netto_draai
    netto_draai = 0.0
    w, h, c = ROI
    tof.stop_continuous()
    tof.set_roi(w, h, c)
    tof.set_timing_budget_us(BUDGET_US)
    tof.start_continuous(PERIOD_MS)
    time.sleep_ms(300)
    d0s = []
    for _ in range(12):
        t0 = time.ticks_ms()
        while not tof.data_ready() and time.ticks_diff(time.ticks_ms(), t0) < 200:
            time.sleep_ms(2)
        mm = tof.read(blocking=False)
        if tof.range_status == RANGE_VALID:
            d0s.append(mm)
    if len(d0s) < 5:
        tof.stop_continuous()
        print("! randscan: te weinig geldige ToF-metingen recht vooruit")
        return None
    d0_mm = _mediaan(d0s[2:])
    print("=== randscan %s: d0 = %.0f mm ===" % (label, d0_mm))
    bias = _gyro_bias(gyro)
    log = []
    if eerst == "r":
        tr = _zoek_rand(tof, gyro, +1, d0_mm, bias, log)
        tl = _zoek_rand(tof, gyro, -1, d0_mm, bias, log)
    else:
        tl = _zoek_rand(tof, gyro, -1, d0_mm, bias, log)
        tr = _zoek_rand(tof, gyro, +1, d0_mm, bias, log)
    tof.stop_continuous()
    if log_csv:
        try:
            with open(log_csv, "a") as f:
                for r in log:
                    f.write("%s,%d,%.2f,%d\n" % (label, r[0], r[1], r[2]))
        except OSError as e:
            print("! randscan: log niet geschreven:", e)
    if tl is None or tr is None:
        print("! randscan: rand niet gevonden -- staat de kar op ~10 cm voor de bak?")
        return None
    t0 = time.ticks_ms()
    res = bereken(tl, tr, log, grijper_x)
    if res is None:
        return None
    res.update(d0_mm=d0_mm, theta_l=tl, theta_r=tr)
    print("  randen %+.1f / %+.1f, %d profielpunten, rekentijd %d ms"
          % (tl, tr, res["n_punten"], time.ticks_diff(time.ticks_ms(), t0)))
    print("  -> alfa = %+.1f graden (profiel, rms %.2f cm), D = %.1f cm"
          % (res["alfa"], res["rms_cm"], res["d_cm"]))
    print("  -> voorvlak-midden %+.2f cm opzij (randen, rms %.2f graden)"
          % (res["c_cm"], res["rms_rand"]))
    print("  -> fles: draai %+.1f graden, wielas -> fleshart %.1f cm"
          % (res["fles_theta"], res["fles_cm"]))
    return res
