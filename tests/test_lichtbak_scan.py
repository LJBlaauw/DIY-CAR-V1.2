# ================================================================
# tests/test_lichtbak_scan.py
#
# Meetscript voor het "scheve lichtbak"-probleem: hoe zien de ToF, de
# ultrasoon en de LDR's de lichtbak als die onder een hoek alfa t.o.v. de
# aanrijlijn van de kar staat, op korte afstand (20-50 cm)?
#
# Opzet (per positie één "sweep"):
#   - De kar staat op de gradenboog rond de lichtbron, op een bekende afstand
#     (lampfront -> voorkant ultrasoon) en onder boog-hoek alfa, met de laser
#     precies op de lamp gericht. Voor de kar is "kar op de boog onder alfa"
#     hetzelfde als "lichtbak over alfa gedraaid".
#   - De kar draait op zijn as stapsgewijs van -BEREIK tot +BEREIK graden
#     (gyro-gestuurd, stepper_ramp.rotate_deg_gyro) en meet op elke stap:
#       * ToF VL53L1X met meerdere ROI's (vol 16x16, klein 4x4 in het midden,
#         en klein 4x4 hoger/lager in het beeld, zie ROIS)
#       * ultrasoon (mediaan van US_N metingen)
#       * LDR A/B (ruwe ADC, R_A, R_B' gecorrigeerd naar cel A, ldr_diff, Q)
#     en draait daarna terug naar de laserstand (theta = 0).
#   - Elke stap wordt meteen als regel aan CSV_PAD toegevoegd.
#
# Hoekconventies (zelfde als de rest van het project):
#   theta  positief = kar naar RECHTS gedraaid (stepper_ramp.rotate_deg)
#   alfa   positief = kar staat, kijkend naar de lichtbak, RECHTS van de
#          bundelas (de loodlijn op het voorvlak door de lamp)
#   ldr_diff positief = bron ligt rechts (B is de rechter cel)
#
# Geometrie van de kar (globale_specificatie_NL.md -> Afmetingen ->
# Afstandssensoren t.o.v. de wielas): ultrasoon x=-3,5 mm (links) y=33 mm z=85 mm,
# ToF x=0 (sinds 2026-11-25 in het midden; daarvoor +32 mm rechts) y=36 mm z=73 mm, LDR's op de middellijn y~25 mm. De lichtbak
# is 100 mm hoog, dus beide afstandssensoren kijken dicht bij de bovenrand;
# daarom de hoger/lager verschoven ROI's.
#
# Referentie: Meting_LDR_afstand_hoek.md (2026-10-19) mat op 0,5 m langs de
# boog met de laser op de bron een LDR-nulafwijking van ~2-3 graden bij 30
# graden naast de as en ~7 graden bij 50 graden. sweep() print per positie
# waar ldr_diff door nul gaat, zodat je dat direct kunt vergelijken.
#
# Gebruik (REPL, na ./upload_to_pico.sh):
#   >>> import sys; sys.path.append('/tests')
#   >>> from test_lichtbak_scan import *
#   >>> roi_test()                     # eenmalig: welke ROI kijkt omhoog?
#   >>> sweep(30, 20)                  # één positie: 30 cm, alfa = +20 graden
#   >>> reeks()                        # het volledige meetprogramma
#   Daarna op de pc:  mpremote cp :/lichtbak_scan.csv .
#
# Vereist: de kar vrij om zijn as kunnen draaien (+/-BEREIK), USB-kabel
# zonder trek. De laser staat alleen aan tijdens het richten.
# ================================================================

import math
import time
import machine
from machine import ADC, Pin

import stepper_ramp as sr
import ldr_scan_isr as ldr
import ultrasoon
from servo_crl import ServoController
from icm20948 import ICM20948, load_mag_calibration
from vl53l1x import VL53L1X, LONG, RANGE_VALID, status_name, spad_nummer

# ---------------- Instellingen ----------------
BEREIK_GRAD = 40.0           # sweep van -BEREIK tot +BEREIK
STAP_GRAD = 2.0              # hoekstap van de sweep
STAP_SNELHEID_CM_S = 3.0     # langzaam: remhoek ~0,4 graden bij 55 cm/s2
GROTE_DRAAI_CM_S = 5.0       # naar het begin van de sweep en terug naar 0
TOL_GRAD = 0.3               # tolerantie per stap (rotate_deg_gyro)
SETTLE_MS = 200              # CdS-LDR's en mechaniek laten uitdempen

AFSTANDEN_CM = (50, 30, 20)  # lampfront -> voorkant ultrasoon
ALFAS_GRAD = (0, 20, 30, 45, -45)   # 30 = herhaling van de 0,5 m-meting

US_N = 5                     # ultrasoonmetingen per stap (mediaan)
US_INTERVAL_MS = 60          # ultrasoon meet elke 50 ms in de achtergrond

LDR_N = 20                   # 20 x 1 ms = twee 100Hz-netperioden
US_TOT_LDR_CM = 0.8          # LDR's zitten ~8 mm achter de voorkant ultrasoon
                             # (y = 25 mm tegen 33 mm vóór de wielas)

TOF_TIMING_BUDGET_US = 33_000
TOF_PERIOD_MS = 50
# Kleine (4x4) ROI's hebben 16x minder SPADs: met 33 ms gaven ze op 50 cm
# bijna nooit een geldige meting (sweep 2026-11-24). Langer integreren.
TOF_BUDGET_KLEIN_US = 100_000
TOF_PERIOD_KLEIN_MS = 110
TOF_N = 4                    # geldige metingen per ROI per stap
TOF_WEGGOOI = 1              # eerste meting na een ROI-wissel weggooien
                             # (stop_continuous() reset de kalibratie)
TOF_TIMEOUT_MS = 400

# ROI's: (naam, breedte, hoogte, centrum-SPAD). Rij 7/kolom 8 (= 199) is het
# midden; rij 3 en rij 12 liggen ~4,5 SPAD-rijen (~6 graden) daarboven/
# daaronder in ST's tabel. Welke fysiek OMHOOG kijkt hangt van de lens en de
# montage af. GEMETEN 2026-11-24 op de kar (karton op 15 cm, dicht vanaf
# 7,3 cm = ToF-hoogte, wand op 30 cm): rij 12 zag het karton (13,9 cm), rij 3
# keek eronderdoor naar de wand (29,9 cm) -> rij 12 = boven, rij 3 = onder.
ROIS = (
    ("vol",   16, 16, 199),
    ("m4",     4,  4, spad_nummer(7, 8)),
    ("boven",  4,  4, spad_nummer(12, 8)),
    ("onder",  4,  4, spad_nummer(3, 8)),
)

# Links/rechts naast elkaar (zelfde rij als het midden, kolom 3 en 12, ~12
# graden uit elkaar): het afstandsverschil geeft de schuinte van het
# voorvlak zonder de kar te draaien. GEMETEN 2026-11-24 (karton op 15 cm
# links van de ToF-as, wand op 30 cm): kolom 3 zag het karton (15,4 cm),
# kolom 12 de wand (~27 cm) -> kolom 3 = links, kolom 12 = rechts.
ROIS_LR = (
    ("links",  4,  4, spad_nummer(7, 3)),
    ("rechts", 4,  4, spad_nummer(7, 12)),
)
CSV_LR_PAD = "/lichtbak_lr.csv"

CSV_PAD = "/lichtbak_scan.csv"

# ---------------- Hardware (lui, één keer) ----------------
_sc = None
_tof = None
_gyro = None
_adc_a = None
_adc_b = None
_run = 0


def _init():
    global _sc, _tof, _gyro, _adc_a, _adc_b
    if _sc is not None:
        return
    _sc = ServoController()
    i2c0 = machine.I2C(0, scl=machine.Pin(1), sda=machine.Pin(0),
                       freq=400000, timeout=200_000)
    _tof = VL53L1X(i2c0)
    if not _tof.init():
        raise RuntimeError("VL53L1X.init() mislukt")
    _tof.set_distance_mode(LONG)
    _tof.set_timing_budget_us(TOF_TIMING_BUDGET_US)
    i2c1 = machine.I2C(1, scl=machine.Pin(11), sda=machine.Pin(10), freq=400000)
    sensor = ICM20948(i2c1, **load_mag_calibration())
    _gyro = sr.gyro_z_deg_s(sensor)
    _adc_a = ADC(Pin(ldr.LDR_PIN_A, Pin.IN))
    _adc_b = ADC(Pin(ldr.LDR_PIN_B, Pin.IN))
    print("Hardware klaar. ROI's:", ", ".join(
        "%s=%dx%d@%d" % r for r in ROIS))


# ---------------- Metingen ----------------
def _mediaan(xs):
    xs = sorted(xs)
    n = len(xs)
    if n == 0:
        return None
    if n % 2:
        return xs[n // 2]
    return 0.5 * (xs[n // 2 - 1] + xs[n // 2])


def meet_tof(roi):
    """Eén ROI: (mediaan_mm of None, n_geldig, signaal_mcps, ambient_mcps,
    laatste_status)."""
    naam, w, h, c = roi
    klein = w * h < 256
    _tof.stop_continuous()
    _tof.set_roi(w, h, c)
    _tof.set_timing_budget_us(TOF_BUDGET_KLEIN_US if klein
                              else TOF_TIMING_BUDGET_US)
    _tof.start_continuous(TOF_PERIOD_KLEIN_MS if klein else TOF_PERIOD_MS)
    mms, sigs, ambs = [], [], []
    status = ""
    pogingen = TOF_N + TOF_WEGGOOI + 4      # wat ruimte voor ongeldige metingen
    for i in range(pogingen):
        t0 = time.ticks_ms()
        while not _tof.data_ready():
            if time.ticks_diff(time.ticks_ms(), t0) > TOF_TIMEOUT_MS:
                break
            time.sleep_ms(2)
        mm = _tof.read(blocking=False)
        if i < TOF_WEGGOOI:
            continue
        status = status_name(_tof.range_status)
        if _tof.range_status == RANGE_VALID:
            mms.append(mm)
            sigs.append(_tof.signal_mcps)
            ambs.append(_tof.ambient_mcps)
            if len(mms) >= TOF_N:
                break
    _tof.stop_continuous()
    if not mms:
        return None, 0, 0.0, 0.0, status
    return (_mediaan(mms), len(mms), sum(sigs) / len(sigs),
            sum(ambs) / len(ambs), status)


def meet_us():
    """Mediaan van US_N geldige ultrasoonmetingen in cm (of None), en n."""
    xs = []
    for _ in range(US_N):
        cm, kind = ultrasoon.read_cm()
        if kind == 'ok' and cm:
            xs.append(cm)
        time.sleep_ms(US_INTERVAL_MS)
    return _mediaan(xs), len(xs)


def meet_ldr(d_ldr_cm):
    """(adc_a, adc_b, R_A, R_B', ldr_diff, lnE, Q). R_B' is naar cel A
    omgerekend (LDR_B_GAMMA/LDR_B_LN_C), Q zoals in tests/test_ldr_beam.py
    maar met de gecorrigeerde B: Q = ln(R_A^(-1/g) + R_B'^(-1/g)) + 2 ln d."""
    acc_a = 0
    acc_b = 0
    for i in range(LDR_N):
        acc_a += _adc_a.read_u16()
        acc_b += _adc_b.read_u16()
        if i < LDR_N - 1:
            time.sleep_ms(1)
    a = acc_a // LDR_N
    b = acc_b // LDR_N
    ln_a, ln_b = ldr._ln_ab(a, b)
    g = ldr.GAMMA
    ln_e = math.log(math.exp(-ln_a / g) + math.exp(-ln_b / g))
    q = ln_e + 2.0 * math.log(d_ldr_cm)
    return a, b, math.exp(ln_a), math.exp(ln_b), ln_a - ln_b, ln_e, q


# ---------------- CSV ----------------
def _kop():
    k = ["run", "t_ms", "afstand_cm", "alfa_deg", "theta_cmd", "theta_gyro",
         "theta_stap", "us_cm", "us_n"]
    for naam, _, _, _ in ROIS:
        k += ["tof_%s_mm" % naam, "tof_%s_n" % naam,
              "tof_%s_sig" % naam, "tof_%s_amb" % naam]
    k += ["adc_a", "adc_b", "R_A", "R_Bc", "ldr_diff", "lnE", "Q"]
    return ",".join(k)


def _open_csv():
    try:
        with open(CSV_PAD) as f:
            nieuw = not f.readline()
    except OSError:
        nieuw = True
    f = open(CSV_PAD, "a")
    if nieuw:
        f.write(_kop() + "\n")
    return f


def _fmt(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return "%.4f" % v
    return str(v)


# ---------------- Draaien ----------------
def _draai_naar(doel, theta, bias, snelheid):
    """Draai van gyrohoek theta naar doel; geeft de nieuwe gyrohoek."""
    delta = doel - theta
    if abs(delta) < 0.05:
        return theta
    r = sr.rotate_deg_gyro(delta, _gyro, speed=snelheid, tol_deg=TOL_GRAD,
                           bias=bias)
    return theta + r["gyro"]


def _gyro_bias(ms=500):
    som, n, t0 = 0.0, 0, time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        som += _gyro()
        n += 1
        time.sleep_ms(3)
    return som / n


def _ldr_nul(rijen):
    """theta's waar ldr_diff van teken wisselt (lineair geïnterpoleerd)."""
    nullen = []
    for i in range(len(rijen) - 1):
        t1, d1 = rijen[i]
        t2, d2 = rijen[i + 1]
        if d1 == 0.0:
            nullen.append(t1)
        elif d1 * d2 < 0.0:
            nullen.append(t1 + (t2 - t1) * d1 / (d1 - d2))
    return nullen


# ---------------- Publieke functies ----------------
def laser_aan():
    """Laser aan om te richten, zonder input() -- voor aansturing op afstand
    (mpremote exec); sweep(..., vraag=False) zet hem daarna weer uit."""
    _init()
    _sc.laser_power(100.0)


def richt(afstand_cm, alfa_deg):
    """Laser aan, laat de gebruiker de kar plaatsen, laser uit."""
    _init()
    _sc.laser_power(100.0)
    print("\nZet de kar op de boog: %d cm (lampfront -> voorkant ultrasoon),"
          % afstand_cm)
    print("alfa = %+d graden (kar RECHTS van de bundelas = positief)."
          % alfa_deg)
    antw = input("Laser precies op de lamp, dan Enter (s = overslaan, "
                 "q = stoppen): ").strip().lower()
    _sc.laser_off()
    return antw


def sweep(afstand_cm, alfa_deg, bereik=BEREIK_GRAD, stap=STAP_GRAD,
          vraag=True):
    """Eén positie meten. Geeft de lijst theta's waar ldr_diff door nul gaat,
    of "s"/"q" als de gebruiker bij het richten oversloeg/stopte."""
    global _run
    _init()
    if vraag:
        antw = richt(afstand_cm, alfa_deg)
        if antw in ("s", "q"):
            return antw
    else:
        _sc.laser_off()        # na laser_aan() via een losse aanroep
    _run += 1
    run_id = "%d_%d_%+d" % (time.ticks_ms() // 1000, afstand_cm, alfa_deg)
    d_ldr = afstand_cm + US_TOT_LDR_CM

    time.sleep_ms(300)
    bias = _gyro_bias()
    h0 = sr.heading()
    theta = 0.0
    n_stap = int(round(bereik / stap))
    doelen = [-bereik + i * stap for i in range(2 * n_stap + 1)]

    print("\n=== sweep %s: %d cm, alfa %+d, theta %+.0f..%+.0f per %.1f ==="
          % (run_id, afstand_cm, alfa_deg, -bereik, bereik, stap))
    print(" theta    US  " + "  ".join("%6s" % r[0] for r in ROIS)
          + "   diff      Q")
    diffs = []
    f = _open_csv()
    try:
        theta = _draai_naar(doelen[0], theta, bias, GROTE_DRAAI_CM_S)
        for doel in doelen:
            theta = _draai_naar(doel, theta, bias, STAP_SNELHEID_CM_S)
            time.sleep_ms(SETTLE_MS)
            ldr_v = meet_ldr(d_ldr)          # eerst: na de rust, vóór ToF-I2C
            us_cm, us_n = meet_us()
            tofs = [meet_tof(r) for r in ROIS]
            rij = [run_id, time.ticks_ms(), afstand_cm, alfa_deg, doel,
                   theta, sr.heading() - h0, us_cm, us_n]
            for mm, n, sig, amb, _ in tofs:
                rij += [mm, n, sig, amb]
            rij += list(ldr_v)
            f.write(",".join(_fmt(v) for v in rij) + "\n")
            diffs.append((theta, ldr_v[4]))
            print("%+6.1f %5s  " % (theta, "%.1f" % us_cm if us_cm else "-")
                  + "  ".join("%6s" % ("%.1f" % (t[0] / 10) if t[0] else "-")
                              for t in tofs)
                  + "  %+.3f  %.3f" % (ldr_v[4], ldr_v[6]))
    finally:
        f.close()
        try:
            _draai_naar(0.0, theta, bias, GROTE_DRAAI_CM_S)
        except Exception as e:
            print("! terugdraaien naar 0 mislukt:", e)

    nullen = _ldr_nul(diffs)
    if nullen:
        print("LDR-nul (ldr_diff = 0) bij theta = %s graden"
              % ", ".join("%+.1f" % t for t in nullen))
    else:
        print("LDR-nul: geen tekenwissel binnen het bereik")
    print("CSV bijgewerkt: %s" % CSV_PAD)
    return nullen


def lr_meting(afstand_cm, alfa_deg, herhaal=3):
    """Stilstaand meten (GEEN rotatie): alle ROI's incl. links/rechts,
    ultrasoon en LDR, `herhaal` keer, naar CSV_LR_PAD. Het verschil
    rechts - links is de maat voor de schuinte van het voorvlak."""
    _init()
    _sc.laser_off()
    time.sleep_ms(SETTLE_MS)
    roi_alle = ROIS + ROIS_LR
    run_id = "%d_%d_%+d" % (time.ticks_ms() // 1000, afstand_cm, alfa_deg)
    try:
        with open(CSV_LR_PAD) as f:
            nieuw = not f.readline()
    except OSError:
        nieuw = True
    with open(CSV_LR_PAD, "a") as f:
        if nieuw:
            k = ["run", "afstand_cm", "alfa_deg", "us_cm"]
            for r in roi_alle:
                k += ["tof_%s_mm" % r[0], "tof_%s_n" % r[0], "tof_%s_sig" % r[0]]
            k += ["ldr_diff", "Q"]
            f.write(",".join(k) + "\n")
        print("\n=== lr_meting %s: %d cm, alfa %+d ===" % (run_id, afstand_cm, alfa_deg))
        print("   US  " + "  ".join("%6s" % r[0] for r in roi_alle) + "   R-L    diff")
        for _ in range(herhaal):
            ldr_v = meet_ldr(afstand_cm + US_TOT_LDR_CM)
            us_cm, _n = meet_us()
            tofs = [meet_tof(r) for r in roi_alle]
            rij = [run_id, afstand_cm, alfa_deg, us_cm]
            for mm, n, sig, _amb, _st in tofs:
                rij += [mm, n, sig]
            rij += [ldr_v[4], ldr_v[6]]
            f.write(",".join(_fmt(v) for v in rij) + "\n")
            l, r = tofs[-2][0], tofs[-1][0]
            print("%5s  " % ("%.1f" % us_cm if us_cm else "-")
                  + "  ".join("%6s" % ("%.1f" % (t[0] / 10) if t[0] else "-")
                              for t in tofs)
                  + "  %5s  %+.3f" % ("%+.1f" % ((r - l) / 10) if l and r else "-",
                                      ldr_v[4]))


def reeks(afstanden=AFSTANDEN_CM, alfas=ALFAS_GRAD):
    """Het volledige meetprogramma: per alfa alle afstanden (ver -> dichtbij,
    dus de kar alleen langs dezelfde straal van de boog naar binnen
    schuiven). Per positie: 's' slaat over, 'q' stopt de reeks."""
    _init()
    samenvatting = []
    for alfa in alfas:
        for d in afstanden:
            r = sweep(d, alfa)
            if r == "q":
                print("Reeks gestopt.")
                _print_samenvatting(samenvatting)
                return samenvatting
            if r == "s":
                continue
            samenvatting.append((d, alfa, r))
    _print_samenvatting(samenvatting)
    return samenvatting


def _print_samenvatting(s):
    print("\n=== Samenvatting LDR-nul ===")
    print(" afstand  alfa   theta(ldr_diff=0)")
    for d, alfa, nullen in s:
        print("  %3d cm  %+4d   %s" % (d, alfa, ", ".join(
            "%+.1f" % t for t in nullen) if nullen else "-"))
    print("Referentie 0,5 m (2026-10-19): ~2-3 graden bij alfa 30,"
          " ~7 graden bij alfa 50.")


def roi_test(seconden=30):
    """Live ToF-afstand per ROI, om te bepalen welke kleine ROI fysiek
    omhoog kijkt. Zet de kar ~30 cm voor een vlakke wand en houd een kaart
    BOVEN de denkbeeldige middellijn van de ToF in beeld (op ~15 cm): de
    ROI die dan het eerst korter wordt, kijkt omhoog."""
    _init()
    t0 = time.ticks_ms()
    print("  " + "  ".join("%6s" % r[0] for r in ROIS) + "   (cm)")
    while time.ticks_diff(time.ticks_ms(), t0) < seconden * 1000:
        tofs = [meet_tof(r) for r in ROIS]
        print("  " + "  ".join("%6s" % ("%.1f" % (t[0] / 10) if t[0] else "-")
                               for t in tofs))


# ---------------- Randscan: scheefstand + flesrichting ----------------
#
# Idee (gebruiker, 2026-11-25, handmatige meting tests/TOF_afstand_hoek.md):
# één ToF-afstand verraadt de scheefstand nauwelijks, maar de draaihoeken
# waarbij de ToF links en rechts van het voorvlak AF valt wel. Op ~100 mm:
#   alfa   0: randen +/-28,8 graden   alfa 20: +32,5 / -23,5   alfa 45: +32,5 / -15,6
# Het verschil (theta_R - |theta_L|) geeft alfa (~0,45 graad per graad), het
# voorvlak-midden + 3 cm erachter geeft de richting naar de fles.
#
# De kar draait om de wielas, niet om de ToF: de ToF (RS_TOF_X/Y_CM t.o.v.
# het wielasmidden) verschuift daarbij zijwaarts. Dat is links en rechts
# gelijk en zit bovendien exact in _theta_naar() hieronder.
RS_TOF_X_CM = 0.0            # in het midden sinds 2026-11-25; was +3,2 (rechts)
RS_TOF_Y_CM = 3.6            # vóór de wielas (ongewijzigd na verplaatsen, 2026-11-25)
RS_HALVE_BREEDTE_CM = 5.5    # voorvlak lichtbak 110 mm breed
RS_FLES_ACHTER_CM = 3.0      # fleshart achter het voorvlak
RS_MAX_GRAD = 50.0           # verder draaien we niet per kant
RS_SNELHEID_CM_S = 0.6       # wielsnelheid -> ~5 graden/s, ~0,2 graad per ToF-meting
RS_SPRONG_MM = 40            # afstand > d0 + sprong (of ongeldig) = rand
RS_N_BEVESTIG = 2            # zoveel opeenvolgende metingen voorbij de rand
RS_RAND_BIAS_GRAD = 1.7      # kegel/drempel-correctie per rand (gemeten - model).
                             # Gekalibreerd 2026-11-29 bij alfa = 0, ToF op 10 cm:
                             # randen -23,2 / +24,4, model -22,1 / +22,1
RS_D0_OFFSET_CM = 1.8        # m4 meet ~1,8 cm te kort (kalibratie 2026-11-24);
                             # zonder deze correctie gaf de eerste randscan bij
                             # alfa = 0 een schijnbare alfa van +17,6 graden
RS_ROI = ("m4", 4, 4, 199)   # middenvenster: hangt niet af van de ROI-oriëntatie
RS_BUDGET_US = 33_000
RS_PERIOD_MS = 40


def _theta_naar(ex, ey, tx=None):
    """Draaihoek (graden, + = rechts) waarbij de lijn vanaf een punt op
    (tx, RS_TOF_Y) in de kar, recht vooruit, door punt (ex, ey) gaat (cm, kar-
    assen bij theta = 0, oorsprong = wielasmidden). Na draaien over theta ligt
    E in kar-coördinaten op (ex cos - ey sin, ex sin + ey cos); de x daarvan
    moet tx zijn: ex cos(t) - ey sin(t) = tx -> rho cos(t - phi) = tx."""
    if tx is None:
        tx = RS_TOF_X_CM
    rho = math.sqrt(ex * ex + ey * ey)
    if rho <= abs(tx):
        return None
    phi = math.atan2(-ey, ex)
    d = math.acos(tx / rho)
    beste = None
    for t in (phi + d, phi - d):
        # normaliseer naar -pi..pi en eis dat het punt vóór de kar ligt
        t = math.atan2(math.sin(t), math.cos(t))
        if ex * math.sin(t) + ey * math.cos(t) <= RS_TOF_Y_CM:
            continue
        if beste is None or abs(t) < abs(beste):
            beste = t
    return None if beste is None else math.degrees(beste)


def _vlak(alfa_deg, c_cm, d0_cm):
    """Voorvlak bij scheefstand alfa en laterale verschuiving c van het
    midden langs het vlak: (midden, eenheidsvector langs het vlak naar
    rechts, normaal het vlak in). Het vlak gaat door het punt dat de ToF bij
    theta = 0 op afstand d0 ziet. alfa + = rechterkant van het vlak dichterbij
    (kar staat rechts van de bundelas), zelfde conventie als de sweeps."""
    a = math.radians(alfa_deg)
    ux, uy = math.cos(a), -math.sin(a)
    px, py = RS_TOF_X_CM, RS_TOF_Y_CM + d0_cm
    return (px + c_cm * ux, py + c_cm * uy), (ux, uy), (-uy, ux)


def rand_model(alfa_deg, c_cm, d0_cm):
    """Voorspelde (theta_links, theta_rechts) in graden."""
    (cx, cy), (ux, uy), _ = _vlak(alfa_deg, c_cm, d0_cm)
    h = RS_HALVE_BREEDTE_CM
    tl = _theta_naar(cx - h * ux, cy - h * uy)
    tr = _theta_naar(cx + h * ux, cy + h * uy)
    return tl, tr


def los_vlak_op(theta_l, theta_r, d0_cm):
    """Zoek (alfa, c) waarvoor rand_model() de gemeten randen geeft
    (grof-fijn rooster, kleinste kwadraten). theta_l negatief, theta_r positief,
    al gecorrigeerd met RS_RAND_BIAS_GRAD. Geeft (alfa, c, rms_graden)."""
    def fout(a, c):
        tl, tr = rand_model(a, c, d0_cm)
        if tl is None or tr is None:
            return 1e9
        return (tl - theta_l) ** 2 + (tr - theta_r) ** 2
    beste = (1e18, 0.0, 0.0)
    for a in range(-60, 61, 2):
        for c10 in range(-60, 61, 5):
            e = fout(a, c10 / 10.0)
            if e < beste[0]:
                beste = (e, float(a), c10 / 10.0)
    _, a0, c0 = beste
    for i in range(-20, 21):
        for j in range(-10, 11):
            a = a0 + i * 0.1
            c = c0 + j * 0.05
            e = fout(a, c)
            if e < beste[0]:
                beste = (e, a, c)
    return beste[1], beste[2], math.sqrt(beste[0] / 2.0)


def fles_richting(alfa_deg, c_cm, d0_cm):
    """(draaihoek zodat de middellijn van de kar door het fleshart gaat,
    afstand wielas -> fleshart in cm)."""
    (cx, cy), _, (nx, ny) = _vlak(alfa_deg, c_cm, d0_cm)
    bx = cx + RS_FLES_ACHTER_CM * nx
    by = cy + RS_FLES_ACHTER_CM * ny
    return _theta_naar(bx, by, tx=0.0), math.sqrt(bx * bx + by * by)


def _tof_start_rs():
    _, w, h, c = RS_ROI
    _tof.stop_continuous()
    _tof.set_roi(w, h, c)
    _tof.set_timing_budget_us(RS_BUDGET_US)
    _tof.start_continuous(RS_PERIOD_MS)


def _zoek_rand(richting, d0_mm, bias, log):
    """Draai langzaam in richting (-1 links, +1 rechts) tot de ToF van het
    voorvlak af valt. Geeft de gyrohoek van de rand (midden tussen de laatste
    goede en de eerste foute meting) of None. Draait daarna terug naar 0."""
    yaw = 0.0
    tp = time.ticks_us()
    sr.rotate_deg(richting * RS_MAX_GRAD, RS_SNELHEID_CM_S)
    laatste_goed = 0.0
    fout_teller = 0
    eerste_fout = None
    rand = None
    while sr.busy():
        nu = time.ticks_us()
        yaw += (_gyro() - bias) * time.ticks_diff(nu, tp) * 1e-6
        tp = nu
        if _tof.data_ready():
            mm = _tof.read(blocking=False)
            ok = (_tof.range_status == RANGE_VALID and mm <= d0_mm + RS_SPRONG_MM)
            log.append((richting, yaw, mm if _tof.range_status == RANGE_VALID else -1))
            if ok:
                laatste_goed = yaw
                fout_teller = 0
                eerste_fout = None
            else:
                if eerste_fout is None:
                    eerste_fout = yaw
                fout_teller += 1
                if fout_teller >= RS_N_BEVESTIG:
                    rand = 0.5 * (laatste_goed + eerste_fout)
                    sr.halt()
                    break
        time.sleep_ms(3)
    # wacht kort op stilstand en integreer de uitloop mee
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 300:
        nu = time.ticks_us()
        yaw += (_gyro() - bias) * time.ticks_diff(nu, tp) * 1e-6
        tp = nu
        time.sleep_ms(3)
    terug = sr.rotate_deg_gyro(-yaw, _gyro, speed=3.0, tol_deg=TOL_GRAD, bias=bias)
    print("  rand %s: %s graden (terug: rest %+.2f)"
          % ("links" if richting < 0 else "rechts",
             "%+.1f" % rand if rand is not None else "niet gevonden",
             terug["error"]))
    return rand


def randscan(log_csv="/randscan.csv", label="", eerst="l"):
    """Kar staat ~10 cm (ToF) recht-ish voor de lichtbak, laser/LDR op de lamp.
    Zoekt de linker- en rechterrand van het voorvlak, berekent de scheefstand
    alfa en de draaihoek naar de fles. Beweegt alleen draaiend, niet rijdend.
    eerst = 'l' of 'r': welke rand eerst (bij een richtingswissel kan het
    zwenkwiel schuiven -- gebruiker, 2026-11-29 -- dus beide volgordes testen)."""
    _init()
    _sc.laser_off()
    _tof_start_rs()
    time.sleep_ms(300)
    d0s = []
    for _ in range(12):
        t0 = time.ticks_ms()
        while not _tof.data_ready() and time.ticks_diff(time.ticks_ms(), t0) < 200:
            time.sleep_ms(2)
        mm = _tof.read(blocking=False)
        if _tof.range_status == RANGE_VALID:
            d0s.append(mm)
    if len(d0s) < 5:
        _tof.stop_continuous()
        print("! te weinig geldige ToF-metingen recht vooruit")
        return None
    d0_mm = _mediaan(d0s[2:])
    print("\n=== randscan %s: d0 = %.0f mm ===" % (label, d0_mm))
    bias = _gyro_bias()
    log = []
    if eerst == "r":
        tr = _zoek_rand(+1, d0_mm, bias, log)
        tl = _zoek_rand(-1, d0_mm, bias, log)
    else:
        tl = _zoek_rand(-1, d0_mm, bias, log)
        tr = _zoek_rand(+1, d0_mm, bias, log)
    _tof.stop_continuous()
    try:
        with open(log_csv, "a") as f:
            for r in log:
                f.write("%s,%d,%.2f,%d\n" % (label, r[0], r[1], r[2]))
    except OSError as e:
        print("! log niet geschreven:", e)
    if tl is None or tr is None:
        print("! rand niet gevonden -- staat de kar op ~10 cm, is de bak breed genoeg in beeld?")
        return None
    tl_c = tl + RS_RAND_BIAS_GRAD
    tr_c = tr - RS_RAND_BIAS_GRAD
    d0_cm = d0_mm / 10.0 + RS_D0_OFFSET_CM
    alfa, c, rms = los_vlak_op(tl_c, tr_c, d0_cm)
    t_fles, d_fles = fles_richting(alfa, c, d0_cm)
    m_l, m_r = rand_model(0.0, 0.0, d0_cm)
    print("  d0 = %.1f cm (ToF %.1f + %.1f), randen gemeten %+.1f / %+.1f,"
          " model bij alfa=0 (incl. bias): %+.1f / %+.1f"
          % (d0_cm, d0_mm / 10.0, RS_D0_OFFSET_CM, tl, tr,
             m_l - RS_RAND_BIAS_GRAD, m_r + RS_RAND_BIAS_GRAD))
    print("  -> alfa = %+.1f graden, voorvlak-midden %+.1f cm opzij, rms %.2f graden"
          % (alfa, c, rms))
    print("  -> fles: draai %+.1f graden, wielas -> fleshart %.1f cm"
          % (t_fles, d_fles))
    return dict(d0_mm=d0_mm, theta_l=tl, theta_r=tr, alfa=alfa, c_cm=c,
                rms=rms, fles_theta=t_fles, fles_cm=d_fles)


def help():
    print("""
test_lichtbak_scan -- zie de kop van het bestand voor de opzet.

  roi_test()             welke kleine ROI kijkt omhoog (eenmalig)
  sweep(afstand, alfa)   één positie: draai -%.0f..+%.0f graden, log naar CSV
  reeks()                alle posities: alfa %s, afstand %s cm
  richt(afstand, alfa)   alleen laser aan + plaatsingsinstructie
  lr_meting(afstand, alfa) stilstaand, incl. ROI's links/rechts
  randscan()             op ~10 cm: randen van het voorvlak -> alfa en flesrichting

CSV: %s  (ophalen: mpremote cp :%s .)
""" % (BEREIK_GRAD, BEREIK_GRAD, ALFAS_GRAD, AFSTANDEN_CM, CSV_PAD, CSV_PAD))


print("test_lichtbak_scan geladen. Typ help().")
