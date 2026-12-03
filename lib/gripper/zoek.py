# ================================================================
# lib/gripper/zoek.py
#
# Afzetbak zoeken met de ToF: 360 graden rondkijken en het dichtstbijzijnde
# "bakvormige" stuk vinden.
#
# Metingen 2026-12-02 (zoekscan_2026-12-02.csv, globale_specificatie_NL.md,
# lichtbak als stand-in): het volle 16x16-venster met 200 ms timing budget
# ("vol200") ziet de bak betrouwbaar tot ~1 m en net op 1,2 m; in een lege
# ruimte geeft de vloer geen echo's. Een bak verschijnt als een aaneengesloten
# stuk geldige metingen, duidelijk dichterbij dan wat ernaast ligt.
#
# Afspraken over de afzetbak (gebruiker): binnen 1 m van de lichtbak, nooit
# erachter (hooguit haaks ernaast), voorvlak naar de lichtbak. De aanroeper
# geeft via `uitsluiten(theta, afstand)` aan welke richtingen niet mogen (de
# lichtbak zelf, alles achter de lijn van zijn voorvlak).
#
# Assen en tekens als in randscan.py/gegist.py: theta + = naar rechts, t.o.v.
# de kijkrichting van de kar bij het begin van de scan.
# ================================================================

import time

ROI = (16, 16, 199)
BUDGET_US = 200_000
PERIOD_MS = 210
SNELHEID_CM_S = 0.6        # wielsnelheid -> ~5 graden/s (6 metingen over een bak op 1 m)
MAX_AFSTAND_MM = 1250      # verder weg telt niet als kandidaat. Een bak vult maar
                           # een klein deel van het venster, dus de achtergrond
                           # trekt de gemeten afstand omhoog: 82 cm gemeten bij
                           # 75 cm werkelijk (2026-12-02). Op de logs: 1250 vindt
                           # ook de bak op 120 cm en geeft in de lege ruimte geen
                           # vals stuk (muren op 121 cm vallen weg door het
                           # contrast); bij 1300 wel.
MIN_CONTRAST_MM = 250      # binnen CONTRAST_GRAD naast het stuk moet een meting
CONTRAST_GRAD = 10.0       # minstens zoveel verder weg liggen (of ongeldig zijn):
                           # aan de rand loopt de afstand geleidelijk op omdat het
                           # brede venster half bak, half achtergrond ziet
                           # (100 cm: 109 -> 115 -> 121 -> 133 -> 156 cm)
MAX_GAT = 1                # zoveel ongeldige metingen binnen een stuk mag
MIN_METINGEN = 2           # minstens zoveel geldige metingen per stuk


def segmenten(log):
    """log: [(theta_graden, mm)] in draaivolgorde, mm < 0 = ongeldig.
    Geeft stukken [(theta_begin, theta_eind, min_mm, n)] van geldige metingen
    <= MAX_AFSTAND_MM, met hoogstens MAX_GAT ongeldige metingen ertussen, en
    met contrast: de meting direct vóór en na het stuk is ongeldig of minstens
    MIN_CONTRAST_MM verder weg dan het dichtstbijzijnde punt van het stuk --
    niet per se de directe buur, maar ergens binnen CONTRAST_GRAD."""
    def contrast(start, stap, mn, t_rand):
        k = start
        while 0 <= k < n and abs(log[k][0] - t_rand) <= CONTRAST_GRAD:
            m = log[k][1]
            if m <= 0 or m >= mn + MIN_CONTRAST_MM:
                return True
            k += stap
        return k < 0 or k >= n          # rand van de log: niets ernaast
    uit = []
    n = len(log)
    i = 0
    while i < n:
        th, mm = log[i]
        if not (0 < mm <= MAX_AFSTAND_MM):
            i += 1
            continue
        j = i
        laatste = i
        gat = 0
        punten = [mm]
        while j + 1 < n:
            th2, mm2 = log[j + 1]
            if 0 < mm2 <= MAX_AFSTAND_MM:
                punten.append(mm2)
                laatste = j + 1
                gat = 0
            elif mm2 <= 0 and gat < MAX_GAT:
                gat += 1
            else:
                break
            j += 1
        mn = min(punten)
        ok_voor = contrast(i - 1, -1, mn, log[i][0])
        ok_na = contrast(laatste + 1, +1, mn, log[laatste][0])
        if len(punten) >= MIN_METINGEN and ok_voor and ok_na:
            uit.append((log[i][0], log[laatste][0], mn, len(punten)))
        i = laatste + 1
    return uit


def vind_bak(log, uitsluiten=None):
    """Dichtstbijzijnde kandidaat: (theta_midden, afstand_cm) of None.
    uitsluiten(theta, afstand_cm) -> True om een kandidaat over te slaan."""
    beste = None
    for t0, t1, mn, n in segmenten(log):
        theta = 0.5 * (t0 + t1)
        d = mn / 10.0
        if uitsluiten and uitsluiten(theta, d):
            continue
        if beste is None or d < beste[1]:
            beste = (theta, d)
    return beste


def scan(tof, gyro, bias, graden=360.0):
    """Draai `graden` rond (+ = rechts) en log (theta, mm) met het ROI
    vol200. Geeft (log, gedraaid) met gedraaid = de gyro-hoek aan het eind
    (voor het gegist bestek). Laat de ToF GESTOPT achter."""
    import stepper_ramp as sr
    from vl53l1x import RANGE_VALID
    w, h, c = ROI
    tof.stop_continuous()
    tof.set_roi(w, h, c)
    tof.set_timing_budget_us(BUDGET_US)
    tof.start_continuous(PERIOD_MS)
    time.sleep_ms(2 * PERIOD_MS + 50)
    while tof.data_ready():
        tof.read(blocking=False)          # oude/eerste metingen weg
    log = []
    yaw = 0.0
    tp = time.ticks_us()
    sr.rotate_deg(graden, SNELHEID_CM_S)
    try:
        while sr.busy():
            nu = time.ticks_us()
            yaw += (gyro() - bias) * time.ticks_diff(nu, tp) * 1e-6
            tp = nu
            if tof.data_ready():
                mm = tof.read(blocking=False)
                geldig = tof.range_status == RANGE_VALID and mm >= 30
                log.append((yaw, mm if geldig else -1))
            time.sleep_ms(3)
    except sr.Gestopt as e:
        e.gyro = yaw                      # STOP-knop: zover gedraaid
        tof.stop_continuous()
        raise
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < 300:   # uitloop meetellen
        nu = time.ticks_us()
        yaw += (gyro() - bias) * time.ticks_diff(nu, tp) * 1e-6
        tp = nu
        time.sleep_ms(3)
    tof.stop_continuous()
    return log, yaw
