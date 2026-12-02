# ================================================================
# tests/test_gegist.py
#
# Hardwaretest van lib/stepper/gegist.py (gegist bestek): rij een vaste
# route met rechte stukken en gyro-draaien, rij dan op gegist bestek in
# een rechte lijn terug naar het startpunt en draai terug naar de
# beginrichting. Meet daarna met de hand hoe ver de ToF-voorkant van het
# startmerk af staat (en hoeveel graden scheef).
#
# Route (past in ~1,2 m vrije ruimte rondom het startpunt):
#   40 cm vooruit, +90 graden, 30 cm vooruit, -135 graden, 30 cm vooruit,
#   10 cm achteruit, en dan terug.
#
# Gebruik (REPL of mpremote exec):
#   import sys; sys.path.append('/tests')
#   import test_gegist as t; t.route()
# ================================================================

import time
import machine
import stepper_ramp as sr
from icm20948 import ICM20948, load_mag_calibration
from gegist import Gegist

SNELHEID_CM_S = 10.0
DRAAI_CM_S = 5.0             # rotate_deg_gyro: zo getest (2026-10-21)
LAATSTE_BEEN_CM = 15.0       # terugrit in twee benen: tot zo ver van de start,
                             # dan opnieuw rekenen voor het laatste stuk
ROUTE = (("rij", 40), ("draai", 90), ("rij", 30), ("draai", -135),
         ("rij", 30), ("rij", -10))

_gyro = None


def _init():
    global _gyro
    if _gyro is None:
        i2c1 = machine.I2C(1, scl=machine.Pin(11), sda=machine.Pin(10), freq=400000)
        _gyro = sr.gyro_z_deg_s(ICM20948(i2c1, **load_mag_calibration()))
    return _gyro


def rij(g, cm, snelheid=SNELHEID_CM_S):
    """Rechtuit (cm < 0 = achteruit), met gegist bestek in de lus."""
    if abs(cm) < 0.05:
        return
    mv = sr.drive(abs(cm), snelheid, forward=cm > 0)
    g.begin_segment(sr.distance())
    while mv.service():
        g.tick(sr.distance())
        time.sleep_ms(sr.SLICE_MS // 2)
    while sr.busy():
        g.tick(sr.distance())
        time.sleep_ms(5)
    g.tick(sr.distance())


def draai(g, graden):
    """Gyro-gestuurde draai op de plek; de GEMETEN hoek gaat het bestek in."""
    if abs(graden) < 0.3:
        return
    g.pauze()
    r = sr.rotate_deg_gyro(graden, g._gyro, speed=DRAAI_CM_S, tol_deg=0.3, bias=g.bias)
    g.hervat(sr.distance(), r["gyro"])


def terug_naar_start(g):
    """Twee benen rechtuit naar de oorsprong, dan terug naar de beginkoers."""
    hoek, afstand = g.naar_start()
    print("terug: draai %+.1f graden, %.1f cm" % (hoek, afstand))
    draai(g, hoek)
    rij(g, max(0.0, afstand - LAATSTE_BEEN_CM))
    hoek, afstand = g.naar_start()
    print("laatste been: draai %+.1f graden, %.1f cm" % (hoek, afstand))
    draai(g, hoek)
    rij(g, afstand)
    hoek = g.naar_beginkoers()
    print("naar beginkoers: draai %+.1f graden" % hoek)
    draai(g, hoek)


def route(stappen=ROUTE):
    gyro = _init()
    g = Gegist(gyro)                 # kar stilstaand: bias meten
    print("start, gyro-bias %.4f graden/s" % g.bias)
    for soort, waarde in stappen:
        if soort == "rij":
            rij(g, waarde)
        else:
            draai(g, waarde)
        print("  na %s %+d: %s" % (soort, waarde, g))
    terug_naar_start(g)
    print("eind (volgens het bestek):", g)
    return g
