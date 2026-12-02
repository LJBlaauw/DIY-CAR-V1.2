# ================================================================
# lib/stepper/gegist.py
#
# Gegist bestek: positie en koers van de kar bijhouden over een hele missie,
# zodat hij aan het eind in een rechte lijn naar het startpunt terug kan,
# ook na een gebogen (LDR-gestuurde) heenweg en meerdere benen (lichtbak ->
# afzetbak -> start). Aanleiding: missie 2026-11-29 bij alfa -40 graden kwam
# terug op 28 i.p.v. 40 graden op de boog -- de terugrit volgde de omgekeerde
# LAATSTE koers, niet de werkelijk gereden route.
#
# Coördinaten: oorsprong = midden van de wielas bij start(), y = vooruit bij
# start, x = rechts, cm. Koers h in graden, + = naar rechts (zelfde conventie
# als stepper_ramp.rotate_deg en gyro_z_deg_s).
#
# Bronnen:
#   - koers: de GYRO (geïntegreerd, met een bij start gemeten bias). Niet de
#     stappen: bij een richtingswissel slipt het zwenkwiel (gemeten 311-370
#     graden voor een gecommandeerde 360).
#   - afstand: de ODOMETER (stepper_ramp.distance(), signed: achteruit telt
#     negatief, draaien op de plek ~0).
#
# Gebruik:
#   g = Gegist(gyro)            # kar stilstaand: meet de gyro-bias
#   g.start()                   # oorsprong hier (na de LDR-scan: die draait
#                               # alleen op de plek)
#   mv = sr.drive(...)          # Move zet de odometer op 0 ...
#   g.begin_segment()           # ... dus de basis ook
#   while mv.service():
#       g.tick(sr.distance())   # elke lus: gyro integreren + afstand
#   g.tick(sr.distance())
#
#   g.pauze()                   # blokkerende beweging (gyro-draai, creep, ...)
#   r = sr.rotate_deg_gyro(...)
#   g.hervat(sr.distance(), r["gyro"])   # gemeten draaihoek toevoegen
#
#   draai, afstand = g.naar_start()      # om terug te rijden
# ================================================================

import math
import time


def _norm180(a):
    """Hoek naar -180..180 graden."""
    return (a + 180.0) % 360.0 - 180.0


class Gegist:
    def __init__(self, gyro, bias=None, bias_ms=500):
        """gyro: callable in graden/s, + = rechts. bias: gyro-offset in
        graden/s; None = nu `bias_ms` meten (kar moet stilstaan)."""
        self._gyro = gyro
        if bias is None:
            som, n, t0 = 0.0, 0, time.ticks_ms()
            while time.ticks_diff(time.ticks_ms(), t0) < bias_ms:
                som += gyro()
                n += 1
                time.sleep_ms(3)
            bias = som / n
        self.bias = bias
        self.start()

    def start(self, d_nu=0.0):
        """Oorsprong en koers 0 op de huidige plek; d_nu = huidige odometer."""
        self.x = 0.0
        self.y = 0.0
        self.h = 0.0
        self._d = d_nu
        self._t = time.ticks_us()
        self._pauze = False

    # -- tijdens het rijden ------------------------------------------
    def begin_segment(self, d_nu=0.0):
        """Na een nieuwe Move (die de odometer op 0 zet): basis = d_nu.
        Roep vóór de nieuwe Move eerst tick() aan met de eindstand van de
        vorige, anders gaat die laatste afstand verloren."""
        self._d = d_nu
        self._t = time.ticks_us()

    def _rechtuit(self, dd, h_mid):
        r = math.radians(h_mid)
        self.x += dd * math.sin(r)
        self.y += dd * math.cos(r)

    def tick(self, d_nu):
        """Gyro integreren sinds de vorige tick en de afstand sinds de vorige
        tick langs de gemiddelde koers optellen. Vaak aanroepen (elke
        service()-lus, ~10 ms): de gyro wordt alleen op deze momenten gelezen."""
        if self._pauze:
            return
        nu = time.ticks_us()
        dt = time.ticks_diff(nu, self._t) * 1e-6
        self._t = nu
        dh = (self._gyro() - self.bias) * dt
        dd = d_nu - self._d
        self._d = d_nu
        self._rechtuit(dd, self.h + 0.5 * dh)
        self.h += dh

    # -- blokkerende bewegingen ----------------------------------------
    def pauze(self):
        """Vóór een blokkerende beweging die zelf de gyro leest (draaien met
        rotate_deg_gyro, randscan, creep): niet integreren tot hervat()."""
        self._pauze = True

    def hervat(self, d_nu, draai_deg=0.0):
        """Na de blokkerende beweging: de afstand sinds pauze() rechtuit langs
        de huidige koers (een creep), dan de GEMETEN draaihoek erbij (bv.
        rotate_deg_gyro(...)["gyro"]). Een draai op de plek verandert de
        odometer nauwelijks, dus beide in één aanroep kan ook."""
        self._rechtuit(d_nu - self._d, self.h)
        self.h += draai_deg
        self._d = d_nu
        self._t = time.ticks_us()
        self._pauze = False

    # -- terug naar de oorsprong ----------------------------------------
    def naar_punt(self, x, y):
        """(draai_graden, afstand_cm): eerst zoveel draaien (+ = rechts), dan
        zoveel rechtuit rijden om met het midden van de wielas op (x, y) uit
        te komen."""
        dx = x - self.x
        dy = y - self.y
        afstand = math.sqrt(dx * dx + dy * dy)
        if afstand < 0.1:
            return 0.0, 0.0
        richting = math.degrees(math.atan2(dx, dy))
        return _norm180(richting - self.h), afstand

    def naar_start(self):
        """(draai_graden, afstand_cm) terug naar de oorsprong."""
        return self.naar_punt(0.0, 0.0)

    def wereld(self, voor_cm, rechts_cm=0.0):
        """Punt dat nu `voor_cm` vóór en `rechts_cm` rechts van het midden van
        de wielas ligt, in wereld-coördinaten (x, y)."""
        r = math.radians(self.h)
        s, c = math.sin(r), math.cos(r)
        return (self.x + voor_cm * s + rechts_cm * c,
                self.y + voor_cm * c - rechts_cm * s)

    def naar_beginkoers(self):
        """Draaihoek (+ = rechts) om weer in de beginrichting te kijken."""
        return _norm180(-self.h)

    def __repr__(self):
        return "Gegist(x=%.1f cm, y=%.1f cm, koers=%.1f graden)" % (self.x, self.y, self.h)
