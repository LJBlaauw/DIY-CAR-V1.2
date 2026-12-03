# servo_ctrl.py
# RP2350 MicroPython
# - Servos: 1 (GPIO2), 2 (GPIO3), 3 (GPIO4), 4 (GPIO22)
# - Laser-PWM op GPIO15 via BS170 MOSFET
# - PWM-tick via GPIO5 (INPUT, RISING), fysiek verbinden met PWM van servo1 (GPIO2)
# - Mapping servo: PER SERVO 0° -> pct_min[nr] duty, 180° -> pct_max[nr] duty
#   (handmatig gekalibreerd, zie CONFIG_PATH hieronder en globale_specificatie_NL.md)
# - Per-servo rustposities in duty-% staan in `rest_pct`; initieel gelijk aan
#   pct_min (dus rust = 0°), maar los aanpasbaar via set_rest_pct() zonder de
#   onderliggende graden<->duty-mapping (en dus de HUIDIGE fysieke positie) te
#   verstoren.
# - Bij __init__ direct alle servo's naar hun rustpositie
# - servo_pos() is RELATIEF t.o.v. rust en nooit onder rust
# - Servo4: stroom-SETPOINT (PI) én stroom-LIMIT; stroommeting op ADC2 (GPIO28) + EMA filter
# - servo_rest() zonder argument: geordend 4 -> 1 -> 2 -> 3, allemaal @ 20 °/s
#
# Let op:
#   * Verbind GPIO2 (servo1 PWM) met GPIO5 (INPUT met PULL_DOWN) voor de 50 Hz "tick".
#   * Laser via low-side MOSFET (GPIO15 -> gate, 100R in serie). Laser en Pico GND gemeenschappelijk.
#   * Laser-PWM deelt slice met servo's: frequentie altijd 50 Hz (set_laser_freq() is no-op).
#
# WAAROM RISING EN NIET FALLING
# ------------------------------
# De PWM-hardware zet de uitgang hoog bij de teller-wrap (periodegrens) en
# laag zodra de teller de duty-waarde passeert. De RISING edge ligt dus altijd
# exact op de vaste 20 ms-periodegrens, ONGEACHT de gecommandeerde hoek; de
# FALLING edge (het pulseinde) verschuift met de duty cycle, dus met de
# servohoek. Voor iets dat op een vaste fase t.o.v. een 50Hz-klok moet
# triggeren (zie attach_tick_callback() hieronder, gebruikt door
# lib/LDR/ldr_scan_isr.py om op een vaste fase t.o.v. de 100Hz-netrimpel te
# samplen) is de rising edge daarom de enige bruikbare keuze. Verandert niets
# aan de servo-timing zelf: update_all() rekent met een vaste _dt = 20 ms, niet
# met de werkelijke flanktijd.
#
from machine import Pin, PWM, ADC
import micropython
import time

# --- Handmatige kalibratie (2026-09-19) ---
# rest_pct = duty% bij 0 graden ("thuis"); max_pct = duty% bij 180 graden
# (gemeten uiterste van de slag). Servo4 is de grijper: rest_pct = maximaal
# open (ook de rustpositie), max_pct = maximaal dicht. HORIZONTAL_PCT is een
# extra, losse referentiepositie voor servo1 (arm horizontaal gestrekt) - zit
# NIET in de graden-mapping, puur ter documentatie/toekomstig gebruik.
#
# Bron: config.json ("servo"-sectie), met deze waarden als fallback als dat
# bestand ontbreekt of niet leesbaar is (zie te_doen_NL.md, kalibratiesessie).
CONFIG_PATH = "config.json"
DEFAULT_REST_PCT = {1: 3.08, 2: 2.6, 4: 3.0}
DEFAULT_MAX_PCT  = {1: 13.0, 2: 13.0, 4: 8.6}
DEFAULT_HORIZONTAL_PCT = {1: 12.5}


def _load_servo_config():
    """Lees de "servo"-sectie uit config.json. Geeft {} terug (-> defaults
    hierboven) als het bestand ontbreekt, corrupt is, of geen servo-sectie
    heeft; dit mag nooit een crash bij het opstarten veroorzaken."""
    try:
        import json
        with open(CONFIG_PATH) as f:
            cfg = json.load(f)
        return cfg.get("servo", {})
    except Exception:
        return {}


# Bewegingssnelheden (graden/s) voor de missie en de webserver, ook uit de
# "servo"-sectie van config.json. J1+J2 (arm) altijd samen met dezelfde
# snelheid; de grijper apart.
DEFAULT_ARM_SNELHEID_GRAD_S = 90.0
DEFAULT_GRIJPER_SNELHEID_GRAD_S = 20.0
_snel_cfg = _load_servo_config()
ARM_SNELHEID_GRAD_S = float(_snel_cfg.get("arm_snelheid_grad_s",
                                          DEFAULT_ARM_SNELHEID_GRAD_S))
GRIJPER_SNELHEID_GRAD_S = float(_snel_cfg.get("grijper_snelheid_grad_s",
                                              DEFAULT_GRIJPER_SNELHEID_GRAD_S))
del _snel_cfg


class ServoController:
    def __init__(self, irq_gpio=5):
        # --- Servo pin mapping (PWM outputs) ---
        self.servo_pins = {1: 2, 2: 3, 4: 22}  # GPIO2, GPIO3, GPIO5 (servo3 is laser geworden)

        # --- PWM/mapping ---
        self.pwm_freq = 50           # 50 Hz
        self._dt = 0.020             # 20 ms per tick (aanname bij PWM flank)
        self.min_deg, self.max_deg = 0.0, 180.0
        self._u16_per_pct = 65535.0 / 100.0

        # --- Duty (%) mapping, PER SERVO: 0°->pct_min[nr], 180°->pct_max[nr] ---
        # pct_min/pct_max zijn de STABIELE kalibratiegrenzen (hardware-uiterste
        # van de slag); ze veranderen NIET via set_rest_pct(). Zou dat wel zo
        # zijn, dan verschuift de graden<->duty-mapping onder een servo die op
        # dat moment ergens anders dan rust staat, en maakt update_all() bij de
        # eerstvolgende tick een ongewilde fysieke sprong met dezelfde
        # opgeslagen pos_deg. rest_pct is daarom een BEWUST aparte, wel vrij
        # aanpasbare dict (begint gelijk aan pct_min, dus rust = 0°).
        _cfg = _load_servo_config()
        self.pct_min = {}
        self.pct_max = {}
        self.horizontal_pct = dict(DEFAULT_HORIZONTAL_PCT)
        self.rest_pct = {}
        for nr in (1, 2, 4):
            entry = _cfg.get(str(nr), {})
            self.pct_min[nr] = float(entry.get("rest_pct", DEFAULT_REST_PCT[nr]))
            self.pct_max[nr] = float(entry.get("max_pct", DEFAULT_MAX_PCT[nr]))
            self.rest_pct[nr] = self.pct_min[nr]
            if "horizontal_pct" in entry:
                self.horizontal_pct[nr] = float(entry["horizontal_pct"])

        # --- Servo4: stroommeting (ADC2 = GPIO28) ---
        self.adc_servo4 = ADC(2)
        self.vref = 3.3
        self.adc_max = 65535.0
        self.shunt = 0.1     # ohm
        self.gain = 13.0     # niet-inverterend: 1 + 47 kOhm / 3,9 kOhm = 13,05
        # extra software-EMA op stroom
        self.ema_alpha = 0.2
        self.i_filt_mA = 0.0

        # --- PI voor SETPOINT-modus (stroom) ---
        self.Kp = 0.10
        self.Ki = 0.01           # klassieke "per tick" integratie (eerste versie)
        self.deadband = 20.0     # mA
        self.integral = 0.0
        self.mA_to_deg = 1.0 / 100.0  # 100 mA ≈ 1°

        # --- PI-LIMITER voor LIMIT-modus (positie blijft leidend) ---
        self.LKp = 0.05
        self.LKi_s = 0.3         # [1/s] -> vermenigvuldigd met dt
        self.limit_deadband = 30.0  # mA
        self.limit_integral = 0.0
        self.limit_int_clamp = 6000.0  # mA·s

        # --- Servo-objecten: direct op RUST bij init ---
        self.servos = {}
        for nr, gpio in self.servo_pins.items():
            pwm = PWM(Pin(gpio, Pin.OUT))
            pwm.freq(self.pwm_freq)

            rest_pct = self.rest_pct[nr]
            rest_deg = self._pct_to_deg(nr, rest_pct)

            state = {
                "pwm": pwm,
                "target_deg": rest_deg,  # doel = rust
                "pos_deg": rest_deg,     # actuele pos = rust
                "speed": 60.0,           # default °/s
                "cur_target": None,      # SETPOINT-modus (mA)
                "cur_limit": None,       # LIMIT-modus (mA)
            }
            self.servos[nr] = state
            pwm.duty_u16(self._pct_to_u16(nr, rest_pct))  # direct naar rust

        # --- Laser PWM op GPIO4 (deelt slice met servo's) ---
        self.laser_pin = 15
        self.laser_pwm = PWM(Pin(self.laser_pin, Pin.OUT))
        self.laser_pwm.freq(self.pwm_freq)  # MOET gelijk zijn aan servo's (zelfde slice)
        self.laser_power(0.0)               # start uit

        # --- Tick via externe PWM op GPIO5 (input, default irq_gpio) ---
        self._tick_cb = None    # optionele externe hard-IRQ-callback, zie attach_tick_callback()
        self._irq_pin = Pin(int(irq_gpio), Pin.IN, Pin.PULL_DOWN)
        self._irq_pin.irq(trigger=Pin.IRQ_RISING, handler=self._pwm_irq)

    # ---------- Publieke API: tick-callback (voor externe fase-gesynchroniseerde sampling) ----------
    def attach_tick_callback(self, fn):
        """Registreer een functie die VANUIT DE HARDE PWM-IRQ wordt aangeroepen,
        op elke rising edge van servo1's 50Hz-PWM (dus op een vaste fase t.o.v.
        de 100Hz-netrimpel, zie de uitleg bovenaan dit bestand).

        `fn` draait in hard-IRQ-context: geen allocaties, geen blokkerende
        calls (sleep, print, file-io), en mag geen exception laten ontsnappen
        (die wordt hier stilzwijgend geslikt om de servo-update niet te
        breken). Bedoeld voor bv. lib/LDR/ldr_scan_isr.py's `_sync_tick()` via
        `start_synced_sampling()` — geen ADC/percentage-kennis hier, dat blijft
        in de LDR-module.

        `fn=None` ontkoppelt weer.
        """
        self._tick_cb = fn if callable(fn) else None

    # ---------- Publieke API: Servo ----------
    def servo_pos(self, nr, graden, graden_per_sec=60.0):
        """
        RELATIEF t.o.v. rustpositie. Onder rust NIET toegestaan (clamp).
        Voorbeeld: servo_pos(1, 30) -> ga naar (rust_1 + 30°).
        """
        s = self.servos[nr]
        rest_deg = self._pct_to_deg(nr, self.rest_pct[nr])
        rel = float(graden)
        if rel < 0:
            rel = 0.0
        target_abs = self._clamp_deg(rest_deg + rel)
        s["target_deg"] = target_abs
        s["speed"] = float(graden_per_sec)

    def servo_rest(self, nr=None, graden_per_sec=20.0):
        """
        - nr = None  -> 4 eerst, dan 1+2 GELIJKTIJDIG, dan 3, allemaal @ 20 °/s.
        - nr = 1,2,4 -> alleen die servo naar rust @ opgegeven snelheid.

        J1/J2 gelijktijdig: zie de botsingsrandvoorwaarden bij `tests/test_servo.py`
        -- "J1 rust + J2 weg" botst op het controlbord, "J1 weg + J2 rust" botst
        op de ultrasoon (2026-10-31, hardwaretest). Een van beide eerst laten
        uitlopen is dus in BEIDE richtingen onveilig; alleen gelijktijdig is veilig.
        """
        if nr is not None:
            self._set_rest_target(nr, graden_per_sec)
            return

        def _wacht(sid):
            t0 = time.ticks_ms()
            while not self._at_target(sid, tol_deg=1.0):
                if time.ticks_diff(time.ticks_ms(), t0) > 5000:  # 5 s safety
                    break
                time.sleep_ms(10)

        if 4 in self.servos:
            self._set_rest_target(4, 20.0)
            _wacht(4)

        # 1 en 2 GELIJKTIJDIG starten, dan allebei afwachten.
        for sid in (1, 2):
            if sid in self.servos:
                self._set_rest_target(sid, 20.0)
        for sid in (1, 2):
            if sid in self.servos:
                _wacht(sid)

        if 3 in self.servos:
            self._set_rest_target(3, 20.0)
            _wacht(3)

    def set_rest_pct(self, nr, pct):
        """Stel rustpositie (in % duty) per servo in, geklemd tussen
        pct_min[nr] en pct_max[nr] (de kalibratiegrenzen van díe servo).
        Verandert alleen waar "rust" naartoe wijst, NIET de graden<->duty-
        mapping zelf -- de huidige fysieke positie van de servo blijft dus
        ongemoeid totdat er expliciet naar rust bewogen wordt."""
        self.rest_pct[nr] = self._clamp_pct(nr, pct)

    # SETPOINT-modus (exclusief met LIMIT)
    def servo_cur(self, mA, graden_per_sec=60.0):
        """Regel servo 4 op ingestelde stroom (mA); positie wordt genegeerd door PI."""
        s = self.servos[4]
        s["cur_limit"] = None
        s["cur_target"] = float(mA)
        s["speed"] = float(graden_per_sec)
        self.integral = 0.0

    def stop_cur(self):
        """Zet stroom-SETPOINT uit voor servo 4 (PI uit, integrator reset)."""
        s = self.servos[4]
        s["cur_target"] = None
        self.integral = 0.0

    # LIMIT-modus (exclusief met SETPOINT)
    def servo_cur_limit(self, mA):
        """Schakel LIMIT-modus in op servo 4 met nieuwe limiet (reset limiter-integrator)."""
        s = self.servos[4]
        s["cur_target"] = None
        s["cur_limit"] = float(mA)
        self.limit_integral = 0.0

    def update_cur_limit(self, mA, reset_integrator=False):
        """
        Pas de stroomlimiet aan tijdens runtime (zonder of met reset van limiter-integrator).
        Default: geen reset.
        """
        s = self.servos[4]
        s["cur_target"] = None
        s["cur_limit"] = float(mA)
        if reset_integrator:
            self.limit_integral = 0.0

    def clear_cur_limit(self):
        """Schakel LIMIT-modus uit voor servo 4."""
        s = self.servos[4]
        s["cur_limit"] = None
        self.limit_integral = 0.0

    # ---------- Publieke API: Laser ----------
    def laser_power(self, percent):
        """
        Stel laser-vermogen in via duty-cycle (0..100%). PWM deelt slice met servo's -> 50 Hz.
        Gebruik MOSFET low-side, niet direct aan GPIO hangen.
        """
        if percent < 0.0: percent = 0.0
        if percent > 100.0: percent = 100.0
        duty = int((percent / 100.0) * 65535)
        self.laser_pwm.duty_u16(duty)

    def laser_off(self):
        self.laser_power(0.0)

    def set_laser_freq(self, hz):
        """No-op: laser deelt PWM-slice met servo's en moet dezelfde freq houden (50 Hz)."""
        return

    # ---------- Opruimen ----------
    def close(self):
        try:
            self._irq_pin.irq(handler=None)
        except:
            pass
        for s in self.servos.values():
            try:
                s["pwm"].deinit()
            except:
                pass
        try:
            self.laser_pwm.deinit()
        except:
            pass

    # ---------- IRQ → scheduled update ----------
    def _pwm_irq(self, pin):
        # Eerst de externe tick-callback (bv. LDR-sampling), VOORDAT we iets
        # schedulen: micropython.schedule() zelf kost al een beetje tijd, en
        # het hele nut van deze callback is dat hij zo dicht mogelijk op de
        # fysieke rising edge zit (vaste fase t.o.v. de 100Hz-netrimpel).
        cb = self._tick_cb
        if cb is not None:
            try:
                cb()
            except Exception:
                pass
        try:
            micropython.schedule(self._scheduled_update, 0)
        except Exception:
            self.update_all(None)

    def _scheduled_update(self, _):
        self.update_all(None)

    # ---------- Kernupdate ----------
    def update_all(self, _t):
        # één keer per tick stroom lezen & filteren (servo 4)
        raw = self.adc_servo4.read_u16()
        i_meas = self.adc_to_current_mA(raw)
        self.i_filt_mA = (1 - self.ema_alpha) * self.i_filt_mA + self.ema_alpha * i_meas

        for nr, s in self.servos.items():
            pos = s["pos_deg"]
            target = s["target_deg"]

            if nr == 4:
                # --- SETPOINT-modus: PI op stroom ---
                if s["cur_target"] is not None:
                    err = s["cur_target"] - self.i_filt_mA
                    if abs(err) < self.deadband:
                        err = 0.0
                    self.integral += err  # "per tick" integratie
                    correction_mA = self.Kp * err + self.Ki * self.integral
                    target = self._clamp_deg(pos + correction_mA * self.mA_to_deg)

                # --- LIMIT-modus: positie leidend, begrenzen boven limiet ---
                elif s["cur_limit"] is not None:
                    over = self.i_filt_mA - s["cur_limit"]
                    if over > self.limit_deadband:
                        self.limit_integral += over * self._dt  # Ki op 1/s
                        if self.limit_integral > self.limit_int_clamp:
                            self.limit_integral = self.limit_int_clamp
                        lim_out = self.LKp * over + self.LKi_s * self.limit_integral
                        bias_deg = lim_out * self.mA_to_deg
                        if target > pos:
                            target = max(pos, target - bias_deg)
                    else:
                        # onder limiet: integrator langzaam ontladen
                        self.limit_integral *= 0.9

            # --- Snelheidsbeperking (ramp) ---
            step = s["speed"] * self._dt
            if step > 0:
                delta = target - pos
                if   delta >  step: new_pos = pos + step
                elif delta < -step: new_pos = pos - step
                else:               new_pos = target
            else:
                new_pos = pos

            s["pos_deg"] = new_pos
            s["pwm"].duty_u16(self._pct_to_u16(nr, self._deg_to_pct(nr, new_pos)))

    # ---------- Helpers ----------
    # pct_min/pct_max hieronder zijn PER SERVO (zie __init__): elke servo heeft
    # zijn eigen gekalibreerde duty-bereik, dus elke helper die met % rekent
    # heeft `nr` nodig om te weten welk bereik van toepassing is.
    def _clamp_deg(self, d):
        return self.min_deg if d < self.min_deg else self.max_deg if d > self.max_deg else d

    def _clamp_pct(self, nr, p):
        lo, hi = self.pct_min[nr], self.pct_max[nr]
        if p < lo: return lo
        if p > hi: return hi
        return p

    def _deg_to_pct(self, nr, deg):
        deg = self._clamp_deg(deg)
        lo, hi = self.pct_min[nr], self.pct_max[nr]
        pct = lo + (deg / 180.0) * (hi - lo)
        return self._clamp_pct(nr, pct)

    def _pct_to_deg(self, nr, pct):
        pct = self._clamp_pct(nr, pct)
        lo, hi = self.pct_min[nr], self.pct_max[nr]
        return 180.0 * ((pct - lo) / (hi - lo))

    def _pct_to_u16(self, nr, pct):
        return int(self._clamp_pct(nr, pct) * self._u16_per_pct)

    def _set_rest_target(self, nr, speed_deg_s):
        s = self.servos[nr]
        rest_deg = self._pct_to_deg(nr, self.rest_pct[nr])
        s["target_deg"] = self._clamp_deg(rest_deg)
        s["speed"] = float(speed_deg_s)

    def _at_target(self, nr, tol_deg=1.0):
        s = self.servos[nr]
        return abs(s["pos_deg"] - s["target_deg"]) <= tol_deg

    def adc_to_current_mA(self, raw_u16):
        v = (raw_u16 / self.adc_max) * self.vref
        i_a = v / (self.shunt * self.gain)
        return i_a * 1000.0
