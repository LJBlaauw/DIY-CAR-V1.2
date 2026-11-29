from servo_crl import ServoController
import stepper_ramp as stepper   # ldr.scan() gebruikt stepper_ramp; niet mengen met stepper.py (zelfde PIO-SM's)
import ldr_scan_isr as ldr
import time
import rp2
import machine
from vl53l1x import VL53L1X, LONG, RANGE_VALID

# LET OP (2026-09-19): servo_crl.py gebruikt sinds de handmatige kalibratie
# een EIGEN duty-bereik per servo i.p.v. één gedeeld 2,5-12,5%-bereik (zie
# config.json / globale_specificatie_NL.md). Voor de grijper (servo 4, nu
# 3,0-8,6%) komt eenzelfde graden-waarde dus op een ANDERE fysieke opening uit
# dan vóór de kalibratie -- de sc.servo_pos(4, ...)-aanroepen hieronder geven
# dus een andere grijperopening dan voorheen. Geen veiligheidsrisico (de harde
# pct_min/pct_max-klem in servo_crl.py voorkomt dat de grijper buiten
# open/dicht kan gaan), maar de concrete hoek-waarden hieronder zijn nog niet
# opnieuw op een zinvol resultaat gecontroleerd.
sc = ServoController()          # alle servo’s staan meteen op hun rustposities
# Stroomlimiet tijdens positie-aansturing:
sc.servo_cur_limit(200)

# Alles naar rust met volgorde 4 -> 1 -> 2 -> 3, @ 20 °/s:
#sc.servo_rest(1,20)
#sc.servo_rest()
stepper.reset_PIO_distance()
stepper.status()
stepper.disable()
#stepper.status()

# Relatief t.o.v. rust bewegen (nooit onder rust):
sc.servo_pos(2, 30, 20)         # Servo 2 naar rust+30° 20°/sec
stepper.rotate('l',10, 30)		# rotate left, speed= 10cm/sec, distance=30cm
while stepper.busy(): # wacht tot de stepper (rotatie) klaar is
    pass
sc.servo_pos(1, 20, 20)
stepper.mov('b', 5, 10)			# move backwards speed=5cm/sec, distance=10cm
while stepper.busy():
    pass
sc.servo_pos(4, 90, 20)         # grijper: rust+15°
sc.laser_power(10)				# zet laser op 10% output
sc.servo_pos(2, 50, 10);sc.servo_pos(1, 50, 10)
stepper.s1('f',1,10)			# alleen stepper 1 forward 1cm/sec, 10 cm
while stepper.busy():
    pass
sc.laser_power(50)

# sc.servo_cur(100, 60)# current mA, graden/sec
# Stroom-SETPOINT (positie genegeerd voor servo 4):
# sc.servo_cur(100, 60)

sc.servo_pos(4, 60, 20)
stepper.distance()
ldr.attach_stepper_reader(stepper.pio_pos1)
print(ldr.measure_now())
print('start scan')

res = ldr.scan('l', 5.0,
               go_max=True,
               excel=True,
               out_csv="/scan.csv")
print(res)
sc.servo_rest()

# Afstand: sinds 2026-11-25 alleen nog de ToF (de ultrasoon is verwijderd).
i2c0 = machine.I2C(0, scl=machine.Pin(1), sda=machine.Pin(0), freq=400000, timeout=200_000)
tof = VL53L1X(i2c0)
if not tof.init():
    raise RuntimeError("VL53L1X.init() mislukt")
tof.set_distance_mode(LONG)
tof.set_timing_budget_us(33_000)
tof.start_continuous(50)

try:
    while True:
        mm = tof.read()
        if tof.range_status == RANGE_VALID:
            print("Afstand:", f"{mm / 10:.1f} cm", "LDR", (ldr.measure_now()))
        else:
            print("Geen geldige ToF-meting")
        time.sleep_ms(100)
except KeyboardInterrupt:
    tof.stop_continuous()
    print("Gestopt.")



