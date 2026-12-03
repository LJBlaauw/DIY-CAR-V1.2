# ================================================================
# tests/test_autodrive.py
#
# Echte autonome missie (opvolger van tests/test_drive.py, dat een
# gevalideerde integratietest/simulatie blijft -- geen echt voorwerp nodig,
# vaste grijphoek). Dit script pakt een ECHT voorwerp:
#
#   1) Scan 370 graden, richt de kar op de lichtbron (null-seek), laser aan.
#   2) Rij naar de lichtbron, met LDR+gyro-bijsturing (koers) en een
#      obstakelstop op de ToF (sinds 2026-11-25 de enige afstandssensor; de
#      ultrasoon is verwijderd). Twee fasen: volle snelheid tot VERTRAAG_CM
#      (ToF-venster 16x16), dan LANGZAAM_CM_S tot STOP_CM (klein venster
#      "onder"), met een vangnet (zie _cruise_fase()). Daarna een stilstaande
#      fijnpositionering (fijnpositioneren() hieronder, zelfde patroon als
#      lib/gripper/approach.finetune() maar met een eigen, empirisch
#      gecorrigeerd doel -- zie FIJNPOSITIE_CORRECTIE_CM) naar de grijpafstand.
#   2c) Randscan (lib/gripper/randscan.py): links/rechts draaien tot de ToF
#      van het voorvlak af valt; daaruit de scheefstand van de bak en de
#      richting naar de fles. Draai daarheen en corrigeer de afstand.
#   3) Pak het voorwerp: arm uitklappen (J1+J2 gelijktijdig naar ARM_REIK_GRAD,
#      schuift vanzelf over het voorwerp heen) en de grijper sluiten op
#      STROOMREGELING (SETPOINT-modus, regelt door naar dicht totdat de
#      ingestelde stroom bereikt is) i.p.v. een berekende hoek voor een
#      aangenomen breedte -- vergevender bij een onbekende/afwijkende
#      objectbreedte (zie grijp_dicht() voor de geschiedenis van drie
#      eerdere, verworpen aanpakken), dan arm terugtrekken.
#   4) Rij terug naar het startpunt op GEGIST BESTEK (lib/stepper/gegist.py):
#      de positie en koers worden vanaf het einde van de LDR-scan bijgehouden
#      (gyro + odometer), dus de kar rijdt in een rechte lijn terug, ook na een
#      gebogen heenweg en de richtdraai van stap 2c, en draait daarna terug
#      naar de beginkoers (de richting waarin hij na de scan stond).
#   5) Strek de arm en open de grijper.
#
# Tijdens de hele rit toont de OLED (I2C0, GPIO0/1) vijf regels:
#   1: huidige stap ("1 scan" .. "5 open")
#   2: ToF-afstand "T= xx.x" in cm (ToF op dezelfde I2C0-bus als de OLED,
#      net als in tests/test_TOF.py)
#   3: LDR A/B als relatieve verlichtingssterkte (E ~ R^(-1/GAMMA), 0-100%
#      genormaliseerd; geen absolute lux) "LRa= xx% LRb= xx%"
#   4: stepper-modus+snelheid+afstand van het huidige segment
#      "MF xx.x cm/s xxxcm" (MF=vooruit, MB=achteruit, MR=rotatie, MS=sturen)
#   5: servo's, graden t.o.v. rust "S=xxx E=xxx G=xxx"
#      (S=schouder/J1, E=elleboog/J2, G=grijper/J10)
#   6: gemeten grijperstroom (sc.i_filt_mA, servo 4) "I_grijp=xxxxmA"
#
# BOTSINGSRANDVOORWAARDE (zie tests/test_servo.py en lib/servo/servo_crl.py):
# J1 (schouder) en J2 (elleboog) MOETEN altijd GELIJKTIJDIG bewegen, nooit de
# ene eerst laten uitlopen -- anders botst het op het controlbord (en
# vroeger ook op de inmiddels verwijderde ultrasoonsensor). Alle
# arm-bewegingen hieronder gaan daarom via sc.servo_pos
# op 1 en 2 in dezelfde instructie, gevolgd door wacht_arm_klaar() op beide.
#
# Vereist: GPIO2 -> GPIO5 fysiek verbonden (servo-PWM-tick, voor read_synced()
# en de LDR-fase-sync). Zie lib/servo/servo_crl.py.
#
# HARDWAREGESCHIEDENIS (nieuw t.o.v. test_drive.py, 2026-11-12): meerdere
# volledige missies gedraaid, met een echt flesje (kunststof, diameter 4,5cm,
# OBJECT_W_CM bewust op de standaard 6,0cm gelaten). Obstakelstop
# (ultrasoon+ToF-fusie), kompas-terugrit en de algehele missiestructuur
# werkten steeds foutloos. Drie echte fouten gevonden en gefixt:
#   - ARM_REIK_GRAD=20 (uit test_drive.py overgenomen, daar nooit tegen een
#     echt voorwerp geverifieerd) bracht de vingertop geometrisch maar 1,8cm
#     voor de ultrasoon i.p.v. de benodigde ~12,4cm -- nu 170.
#   - FIJNPOSITIE_CORRECTIE_CM=1.0: de fijnpositionering kwam zonder deze
#     correctie herhaaldelijk ~0,5-1cm buiten venster uit (te ver van het
#     voorwerp). MET de correctie: "OK" bij herhaling (10,72cm en 11,37cm
#     gemeten, beide binnen venster). Waarom finetune()/fijnpositioneren()
#     niet vanzelf convergeerde is niet verder uitgezocht -- hier alleen met
#     een offset omzeild.
#   - grijp_dicht(): drie verworpen pogingen (zie de toelichting bij de
#     GRIJP_*-constanten hieronder) voordat STROOMREGELING met een hogere
#     doelstroom (400mA) en wachten-op-stabilisatie werd gekozen. Nog NIET
#     op hardware getest.
# De stroomsensor (ADC2/GPIO28, servo 4) is apart geverifieerd met
# tests/test_grijpstroom.py: de versterkingsformule klopt exact met een
# gemeten datapunt (1488,4 mA bij volledig dichtknijpen tegen het flesje,
# ADC2=38425), en het analoge RC-filter (Sallen-Key, ~812 Hz afkap) is veel
# sneller dan het software-EMA-filter -- dat laatste domineert de reactietijd.
# ================================================================

import time
import math
import machine
from machine import ADC
from ssd1306 import SSD1306_I2C

import stepper_ramp as sr
import ldr_scan_isr as ldr
import approach
import randscan as rs
import zoek
from gegist import Gegist
import servo_crl
from servo_crl import ServoController
from icm20948 import ICM20948, load_mag_calibration
from vl53l1x import VL53L1X, LONG, RANGE_VALID
import geometry as geo

# ---------------- Instellingen ----------------
SCAN_RICHTING = 'l'
SCAN_SNELHEID_CM_S = 5.0

# Nu > 1 m toegestaan: de daadwerkelijke stop gebeurt op de ToF (zie
# _cruise_fase() hieronder), dit is alleen de bovengrens/het "geef niet op"-
# plafond als er nergens een object gevonden wordt.
CRUISE_AFSTAND_CM = 300.0
CRUISE_SNELHEID_CM_S = sr.V_MAX_CM_S

# Arm- en grijpersnelheid uit config.json (servo_crl). Geschiedenis: 20 ->
# 180 graden/s (2026-12-02, de arm slingerde), -> 90 (2026-12-03: het
# slingeren kwam vooral door stroomloze wielmotoren; in de missie staan die
# altijd bekrachtigd). J1 en J2 bewegen altijd samen met dezelfde snelheid.
ARM_SNELHEID_GRAD_S = servo_crl.ARM_SNELHEID_GRAD_S
GRIJPER_SNELHEID_GRAD_S = servo_crl.GRIJPER_SNELHEID_GRAD_S
ARM_REIK_GRAD = 170.0              # schouder+elleboog GELIJKTIJDIG naar deze hoek vanaf
                                   # rust om te pakken. Was 20.0 (klakkeloos overgenomen uit
                                   # test_drive.py, waar het nooit tegen een echt voorwerp
                                   # geverifieerd kon worden -- gesimuleerd). HARDWARE-FOUT
                                   # GEVONDEN 2026-11-12: geo.vingertop_cm(theta, theta) laat
                                   # zien dat bij gelijktijdig bewegen de vingertop x=1,8cm
                                   # haalt bij 20 graden, tegen het doel van ~12,4cm (STOP_CM)
                                   # -- veel te kort, de arm moest bijna volledig strekken om
                                   # het voorwerp te raken (gebruiker, visueel bevestigd).
                                   # LET OP: over het hele 0-180-bereik komt de vingertop met
                                   # deze gelijktijdige beweging NOOIT lager dan ~13,7cm boven
                                   # de grond (geo.vingertop_cm()); 170 graden (x=16,1cm,
                                   # z=15,0cm) werkt dus alleen voor een voorwerp van
                                   # ongeveer die hoogte, niet voor iets vlak op de grond.
                                   # Eerste schatting op basis van gebruikersobservatie, nog
                                   # verder te verfijnen.
ARM_DRAAG_GRAD = 20.0              # armstand (J1 = J2, t.o.v. rust) tijdens het rijden
                                   # MET de fles. Was 170 - 160 = 10 graden: daarbij liep
                                   # de fles net tegen de arm aan (gebruiker, 2026-11-29).
                                   # Helemaal naar rust kan dus niet met een fles erin.
ARM_STREK_GRAD = 180.0             # volledig gestrekt voor stap 5

# Grip: SETPOINT-modus (servo_cur()) -- de PI stuurt continu bij richting
# dicht totdat de gemeten stroom de ingestelde GRIJP_STROOM_MA nadert, en
# stopt daar vanzelf (gebruiker, 2026-11-12: "naar 180 graden en regelen op
# de ingestelde stroom; als deze behaald is kan het voorwerp opgepakt
# worden"). Geschiedenis van eerdere, VERWORPEN pogingen (alle 2026-11-12):
#   1. SETPOINT op 150mA, vaste duur 3s: stopte al bij 58-59 graden -- maar
#      dat was nog met de FOUTE ARM_REIK_GRAD=20 (zie boven), dus de grijper
#      sloot toen waarschijnlijk in VRIJE LUCHT, niet tegen het voorwerp. De
#      150mA kwam kennelijk al uit pure mechanische wrijving van het
#      vierstangenmechanisme, niet uit objectcontact.
#   2. Positie-modus, direct doel 180, ingebouwde LIMIT-modus als
#      bescherming: GEVAARLIJK TRAAG. Doorgerekend: die regelaar se
#      correctie haalt pas na ~0,2-0,3s de normale stapgrootte in; tegen een
#      MEEGEVEND voorwerp (het testflesje) bleef positie/doel bovendien
#      eindeloos langzaam naar elkaar toe kruipen zonder ooit (binnen de
#      servo-timeout) strak te convergeren.
#   3. Kleine stapjes (2 graden) met een eigen, snel stroomdrempel-per-stap
#      (200mA): stopte veel te vroeg (18 graden) -- een opstartstroom-piek
#      (stiction vanuit stilstand) bleek al boven de drempel te komen, ruim
#      voordat de kaken ook maar in de buurt van het voorwerp komen.
# Deze (vierde) versie gebruikt dus WEL de SETPOINT-regelaar, maar met een
# hogere, beter onderbouwde doelstroom. EERST geprobeerd: wachten tot de
# positie stabiliseert (aanname: dat betekent "de interne PI is klaar").
# GEVAARLIJK GEBLEKEN (hardwaretest 2026-11-12): servo_crl.py's SETPOINT-
# modus heeft GEEN anti-windup op zijn integrator. Tijdens de eerste, vrije
# sluitfase (voordat de kaken het voorwerp raken) blijft de stroomfout lang
# groot, dus de integrator loopt fors op; zodra er dan echt weerstand komt,
# schiet de aangestuurde positie (en dus de stroom) ver door het doel heen
# voordat de regelaar terugveert. Waargenomen: 1644mA bij een doel van
# 400mA (geen zichtbare schade, maar duidelijk meer dan bedoeld) -- en de
# positie "stabiliseerde" braaf rond dat te hoge niveau, dus de stabilisatie-
# check op POSITIE ving dit helemaal niet op. Nu dus: de STROOM zelf
# rechtstreeks bewaken, elke 100ms, met een harde veiligheidsgrens.
GRIJP_STROOM_MA = 400.0            # doelstroom voor een stevige greep. Eerste
                                   # schatting tussen de losse mechanische
                                   # wrijvingsstroom (~150mA) en de volledig-
                                   # dichtgeknepen waarde (1488mA gemeten met
                                   # test_grijpstroom.py) -- nog niet op
                                   # hardware geverifieerd.
GRIJP_STROOM_VEILIGHEID_MA = 900.0 # harde noodgrens, ruim onder de waargenomen
                                   # 1644mA-overshoot maar met marge boven het
                                   # doel voor een normale, iets hogere afronding.
                                   # Eerste schatting.
GRIJP_MAX_DUUR_MS = 10000          # veiligheidslimiet; stopt hoe dan ook
GRIJP_MISGREEP_MARGE_GRAD = 8.0    # eindhoek dicht bij 180 (volledig dicht zonder
                                   # dat de stroom de doelwaarde al raakte) =
                                   # waarschijnlijk niets gegrepen

# Obstakelstop tijdens de cruise (stap 2), alleen op de ToF. Afstanden zijn
# t.o.v. de voorkant van de ToF (lib/gripper/geometry.py, sinds 2026-11-25).
STOP_CM = geo.STOP_DIST_CM

# ToF-vensters. Snelle EN langzame fase: het volle 16x16-venster (groot bereik,
# 33 ms; 'onder' zag een scheve bak op ~35 cm niet betrouwbaar, 2026-12-02).
# Fijnpositionering (stilstaand): het kleine venster "onder" (4x4, ST-tabel
# rij 3 kolom 8 = SPAD 195, kijkt iets omlaag, dus minder kans op de fles);
# tegen het voorvlak van de lichtbak gemeten 15,3/20,0/31,3 cm bij werkelijk
# 15,3/20,3/30,3 cm -> rond de grijpafstand geen correctie nodig. Kleine
# vensters hebben 100 ms timing budget nodig.
TOF_ROI_VOL = (16, 16, 199)
TOF_BUDGET_VOL_US = 33_000
TOF_PERIOD_VOL_MS = 50
TOF_ROI_ONDER = (4, 4, 195)
TOF_BUDGET_KLEIN_US = 100_000
TOF_PERIOD_KLEIN_MS = 110
# Vertraging van de ToF tijdens het rijden (midden van de meting t.o.v. het
# uitlezen). Rit 2026-11-24 met het kleine venster: bij 19 cm/s liep de ToF
# 4-5 cm achter op de ultrasoon -> ~100 ms. Het volle venster integreert
# korter (33 ms); 50 ms is een ruime schatting (te groot = iets te vroeg stoppen).
TOF_LATENTIE_VOL_S = 0.05
TOF_LATENTIE_KLEIN_S = 0.10
TOF_MAX_LEEFTIJD_MS = 400          # oudere ToF-waarde telt niet voor de obstakelstop
TOF_MIN_MM = 30                    # kortere "geldige" metingen zijn onzin: de eerste
                                   # meting na een vensterwissel gaf 0 mm met status
                                   # geldig (droge test 2026-11-29)
TOF_WEGGOOI = 3                    # zoveel metingen na een vensterwissel negeren
                                   # (was 2: missie 2026-12-02 kreeg daarna nog een
                                   # onzinmeting van 13,3 cm bij een bak op 88 cm)
TOF_BEVESTIG = 2                   # drempel pas na zoveel opeenvolgende nieuwe metingen
VERTRAAG_CM = 40.0                 # vanaf hier langzaam verder
LANGZAAM_CM_S = 8.0                # (minder ToF-vertraging in cm, rustiger koers)

# Vangnet in de langzame fase. De eerste ToF-only-rit (2026-11-24, toen nog
# zonder vangnet) reed de lichtbak omver; daarna was de ultrasoon het vangnet.
# Die is nu weg, dus:
#   1. harde afstandsgrens: de langzame fase rijdt nooit verder dan
#      (gemeten afstand bij het vertragen - STOP_CM + VANGNET_MARGE_CM);
#   2. geen geldige ToF-meting gedurende VANGNET_GEEN_TOF_MS -> stoppen en de
#      missie afbreken (niet grijpen).
VANGNET_MARGE_CM = 2.0
VANGNET_GEEN_TOF_MS = 500
# Ook in de snelle fase (2026-12-03: kar reed op 60 cm recht op de lichtbak
# af en duwde hem weg, "geen bak gevonden binnen 300 cm" -- er kwam blijkbaar
# geen geldige ToF-meting binnen). Ruimer dan in de langzame fase: op ~1,2 m
# valt het volle venster af en toe weg.
VANGNET_GEEN_TOF_SNEL_MS = 1000
# En een harde grens die niet van metingen ONDERWEG afhangt: vlak voor de
# snelle fase stilstaand de afstand meten en nooit verder rijden dan
# (beginafstand - VERTRAAG_CM + STARTGRENS_MARGE_CM). Ook toen de ultrasoon er
# nog was, is de lichtbak een keer weggeduwd -- de oorzaak lijkt dus niet in
# de sensor te zitten. Ziet de ToF bij de start niets, dan geen grens.
STARTGRENS_MARGE_CM = 5.0

# Randscan (stap 2c) na de fijnpositionering. Uitzetten om de missie zonder
# te vergelijken: import test_autodrive as a; a.RANDSCAN = False; a.main()
RANDSCAN = True
RANDSCAN_LOG = "/randscan.csv"

# Afzetbak (stap 4): tweede, identieke bak zonder lamp, binnen 1 m van de
# lichtbak, nooit erachter, voorvlak naar de lichtbak (gebruiker, 2026-12-02).
# De kar zoekt hem vanaf een punt ZOEKPUNT_CM vóór de lichtbak op de loodlijn
# door het voorvlak: daarvandaan ligt het hele zoekgebied binnen ~1,1 m, en
# de ToF (vol200) ziet een bak betrouwbaar tot ~1 m (lib/gripper/zoek.py).
AFZETTEN = True
ZOEKPUNT_CM = 40.0
LICHTBAK_STRAAL_CM = 20.0          # kandidaten zo dicht bij het lichtbak-midden = de lichtbak
ACHTER_MARGE_CM = 10.0             # kandidaten zo ver achter het lichtbak-voorvlak overslaan
AFZET_MARGE_CM = 20.0              # snelle fase max (gevonden afstand + marge)
HERRICHT_GRAD = 25.0               # bij ~40 cm: scan van -25 tot +25 graden, opnieuw richten

# Fijnpositionering (stap 2b): lib/gripper/approach.finetune() rekent zelf een
# doelafstand uit (geometry.stop_dist_cm()) en staat geen eigen doel toe. De
# eerste twee hardwaretests (2026-11-12) kwamen BEIDE ~0,5-1cm BUITEN VENSTER
# uit (te ver van het voorwerp, niet te dichtbij) -- gebruiker: "de kar kan
# ongeveer een cm meer naar voren". Daarom hier een eigen fijnpositionerings-
# functie (zelfde patroon als finetune(), zie fijnpositioneren() hieronder)
# met een expliciete correctie op het berekende doel. Eerste schatting.
FIJNPOSITIE_CORRECTIE_CM = 1.0

# LDR-weergave als relatieve VERLICHTINGSSTERKTE (niet spanning, niet de
# interne log-weerstandschaal): R ~ E^-GAMMA (ldr.GAMMA, config.json sectie
# "ldr", gemeten 2026-11-01 met tests/test_ldr_beam.py), dus E ~ R^(-1/GAMMA).
# Hergebruikt ldr._adc_to_res_ohm() voor de ADC->weerstand-stap; alleen de
# machtswet en de normalisatie naar 0..100% (tussen LDR_R_MIN_OHM en
# LDR_R_MAX_OHM) komen erbij.
LDR_PIN_A = 26
LDR_PIN_B = 27
_adc_ldr_a = ADC(LDR_PIN_A)
_adc_ldr_b = ADC(LDR_PIN_B)
_E_REL_MIN = ldr.LDR_R_MAX_OHM ** (-1.0 / ldr.GAMMA)   # bij donker (R max) -> laagste E
_E_REL_MAX = ldr.LDR_R_MIN_OHM ** (-1.0 / ldr.GAMMA)   # bij fel licht (R min) -> hoogste E


def _ldr_licht_pct(raw_u16):
    r_ohm = ldr._adc_to_res_ohm(raw_u16)
    e_rel = r_ohm ** (-1.0 / ldr.GAMMA)
    pct = 100.0 * (e_rel - _E_REL_MIN) / (_E_REL_MAX - _E_REL_MIN)
    if pct < 0.0:
        pct = 0.0
    if pct > 100.0:
        pct = 100.0
    return pct

# De kar draait om de wielas, niet om de ToF aan de voorkant. Het zwenkwiel
# zit 150mm ACHTER de wielas (zie globale_specificatie_NL.md -> Afmetingen),
# de ToF zit maar ~36mm VOOR de as (gemeten 2026-11-23; de eerdere "~80mm" =
# 230mm totale lengte - 150mm was fout). Bij een 180-graden-draai op de plek beschrijft de achterkant van de
# kar dus een veel grotere boog dan de voorkant bij het stoppen gebruikt --
# met de breedte van de kar erbij (de hoeken steken nog verder uit) is de
# marge bij STOP_DIST_CM te klein en stoot de achterkant de lichtbron om.
# Ruim geschatte, nog niet op hardware geverifieerde marge -- controleer en
# stel bij als de achterkant nog te dicht langs het voorwerp zwaait.
TERUG_VOOR_DRAAIEN_CM = 15.0

TOLERANTIE_GRAD = 1.0
SERVO_TIMEOUT_MS = 12000

# Terugrit op gegist bestek (stap 4): rechtuit in twee benen (eerst tot
# TERUG_LAATSTE_BEEN_CM van de start, dan opnieuw rekenen), zoals getest met
# tests/test_gegist.py (2026-12-02: ~1,4 cm van het startmerk na ~2,4 m).
TERUG_SNELHEID_CM_S = 10.0
TERUG_LAATSTE_BEEN_CM = 15.0
DRAAI_SNELHEID_CM_S = 5.0          # rotate_deg_gyro: zo getest (2026-10-21)


# ---------------- OLED / ToF (gedeeld) ----------------
# `oled`/`tof`/`_tof_ok` zijn hier GEEN module-aanmaak meer (dat zou bij
# "import test_autodrive" vanuit tests/test_webserver_rc.py een TWEEDE
# I2C(0,...)/VL53L1X-object op dezelfde bus/sensor aanmaken, naast de bus die
# de webserver zelf al beheert). Standalone gebruik (mpremote run) maakt ze
# zelf aan via _init_own_hardware() (aangeroepen vanuit main()); een
# aanroeper die de bus al zelf beheert geeft zijn EIGEN objecten door via
# set_hardware() (zie tests/test_webserver_rc.py, cmd "autodrive").
oled = None
tof = None
_tof_ok = False
_tof_last_cm = None
_tof_last_ms = 0
_tof_last_dist = 0.0      # sr.distance() op het moment van uitlezen
_tof_v_cm_s = 0.0         # rijsnelheid tussen de laatste twee ToF-metingen
_tof_latentie_s = TOF_LATENTIE_VOL_S   # hoort bij het actieve venster, zie _tof_roi()
_tof_weggooi = 0                       # nog te negeren metingen na een vensterwissel


def set_hardware(oled_obj, tof_obj, tof_ok):
    """Hergebruik AL BESTAANDE OLED/ToF-objecten (bv. van tests/
    test_webserver_rc.py) i.p.v. ze hier opnieuw aan te maken. oled_obj mag
    None zijn (geen display beschikbaar); update_display() slaat de OLED-
    tekening dan over."""
    global oled, tof, _tof_ok
    oled = oled_obj
    tof = tof_obj
    _tof_ok = tof_ok


def _init_own_hardware():
    """Standalone-gebruik (mpremote run): eigen I2C0 + OLED + ToF aanmaken."""
    global oled, tof, _tof_ok
    i2c_oled = machine.I2C(0, scl=machine.Pin(1), sda=machine.Pin(0),
                           freq=400000, timeout=200_000)
    oled = SSD1306_I2C(128, 64, i2c_oled)
    tof = VL53L1X(i2c_oled)
    _tof_ok = tof.init()
    if _tof_ok:
        tof.set_distance_mode(LONG)
        tof.set_timing_budget_us(TOF_BUDGET_VOL_US)
        tof.start_continuous(TOF_PERIOD_VOL_MS)
    else:
        print("! VL53L1X.init() mislukt -- zonder ToF kan de missie niet rijden")

# ---------------- Gedeelde status voor het display ----------------
_stap_tekst = "0 start"
_mode_label = "MF"
_mode_snelheid = 0.0


_stap_t0 = 0


def _zet_stap(tekst):
    global _stap_tekst, _stap_t0
    _stap_tekst = tekst
    _stap_t0 = time.ticks_ms()


def _zet_mode(label, snelheid_cm_s):
    global _mode_label, _mode_snelheid
    _mode_label = label
    _mode_snelheid = snelheid_cm_s


def _servo_graden(sc, nr):
    s = sc.servos[nr]
    rest_deg = sc._pct_to_deg(nr, sc.rest_pct[nr])
    return s["pos_deg"] - rest_deg


_tof_n_geldig = 0         # diagnose (cruise-log): geldige/ongeldige metingen
_tof_n_ongeldig = 0
_tof_laatste_fout = None  # (range_status, mm) van de laatste ongeldige


def update_display(sc):
    global _tof_last_cm, _tof_last_ms, _tof_last_dist, _tof_v_cm_s, _tof_weggooi
    global _tof_n_geldig, _tof_n_ongeldig, _tof_laatste_fout
    if _tof_ok and tof.data_ready():
        mm = tof.read(blocking=False)
        if _tof_weggooi > 0:
            _tof_weggooi -= 1
        elif not (tof.range_status == RANGE_VALID and mm >= TOF_MIN_MM):
            _tof_n_ongeldig += 1
            _tof_laatste_fout = (tof.range_status, mm)
        else:
            _tof_n_geldig += 1
            nu = time.ticks_ms()
            dist = sr.distance()
            if _tof_last_cm is not None:
                dt = time.ticks_diff(nu, _tof_last_ms)
                if dt > 0:
                    _tof_v_cm_s = max(0.0, (dist - _tof_last_dist) * 1000.0 / dt)
            _tof_last_cm = mm / 10.0
            _tof_last_ms = nu
            _tof_last_dist = dist

    if oled is None:
        return   # geen display beschikbaar (gedeeld gebruik, zie set_hardware())

    tof_txt = "%5.1f" % _tof_last_cm if _tof_last_cm is not None else " ----"

    pa = _ldr_licht_pct(_adc_ldr_a.read_u16())
    pb = _ldr_licht_pct(_adc_ldr_b.read_u16())

    afstand = sr.distance()
    # Zonder "cm/s"-tekst: met CRUISE_AFSTAND_CM=300 (i.p.v. 100 in test_drive.py)
    # kan de afstand nu 3 cijfers worden, en "MF 19.1 cm/s 300cm" (19 tekens)
    # paste al niet meer op de 128px/16-tekens-brede regel.
    regel4 = "%s %4.1f %3dcm" % (_mode_label, _mode_snelheid, round(afstand))

    s_s = _servo_graden(sc, 1)
    s_e = _servo_graden(sc, 2)
    s_g = _servo_graden(sc, 4)
    # Zonder "="-tekens: met hoeken tot 170 graden paste "S=170 E=170 G=170"
    # (18 tekens) niet meer op de 128px/16-tekens-brede regel -- de G-waarde
    # viel van het scherm af. "S170 E170 G170" (14 tekens) past ruim.
    regel5 = "S%3d E%3d G%3d" % (round(s_s), round(s_e), round(s_g))
    regel6 = "I_grijp=%5.0fmA" % sc.i_filt_mA

    oled.fill(0)
    oled.text(_stap_tekst, 0, 0)
    oled.text("T=%s cm" % tof_txt, 0, 10)
    # Zonder "="-tekens: "LRa=100% LRb=100%" (17 tekens) kon bij felle
    # verlichting (100%) ook al over de 16-tekens-breedte heen gaan.
    oled.text("LRa%3d%% LRb%3d%%" % (round(pa), round(pb)), 0, 20)
    oled.text(regel4, 0, 30)
    oled.text(regel5, 0, 40)
    oled.text(regel6, 0, 50)
    oled.show()


def _tof_gecompenseerd():
    """ToF-afstand NU (cm t.o.v. de voorkant van de ToF): de laatst gelezen
    waarde min wat de kar sindsdien reed (odometer) en min v * de vertraging
    van het actieve venster (de meting is het gemiddelde over het timing
    budget). None als er geen recente meting is. Aanleiding: rit 2026-11-24
    liep de ToF bij 19 cm/s 4-5 cm achter op de ultrasoon."""
    if _tof_last_cm is None or time.ticks_diff(
            time.ticks_ms(), _tof_last_ms) > TOF_MAX_LEEFTIJD_MS:
        return None
    gereden = sr.distance() - _tof_last_dist
    return _tof_last_cm - gereden - _tof_v_cm_s * _tof_latentie_s


_tof_actief = None        # (roi, budget) van het lopende venster


def _tof_roi(roi, budget_us, period_ms, latentie_s):
    global _tof_latentie_s, _tof_last_cm, _tof_weggooi, _tof_actief
    if _tof_actief == (roi, budget_us):
        return                     # al actief: niet herstarten (elke herstart
                                   # geeft eerst een paar onzinmetingen)
    _tof_actief = (roi, budget_us)
    w, h, c = roi
    tof.stop_continuous()
    tof.set_roi(w, h, c)
    tof.set_timing_budget_us(budget_us)
    tof.start_continuous(period_ms)
    _tof_latentie_s = latentie_s
    _tof_last_cm = None            # oude waarde hoort bij het vorige venster
    _tof_weggooi = TOF_WEGGOOI


def _tof_gestopt():
    """Na randscan/zoek (die de ToF zelf instellen en stoppen)."""
    global _tof_actief
    _tof_actief = None


def _tof_vol():
    _tof_roi(TOF_ROI_VOL, TOF_BUDGET_VOL_US, TOF_PERIOD_VOL_MS, TOF_LATENTIE_VOL_S)


def _tof_onder():
    _tof_roi(TOF_ROI_ONDER, TOF_BUDGET_KLEIN_US, TOF_PERIOD_KLEIN_MS, TOF_LATENTIE_KLEIN_S)


def tof_read_cm(timeout_ms=400):
    """Eén VERSE ToF-meting als (cm, status), zelfde vorm als de vroegere
    ultrasoon.read_cm(), voor fijnpositioneren(). Wacht op een nieuwe meting,
    dus opeenvolgende aanroepen zijn onafhankelijk. Slaat na een vensterwissel
    eerst TOF_WEGGOOI metingen over."""
    global _tof_weggooi
    while True:
        t0 = time.ticks_ms()
        while not tof.data_ready():
            if time.ticks_diff(time.ticks_ms(), t0) > timeout_ms:
                return None, 'timeout'
            time.sleep_ms(2)
        mm = tof.read(blocking=False)
        if _tof_weggooi > 0:
            _tof_weggooi -= 1
            continue
        if tof.range_status != RANGE_VALID or mm < TOF_MIN_MM:
            return None, 'ongeldig'
        return mm / 10.0, 'ok'


# ---------------- Servo-hulpfuncties (botsingsveilig, zie kop) ----------------
def wacht_arm_klaar(sc, duur_timeout_ms=SERVO_TIMEOUT_MS):
    """Wacht tot J1 EN J2 allebei hun doel bereikt hebben, met doorlopende
    display-updates. Nooit de ene servo apart laten uitlopen (botsingsrisico)."""
    t0 = time.ticks_ms()
    s1 = sc.servos[1]
    s2 = sc.servos[2]
    while (abs(s1["pos_deg"] - s1["target_deg"]) > TOLERANTIE_GRAD or
           abs(s2["pos_deg"] - s2["target_deg"]) > TOLERANTIE_GRAD):
        sr.controleer_stop()
        if time.ticks_diff(time.ticks_ms(), t0) > duur_timeout_ms:
            print("! Arm (J1/J2) timeout: doel niet bereikt binnen %d ms" % duur_timeout_ms)
            break
        update_display(sc)
        time.sleep_ms(50)
    update_display(sc)


def wacht_servo_klaar(sc, nr, duur_timeout_ms=SERVO_TIMEOUT_MS):
    t0 = time.ticks_ms()
    s = sc.servos[nr]
    while abs(s["pos_deg"] - s["target_deg"]) > TOLERANTIE_GRAD:
        sr.controleer_stop()
        if time.ticks_diff(time.ticks_ms(), t0) > duur_timeout_ms:
            print("! Servo %d timeout: doel niet bereikt binnen %d ms" % (nr, duur_timeout_ms))
            break
        update_display(sc)
        time.sleep_ms(50)
    update_display(sc)


def arm_naar(sc, graden, snelheid=ARM_SNELHEID_GRAD_S):
    """J1 en J2 GELIJKTIJDIG naar `graden` (relatief t.o.v. rust)."""
    sc.servo_pos(1, graden, snelheid)
    sc.servo_pos(2, graden, snelheid)
    wacht_arm_klaar(sc)


_g = None                 # gegist bestek (Gegist), gezet in missie() na de LDR-scan


def _kruip(cm, snelheid=2.0):
    """Kleine, exacte rechte correctie (stepper_ramp.creep), blokkerend, met
    het gegist bestek erbij (pauze/hervat: creep zet de odometer niet op 0)."""
    if _g:
        _g.pauze()
    try:
        sr.creep(cm, snelheid)
        while sr.busy():
            pass
    finally:
        if _g:
            _g.hervat(sr.distance())      # ook bij een STOP: wat al gekropen is


def fijnpositioneren(read_cm, doel_cm, tol_cm=0.1, pogingen=3, speed_cm_s=2.0, n_meet=8):
    """Zelfde patroon als lib/gripper/approach.finetune() (stilstaand
    meten + stepper_ramp.creep() tot binnen tol_cm), maar met een ZELF
    opgegeven doelafstand i.p.v. de door geometry.stop_dist_cm() berekende --
    zie FIJNPOSITIE_CORRECTIE_CM hierboven voor waarom. Geeft (gemeten, doel,
    gelukt) terug; "gelukt" toetst tegen hetzelfde grip-venster als
    finetune(), ook met de correctie erop toegepast."""
    d = None
    for _ in range(max(1, int(pogingen))):
        d = approach.mean_dist_cm(read_cm, n_meet)
        if d is None:
            return None, doel_cm, False
        fout = d - doel_cm
        if abs(fout) <= tol_cm:
            break
        _kruip(fout, speed_cm_s)
    else:
        d = approach.mean_dist_cm(read_cm, n_meet)
        if d is None:
            return None, doel_cm, False

    lo, hi = geo.grip_window_cm(geo.OBJECT_W_CM)
    lo -= FIJNPOSITIE_CORRECTIE_CM
    hi -= FIJNPOSITIE_CORRECTIE_CM
    gelukt = lo <= d <= hi + tol_cm
    print("fijnpositioneren: gemeten %.2f cm, doel %.2f cm, venster %.2f-%.2f -> %s"
          % (d, doel_cm, lo, hi, "OK" if gelukt else "BUITEN VENSTER"))
    return d, doel_cm, gelukt


def grijp_dicht(sc, mA=GRIJP_STROOM_MA, snelheid=GRIJPER_SNELHEID_GRAD_S):
    """Sluit de grijper op STROOMREGELING (SETPOINT-modus, servo_cur()
    houdt 'm continu richting dicht sturend), maar bewaakt de stroom ZELF
    elke 100ms i.p.v. te wachten tot de interne PI "klaar" lijkt (zie de
    geschiedenis bij de constanten hierboven -- positie-stabilisatie bleek
    een overshoot tot 1644mA niet te detecteren, omdat servo_crl.py's
    SETPOINT-modus geen anti-windup op zijn integrator heeft). Stopt zodra
    de gemeten stroom het doel (mA) OF de harde veiligheidsgrens
    (GRIJP_STROOM_VEILIGHEID_MA) bereikt.

    Geeft (eindhoek_graden, waarschijnlijk_gelukt) terug. "Waarschijnlijk
    gelukt" is een ruwe heuristiek (eindhoek dicht bij 180 = volledig dicht
    zonder dat de stroom het doel raakte = waarschijnlijk niets gegrepen),
    geen harde garantie -- er is geen echte krachtsensor, alleen de
    servostroom.
    """
    sc.servo_cur(mA, snelheid)
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < GRIJP_MAX_DUUR_MS:
        sr.controleer_stop()
        update_display(sc)
        time.sleep_ms(100)
        if sc.i_filt_mA >= GRIJP_STROOM_VEILIGHEID_MA:
            print("! Stroom-veiligheidsgrens %.0f mA bereikt (doel was %.0f mA) -- stoppen"
                  % (sc.i_filt_mA, mA))
            break
        if sc.i_filt_mA >= mA:
            break
    sc.stop_cur()
    # BUG GEVONDEN EN GEFIXT (2026-11-12): stop_cur() bevriest target_deg niet.
    # Die bleef op de laatst door de PI berekende waarde staan (kan AFWIJKEN
    # van de huidige positie, bv. net terugregelend na een stroom-overshoot),
    # en de gewone snelheidsramp (speed blijft actief) liep daarna gewoon door
    # naar die verouderde target -- waargenomen: de grijper dreef over een
    # paar seconden geleidelijk helemaal open (naar 0 graden), los van elke
    # andere actie. Hier expliciet bevriezen op de HUIDIGE positie.
    sc.servos[4]["target_deg"] = sc.servos[4]["pos_deg"]
    eind_deg = _servo_graden(sc, 4)
    misgreep = eind_deg > (180.0 - GRIJP_MISGREEP_MARGE_GRAD)
    print("grijpen (stroomregeling, doel %.0f mA): eindhoek=%.1f graden, I=%.0f mA%s"
          % (mA, eind_deg, sc.i_filt_mA,
             "  [WAARSCHUWING: mogelijk MISGREEP, weinig weerstand gevoeld]"
             if misgreep else ""))
    return eind_deg, not misgreep


# ---------------- Missie (herbruikbaar: ook aangeroepen vanuit tests/
# test_webserver_rc.py, cmd "autodrive", met de daar AL bestaande sc/sensor/
# tof -- zie set_hardware() hierboven. BLOKKEREND, zelfde bewust aanvaarde
# tradeoff als ldr.scan() in dat bestand: tijdens de hele missie bevriezen
# telemetrie EN de STOP-knop daar, zie de kop van test_webserver_rc.py) ----
def _cruise_fase(sc, dist_cm, snelheid, hc, drempel_cm, vangnet_ms):
    """Rij max dist_cm met LDR+gyro-koers, rem af (mv.finish()) zodra de
    (gecompenseerde) ToF-afstand <= drempel_cm, of als er vangnet_ms lang
    geen geldige ToF-meting is.
    Geeft (gereden_cm, reden) met reden 'drempel', 'geen_tof' of 'einde'."""
    global _tof_last_cm, _tof_n_geldig, _tof_n_ongeldig
    _tof_last_cm = None          # odometer start opnieuw bij 0 (nieuwe Move)
    _tof_n_geldig = _tof_n_ongeldig = 0
    sr.reset_PIO_distance()
    mv = sr.drive(dist_cm, snelheid, correction=hc)
    if _g:
        _g.begin_segment(sr.distance())
    reden = "einde"
    t_start = time.ticks_ms()
    t_log = t_start
    onder_drempel = 0              # opeenvolgende NIEUWE metingen <= drempel
    gezien_ms = None
    while mv.service():
        if _g:
            _g.tick(sr.distance())
        update_display(sc)   # ZET VOOR de obstakelcheck: ververst _tof_last_cm
        if reden == "einde":
            d = _tof_gecompenseerd()
            nu = time.ticks_ms()
            if time.ticks_diff(nu, t_log) >= 200:
                t_log = nu
                print("cruise %5.1f cm: tof=%s comp=%s (v=%.1f) geldig %d ongeldig %d %s"
                      % (sr.distance(), _tof_last_cm, d, _tof_v_cm_s,
                         _tof_n_geldig, _tof_n_ongeldig, _tof_laatste_fout))
            if _tof_last_cm is not None and _tof_last_ms != gezien_ms:
                gezien_ms = _tof_last_ms           # een nieuwe meting
                if d is not None and d <= drempel_cm:
                    onder_drempel += 1
                else:
                    onder_drempel = 0
            if onder_drempel >= TOF_BEVESTIG:
                print("Obstakel: %.1f cm <= %.1f cm (%dx bevestigd)"
                      % (d, drempel_cm, onder_drempel))
                mv.finish()
                reden = "drempel"
            else:
                laatst = _tof_last_ms if _tof_last_cm is not None else t_start
                if time.ticks_diff(laatst, t_start) < 0:
                    laatst = t_start
                if time.ticks_diff(nu, laatst) > vangnet_ms:
                    print("! VANGNET: %d ms geen geldige ToF-meting -- stoppen"
                          % time.ticks_diff(nu, laatst))
                    mv.finish()
                    reden = "geen_tof"
        time.sleep_ms(sr.SLICE_MS // 2)
    _rij_uitlopen()
    update_display(sc)
    return sr.distance(), reden


def _rij_uitlopen():
    """Na service() == False: wacht tot de motoren echt stilstaan en tel de
    laatste stappen mee in het gegist bestek."""
    while sr.busy():
        if _g:
            _g.tick(sr.distance())
        time.sleep_ms(5)
    if _g:
        _g.tick(sr.distance())


def _draai(graden, gyro_rate, snelheid=3.0):
    """Gyro-gestuurde draai; geeft de werkelijk gedraaide hoek (gyro) en zet
    die in het gegist bestek."""
    if abs(graden) < 0.3:
        return 0.0
    if _g:
        _g.pauze()
    try:
        r = sr.rotate_deg_gyro(graden, gyro_rate, speed=snelheid, tol_deg=0.3,
                               bias=_g.bias if _g else None)
    except sr.Gestopt as e:
        if _g:
            _g.hervat(sr.distance(), e.gyro)   # STOP: zover gedraaid
        raise
    if _g:
        _g.hervat(sr.distance(), r["gyro"])
    return r["gyro"]


def _rij_recht(sc, cm, snelheid):
    """Rechtuit zonder koersregeling (cm < 0 = achteruit), met het gegist
    bestek in de lus: een kleine koersafwijking wordt zo gewoon gevolgd."""
    if abs(cm) < 0.05:
        return
    mv = sr.drive(abs(cm), snelheid, forward=cm > 0)
    if _g:
        _g.begin_segment(sr.distance())
    while mv.service():
        if _g:
            _g.tick(sr.distance())
        update_display(sc)
        time.sleep_ms(sr.SLICE_MS // 2)
    _rij_uitlopen()
    update_display(sc)


def _norm180(a):
    return (a + 180.0) % 360.0 - 180.0


def _randscan_en_richten(gyro_rate, doel_fijn, d_fijn):
    """Randscan, dan naar de fles (of de afzetplek) draaien en de afstand
    corrigeren zodat het fleshart op dezelfde afstand ligt als bij een rechte
    bak na de fijnpositionering (ToF op doel_fijn van het voorvlak, fles
    FLES_ACHTER_CM daarachter), op de as van de grijper (geo.GRIJPER_X_CM).
    Mislukt de randscan, dan alleen de kleine draai voor de grijper-offset
    bij een rechte bak.

    Geeft de ligging van de bak in wereld-coördinaten (gegist bestek):
    (x_midden_voorvlak, y_midden_voorvlak, koers_loodlijn_het_vlak_in).

    De absolute afstand van de randscan (ROI m4 + D0_OFFSET_CM) is minder
    nauwkeurig dan die van de fijnpositionering (ROI "onder"): eerste missie
    2026-11-29 gaf D = 12,2 cm tegen 11,74 cm gemeten, en dus 0,53 cm onnodig
    naar voren bij een rechte bak. Daarom wordt fles_cm gecorrigeerd met het
    verschil D_randscan - d_fijn (d_fijn = de gemeten afstand na het
    fijnpositioneren); de randscan bepaalt zo alleen de richting en de
    verschuiving t.o.v. die stand."""
    doel_as_fles = rs.TOF_Y_CM + doel_fijn + rs.FLES_ACHTER_CM
    d_vlak = d_fijn if d_fijn is not None else doel_fijn
    res = None
    if RANDSCAN:
        _g.pauze()
        try:
            res = rs.scan(tof, gyro_rate, log_csv=RANDSCAN_LOG, label="missie",
                          grijper_x=geo.GRIJPER_X_CM)
        finally:
            _g.hervat(sr.distance(), rs.netto_draai)   # ook bij een STOP
        _tof_gestopt()
        _tof_onder()
        if res is None:
            print("! randscan mislukt -- alleen de grijper-offset corrigeren")
    alfa = res["alfa"] if res else 0.0
    c = res["c_cm"] if res else 0.0
    (mx, my), _, _ = rs.vlak(alfa, c, d_vlak)
    bx, by = _g.wereld(my, mx)
    bak = (bx, by, _g.h + alfa)
    print("    bak: voorvlak-midden (%.1f, %.1f) cm, loodlijn %.1f graden" % bak)
    if res is None:
        hoek = rs.theta_naar(0.0, doel_as_fles, tx=geo.GRIJPER_X_CM)
        print("--- richten (rechte bak aangenomen): draai %+.1f graden ---" % hoek)
        _draai(hoek, gyro_rate)
        return bak
    fles_cm = res["fles_cm"]
    if d_fijn is not None:
        fles_cm -= res["d_cm"] - d_fijn
    rijden = fles_cm - doel_as_fles
    print("--- richten: draai %+.1f graden, dan %+.2f cm ---"
          % (res["fles_theta"], rijden))
    _draai(res["fles_theta"], gyro_rate)
    _kruip(rijden)
    return bak


def _zoekscan(gyro_rate, graden):
    """zoek.scan() met het gegist bestek erbij, ook bij een STOP."""
    _g.pauze()
    try:
        log, gedraaid = zoek.scan(tof, gyro_rate, _g.bias, graden=graden)
    except sr.Gestopt as e:
        _g.hervat(sr.distance(), e.gyro)
        raise
    _g.hervat(sr.distance(), gedraaid)
    return log, gedraaid


def _herricht(gyro_rate):
    """Korte zoekscan van -HERRICHT_GRAD tot +HERRICHT_GRAD en recht op de
    dichtstbijzijnde bak draaien (bij de afzetbak, ~40 cm ervoor: daar is
    een paar graden richtfout nog maar 1-2 cm). Zonder treffer terug naar de
    oorspronkelijke richting."""
    _draai(-HERRICHT_GRAD, gyro_rate)
    log, gedraaid = _zoekscan(gyro_rate, 2 * HERRICHT_GRAD)
    _tof_gestopt()
    res = zoek.vind_bak(log)
    if res is None:
        print("    herrichten: geen bak gezien -- terug naar de oude richting")
        _draai(_norm180(HERRICHT_GRAD - gedraaid), gyro_rate)
    else:
        print("    herrichten: bak op %+.1f graden, %.0f cm"
              % (res[0] - HERRICHT_GRAD, res[1]))
        _draai(_norm180(res[0] - gedraaid), gyro_rate)
    _tof_vol()


def _naderen(sc, hc, gyro_rate, max_cm=None, herrichten=False):
    """Twee fasen naar een bak: snel (volle ToF-venster) tot VERTRAAG_CM,
    eventueel opnieuw richten, dan langzaam (venster 'onder', met vangnet)
    tot STOP_CM. hc = HeadingController (LDR) of None (rechtuit, gyro via het
    bestek gevolgd). Geeft True als de kar op STOP_CM staat."""
    _tof_vol()
    max1 = max_cm or CRUISE_AFSTAND_CM
    d_start = approach.mean_dist_cm(tof_read_cm, 3, wacht_ms=0)
    startgrens = False
    if d_start is not None and d_start - VERTRAAG_CM + STARTGRENS_MARGE_CM < max1:
        max1 = max(0.0, d_start - VERTRAAG_CM + STARTGRENS_MARGE_CM)
        startgrens = True
    print("--- snelle fase: beginafstand %s cm, max %.1f cm ---"
          % ("%.1f" % d_start if d_start is not None else "?", max1))
    if max1 < 0.5:
        reden = "drempel"                 # staat al binnen VERTRAAG_CM
        gereden1 = 0.0
    else:
        gereden1, reden = _cruise_fase(sc, max1, CRUISE_SNELHEID_CM_S, hc,
                                       VERTRAAG_CM, VANGNET_GEEN_TOF_SNEL_MS)
    if reden == "geen_tof":
        print("! Afgebroken door het vangnet in de snelle fase (geen ToF-meting)")
        return False
    if reden == "einde" and startgrens:
        print("! startgrens bereikt zonder ToF-drempel -- toch naar de langzame fase")
    elif reden != "drempel":
        print("! Geen bak gevonden binnen %.0f cm" % (max_cm or CRUISE_AFSTAND_CM))
        return False
    if herrichten:
        _herricht(gyro_rate)
    # Ook de langzame fase op het VOLLE venster: 'onder' gaf op ~35 cm voor
    # een scheve bak geen geldige metingen (missie 2026-12-02: eerst bij het
    # meten van de grens, daarna greep het vangnet in de langzame fase in).
    # Het volle venster ziet de bak op elke afstand, meet elke 50 ms en meet
    # rond 13 cm maar ~0,3 cm te ver; 'onder' alleen nog stilstaand bij het
    # fijnpositioneren (_fijn_en_richten()).
    d_nu = approach.mean_dist_cm(tof_read_cm, 3, wacht_ms=0)
    if d_nu is None:
        print("! Geen geldige ToF-meting na het vertragen")
        return False
    max_langzaam = max(0.0, d_nu - STOP_CM + VANGNET_MARGE_CM)
    print("--- vertragen: %.1f cm, verder op %.1f cm/s (max %.1f cm) ---"
          % (d_nu, LANGZAAM_CM_S, max_langzaam))
    _zet_mode("MS", LANGZAAM_CM_S)
    gereden2, reden = _cruise_fase(sc, max_langzaam, LANGZAAM_CM_S, hc,
                                   STOP_CM, VANGNET_GEEN_TOF_MS)
    if reden == "geen_tof":
        print("! Afgebroken door het vangnet (geen ToF-meting)")
        return False
    print("nadering klaar: %.1f + %.1f cm, %s" % (gereden1, gereden2, _g))
    return True


def _fijn_en_richten(sc, gyro_rate, label):
    """Fijnpositioneren + randscan + richten. Geeft de ligging van de bak."""
    _zet_stap("%s fijn" % label)
    update_display(sc)
    doel_fijn = geo.stop_dist_cm(geo.OBJECT_W_CM) - FIJNPOSITIE_CORRECTIE_CM
    print("--- fijnpositioneren (doel %.2f cm) ---" % doel_fijn)
    _tof_onder()
    d_fijn, _, gelukt = fijnpositioneren(tof_read_cm, doel_fijn)
    if not gelukt:
        print("! Fijnpositionering BUITEN VENSTER (gemeten=%s, doel=%.2f) -- gaat toch door"
              % (d_fijn, doel_fijn))
    _zet_stap("%s rand" % label)
    _zet_mode("MR", rs.SNELHEID_CM_S)
    update_display(sc)
    print("--- randscan + richten ---")
    bak = _randscan_en_richten(gyro_rate, doel_fijn, d_fijn)
    update_display(sc)
    return bak


def _zoek_afzetbak(sc, gyro_rate, lichtbak):
    """Naar het zoekpunt vóór de lichtbak, 360 graden rondkijken en naar de
    dichtstbijzijnde bak draaien die niet de lichtbak is en niet erachter
    staat. Geeft de gemeten afstand (cm) of None."""
    lx, ly, lh = lichtbak
    nx, ny = math.sin(math.radians(lh)), math.cos(math.radians(lh))   # het vlak in
    zx, zy = lx - ZOEKPUNT_CM * nx, ly - ZOEKPUNT_CM * ny
    hoek, afstand = _g.naar_punt(zx, zy)
    print("--- naar het zoekpunt (%.1f, %.1f): draai %+.1f graden, %.1f cm ---"
          % (zx, zy, hoek, afstand))
    _draai(hoek, gyro_rate, DRAAI_SNELHEID_CM_S)
    _rij_recht(sc, afstand, TERUG_SNELHEID_CM_S)

    _zet_stap("4 zoek")
    _zet_mode("MR", zoek.SNELHEID_CM_S)
    update_display(sc)
    x0, y0, h0 = _g.x, _g.y, _g.h
    print("--- 360 graden zoeken vanaf %s ---" % _g)
    log, gedraaid = _zoekscan(gyro_rate, 360.0)
    _tof_gestopt()
    _tof_vol()

    def uitsluiten(theta, d):
        r = math.radians(h0 + theta)
        q = rs.TOF_Y_CM + d
        dx = x0 + q * math.sin(r) - lx
        dy = y0 + q * math.cos(r) - ly
        if math.sqrt(dx * dx + dy * dy) < LICHTBAK_STRAAL_CM:
            return True                       # de lichtbak zelf
        return dx * nx + dy * ny > ACHTER_MARGE_CM   # achter de lichtbak

    print("    stukken:", [(round(a), round(b), m // 10, n)
                          for a, b, m, n in zoek.segmenten(log)])
    res = zoek.vind_bak(log, uitsluiten)
    if res is None:
        print("! geen afzetbak gevonden")
        return None
    theta, d = res
    print("    afzetbak op %.1f graden, %.0f cm" % (theta, d))
    _draai(_norm180(theta - gedraaid), gyro_rate)
    return d


def _zet_neer(sc):
    """Arm uit (fles boven de afzetplek), grijper open, arm terug naar rust."""
    print("--- fles neerzetten ---")
    arm_naar(sc, ARM_REIK_GRAD)
    sc.stop_cur()
    sc.servo_pos(4, 0.0, GRIJPER_SNELHEID_GRAD_S)
    wacht_servo_klaar(sc, 4)
    time.sleep(1)
    arm_naar(sc, 0.0)


def _terug_naar_start(sc, gyro_rate):
    _zet_stap("5 terug")
    _zet_mode("MF", TERUG_SNELHEID_CM_S)
    update_display(sc)
    hoek, afstand = _g.naar_start()
    print("--- terug naar start: draai %+.1f graden, %.1f cm ---" % (hoek, afstand))
    _draai(hoek, gyro_rate, DRAAI_SNELHEID_CM_S)
    _rij_recht(sc, max(0.0, afstand - TERUG_LAATSTE_BEEN_CM), TERUG_SNELHEID_CM_S)
    hoek, afstand = _g.naar_start()
    print("    laatste been: draai %+.1f graden, %.1f cm" % (hoek, afstand))
    _draai(hoek, gyro_rate, DRAAI_SNELHEID_CM_S)
    _rij_recht(sc, afstand, TERUG_SNELHEID_CM_S)
    hoek = _g.naar_beginkoers()
    print("    naar de beginkoers: draai %+.1f graden" % hoek)
    _draai(hoek, gyro_rate, DRAAI_SNELHEID_CM_S)
    print("terug klaar (volgens het bestek): %s" % _g)


# ---------------- STOP / HERVAT / AFBREKEN ----------------
# STOP stopt de wielen hard (stepper_ramp.vraag_stop(): bekrachtigd, geen
# stapverlies, dus het gegist bestek blijft kloppen) en bevriest de arm en de
# grijper. De missie wacht dan; HERVAT doet de onderbroken STAP opnieuw vanaf
# de plek waar de kar nu staat (elke stap bepaalt zijn doel opnieuw uit de
# sensoren of het gegist bestek), AFBREKEN sluit de missie veilig af (arm naar
# rust, laser uit). Verplaats de kar NIET met de hand terwijl hij gestopt staat:
# dan klopt het gegist bestek niet meer.
#
# Aanroepen: vanuit een timer (missie_met_stops() hieronder, om te testen) of
# vanuit de webserver (later, als de missie op de tweede kern draait).
class Afgebroken(Exception):
    pass


_afbreken = False


def stop():
    sr.vraag_stop()


def hervat():
    sr.wis_stop()


def afbreken():
    global _afbreken
    _afbreken = True
    sr.vraag_stop()


def _na_stop(sc, naam):
    """Na Gestopt: arm/grijper bevriezen, bestek bijwerken, ToF opnieuw
    starten en wachten op hervat() (-> return) of afbreken() (-> Afgebroken)."""
    sc.stop_cur()                         # grijpen op stroom: positie vasthouden
    for nr in (1, 2, 4):                  # J1+J2 samen, grijper apart
        s = sc.servos[nr]
        s["target_deg"] = s["pos_deg"]
    if _g:
        _g.tick(sr.distance())            # laatste stukje van een rechte rit
    if _tof_ok:
        tof.stop_continuous()             # een scan kan hem in een ander venster
        _tof_gestopt()                    # hebben laten lopen
        _tof_vol()
    print("=== STOP tijdens '%s' -- %s ===" % (naam, _g))
    _zet_stap("STOP")
    _zet_mode("--", 0.0)
    while sr.stop_gevraagd():
        if _afbreken:
            raise Afgebroken()
        update_display(sc)
        time.sleep_ms(100)
    if _afbreken:
        raise Afgebroken()
    print("=== HERVAT: '%s' opnieuw ===" % naam)


def _stap(sc, naam, fn, *args, koers_terug=None):
    """Voer een missiestap uit; bij een STOP na HERVAT dezelfde stap opnieuw.
    koers_terug = gyro_rate: vóór de herhaling eerst terugdraaien naar de
    koers waarmee de stap begon (fijnpositioneren + randscan draaien de kar
    heen en weer; een herhaling in een scheve stand meet de afstand schuin,
    missie 2026-12-03: 11,89 i.p.v. 11,71 cm na een STOP op -13 graden)."""
    h0 = _g.h if (koers_terug and _g) else None
    herhaling = False
    while True:
        _zet_stap(naam)
        try:
            if herhaling and h0 is not None:
                hoek = _norm180(h0 - _g.h)
                print("    terug naar de beginkoers van de stap: %+.1f graden" % hoek)
                _draai(hoek, koers_terug)
            return fn(*args)
        except sr.Gestopt:
            _na_stop(sc, naam)
            herhaling = True


# ---------------- Missiestappen (elk opnieuw uit te voeren) ----------------
def _stap_scan(sc):
    _zet_mode("MR", SCAN_SNELHEID_CM_S)
    update_display(sc)
    print("--- Stap 1: 370-graden scan ---")
    res = ldr.scan(SCAN_RICHTING, SCAN_SNELHEID_CM_S, go_max=True, excel=False)
    print("scan-resultaat:", res)
    sc.laser_power(100.0)
    update_display(sc)


def _stap_pak(sc):
    """Arm uitklappen (schuift over het voorwerp), grijper sluiten op
    stroomregeling (contactdetectie), arm naar de draagstand."""
    _zet_mode("MS", 0.0)
    update_display(sc)
    print("--- Stap 3: grijpen ---")
    arm_naar(sc, ARM_REIK_GRAD)
    eind_deg, gelukt_grijp = grijp_dicht(sc)
    if not gelukt_grijp:
        print("! Grijpen waarschijnlijk MISLUKT -- ga toch door met de missie")
    time.sleep(1)
    print("--- arm terug naar de draagstand (%.0f graden) ---" % ARM_DRAAG_GRAD)
    arm_naar(sc, ARM_DRAAG_GRAD)


def _stap_achteruit(sc, x0, y0):
    """TERUG_VOOR_DRAAIEN_CM achteruit vanaf (x0, y0); na een STOP alleen
    het restant (gegist bestek)."""
    _zet_mode("MB", CRUISE_SNELHEID_CM_S)
    rest = TERUG_VOOR_DRAAIEN_CM - math.sqrt((_g.x - x0) ** 2 + (_g.y - y0) ** 2)
    print("--- %.1f cm achteruit (ruimte om te draaien) ---" % rest)
    _rij_recht(sc, -rest, CRUISE_SNELHEID_CM_S)


def _stap_naar_bak(sc, gyro_rate, d_bak):
    _zet_mode("MS", CRUISE_SNELHEID_CM_S)
    return _naderen(sc, None, gyro_rate, max_cm=d_bak + AFZET_MARGE_CM,
                    herrichten=True)


def _stap_open(sc):
    _zet_mode("MF", 0.0)
    update_display(sc)
    print("--- Stap 6: niet afgezet -- arm strekken, grijper openen ---")
    arm_naar(sc, ARM_STREK_GRAD)
    sc.stop_cur()
    sc.servo_pos(4, 0.0, GRIJPER_SNELHEID_GRAD_S)
    wacht_servo_klaar(sc, 4)
    time.sleep(1)


def missie(sc, sensor):
    global _g, _afbreken
    _g = None
    _afbreken = False
    sr.wis_stop()
    gyro_rate = sr.gyro_z_deg_s(sensor)
    if not _tof_ok:
        raise RuntimeError("geen werkende ToF -- de missie kan niet zonder")
    _tof_vol()
    try:
        # --- 1) Scan + richten + laser aan ---
        _stap(sc, "1 scan", _stap_scan, sc)
        time.sleep(1)
        # Gegist bestek vanaf hier: de scan draaide alleen op de plek, dus dit
        # is ook het startpunt. Kar staat stil -> gyro-bias meten.
        _g = Gegist(gyro_rate)
        print("gegist bestek gestart (gyro-bias %.4f graden/s)" % _g.bias)

        # --- 2) Naar de lichtbak (LDR+gyro-koers, stop op de ToF) ---
        hc = sr.HeadingController(ldr_diff=ldr.read_synced_diff, gyro_rate=gyro_rate)
        print("--- Stap 2: naar de lichtbron (stop <= %.1f cm) ---" % STOP_CM)
        _zet_mode("MS", CRUISE_SNELHEID_CM_S)
        if not _stap(sc, "2 cruise", _naderen, sc, hc, gyro_rate):
            print("! missie afgebroken")
            return
        lichtbak = _stap(sc, "2 fijn", _fijn_en_richten, sc, gyro_rate, "2",
                         koers_terug=gyro_rate)

        # --- 3) Pakken, dan achteruit voor ruimte om te draaien ---
        _stap(sc, "3 pak", _stap_pak, sc)
        _stap(sc, "3 achteruit", _stap_achteruit, sc, _g.x, _g.y)

        # --- 4) Afzetbak zoeken, erheen, fles neerzetten ---
        geplaatst = False
        if AFZETTEN:
            print("--- Stap 4: afzetbak ---")
            d_bak = _stap(sc, "4 zoekpunt", _zoek_afzetbak, sc, gyro_rate, lichtbak)
            if d_bak is not None:
                if _stap(sc, "4 naar bak", _stap_naar_bak, sc, gyro_rate, d_bak):
                    _stap(sc, "4 fijn", _fijn_en_richten, sc, gyro_rate, "4",
                          koers_terug=gyro_rate)
                    _stap(sc, "4 zet neer", _zet_neer, sc)
                    geplaatst = True
                _stap(sc, "4 achteruit", _stap_achteruit, sc, _g.x, _g.y)

        # --- 5) Op gegist bestek terug naar het startpunt ---
        _stap(sc, "5 terug", _terug_naar_start, sc, gyro_rate)

        # --- 6) Niet afgezet: fles bij de start neerzetten ---
        if not geplaatst:
            _stap(sc, "6 open", _stap_open, sc)

        print("Missie klaar.")
    except Afgebroken:
        print("Missie AFGEBROKEN (STOP + afbreken).")
    except KeyboardInterrupt:
        print("Test onderbroken.")
    finally:
        # Veilig terug: eerst de STOP-vlag weg (anders gooien de wachtlussen
        # hieronder meteen weer Gestopt), dan stroomregeling loslaten (voor het
        # geval een onderbreking tijdens grijp_op_stroom() gebeurde), dan
        # grijper naar rust (onafhankelijk), dan J1+J2 gelijktijdig naar rust,
        # laser uit, LDR-sync los -- zie servo_rest()/test_servo.py.
        sr.wis_stop()
        _afbreken = False
        try:
            sc.stop_cur()
            sc.servo_rest(4, GRIJPER_SNELHEID_GRAD_S)
            wacht_servo_klaar(sc, 4)
            arm_naar(sc, 0.0)
        finally:
            sc.laser_off()
            ldr.stop_synced_sampling(sc)
            if _tof_ok:
                # terug naar het volle venster (de webserver deelt dit object)
                _tof_vol()
            _zet_stap("klaar")
            update_display(sc)


# ---------------- Test van STOP/HERVAT zonder webserver ----------------
def _stop_planner(stops):
    """Timer-callback die STOP geeft `na_s` seconden nadat stap `stap` begon,
    en na `pauze_s` seconden HERVAT (of AFBREKEN als pauze_s < 0).
    stops: [(stap, na_s, pauze_s)], elk één keer."""
    lijst = list(stops)
    toestand = {"actie_om": None, "afbreken": False}

    def cb(_t):
        nu = time.ticks_ms()
        if toestand["actie_om"] is not None:
            if time.ticks_diff(nu, toestand["actie_om"]) >= 0:
                toestand["actie_om"] = None
                if toestand["afbreken"]:
                    print("[test] AFBREKEN")
                    afbreken()
                else:
                    print("[test] HERVAT")
                    hervat()
            return
        for i in range(len(lijst)):
            stap, na_s, pauze_s = lijst[i]
            if _stap_tekst == stap and time.ticks_diff(nu, _stap_t0) >= na_s * 1000:
                del lijst[i]
                print("[test] STOP (%s, na %.1f s)" % (stap, na_s))
                stop()
                toestand["actie_om"] = time.ticks_add(nu, int(abs(pauze_s) * 1000))
                toestand["afbreken"] = pauze_s < 0
                return
    return cb


def missie_met_stops(sc, sensor, stops):
    """Missie met automatische STOPs, bv.
    [("2 cruise", 3, 5), ("3 pak", 2, 5), ("5 terug", 2, 5)]."""
    t = machine.Timer(period=100, mode=machine.Timer.PERIODIC,
                      callback=_stop_planner(stops))
    try:
        missie(sc, sensor)
    finally:
        t.deinit()


# ---------------- Standalone (mpremote run) ----------------
def main(stops=None):
    """stops: zie missie_met_stops(); None = gewone missie."""
    sc = ServoController()
    sc.servo_cur_limit(200)   # stroomlimiet grijper, net als in test_all.py/test_servo.py
                              # (geldt in POSITIE-modus; grijp_op_stroom() hieronder
                              # schakelt tijdelijk naar SETPOINT-modus, zie servo_crl.py)

    i2c_sensor = machine.I2C(1, scl=machine.Pin(11), sda=machine.Pin(10), freq=400000)
    sensor = ICM20948(i2c_sensor, **load_mag_calibration())

    ldr.start_synced_sampling(sc)
    time.sleep_ms(200)   # eerste tick(s) laten landen voor read_synced()

    _init_own_hardware()
    if stops:
        missie_met_stops(sc, sensor, stops)
    else:
        missie(sc, sensor)


if __name__ == "__main__":
    main()
