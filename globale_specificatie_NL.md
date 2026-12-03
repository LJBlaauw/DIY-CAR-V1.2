# DIY Robot Car — MicroPython op RP2350 (Pico 2 W)

## Systeembeschrijving

Een autonoom rijdend robotkarretje dat een lichtbron opzoekt, ernaartoe rijdt, met een grijparm een voorwerp oppakt en daarna naar de beginpositie terugkeert.

### Status van waarden

In dit document worden ontwerpwaarden waar nodig als volgt aangeduid:

- **[GEMETEN]** — rechtstreeks op de huidige robot/hardware gemeten.
- **[BEREKEND]** — afgeleid uit gemeten waarden, datasheetwaarden of softwareconstanten.
- **[AANNAME]** — gebruikt in het ontwerpmodel, maar nog niet voldoende gemeten.
- **[TE VERIFIËREN]** — hardware- of softwaregedrag dat nog expliciet getest moet worden.

Een hoge numerieke resolutie is niet automatisch dezelfde grootheid als fysieke nauwkeurigheid. Wielslip, bandvervorming, sensorbias, mechanische speling en kalibratie blijven afzonderlijke foutbronnen.

### Werkvolgorde

1. **LDR-scan** — Draai in één richting een volledige omwenteling + overlap (**370°**) en meet lichtsterkte met twee gepaarde LDR's. Een volledige omwenteling bevat altijd het maximum; de 10° overlap voorkomt dat een piek rond 0°/360° op de rand valt. Er is dus géén pre-roll (terugdraaien vóór de scan) meer nodig.
2. **Uitlijnen** — Draai naar de gevonden richting via de **kortste weg** (door- of terugdraaien, afhankelijk van welke hoek kleiner is). De laatste graden worden altijd in dezelfde richting benaderd zodat de speling/backlash constant blijft. De eindpositie wordt closed-loop bijgeregeld via de LDR's (zie hieronder). Daarmee worden hoek-/uitlijnfouten door gemiste stappen of mechanische afwijking gecorrigeerd; dit is geen detectie of correctie van algemene lineaire wielslip.
3. **Rijden met LDR-correctie** — Rij naar de lichtbron en corrigeer onderweg continu op koersafwijking: zolang er een verschil tussen de twee LDR-waarden (na gain-correctie) optreedt, stuurt de kar bij richting de helderste kant tot A ≈ B. Stop op ingestelde afstand via de ultrasoonsensor (draait onafhankelijk in de achtergrond, SM4).
4. **Grijpen** — Bestuur twee scharnier-servo's zodat de arm het voorwerp bereikt.
5. **Sluiten grijper** — Servo 4 met stroombeperking (PI-limiter) zodat de servo niet overbelast raakt.
6. **Terugkeren** — Omdraaien en via opgeslagen wielodometrie/trajectinformatie terug naar de startpositie; voorwerp neerzetten. De nauwkeurigheid hiervan wordt begrensd door cumulatieve odometriefout en wielslip.
7. **IMU-ondersteuning (ICM-20948)** — gyro en magnetometer ondersteunen de oriëntatie/koers; ze leveren geen absolute X/Y-positie. Driver en scripts staan in `lib/ICM20948/` (`icm20948.py`, `ICM20948_basic.py`, `ICM20948_fusion.py`, `fusion.py`, kalibratiescripts). Gemonteerd op een 150mm mast achterin (buiten de zwaai van de servo-arm), gekalibreerd en in gebruik; het kompas is binnenshuis bruikbaar tot op ca. ±5°. Koerscorrectie (`stepper_ramp.py`, cascade LDR+gyro) gebruikt overal de ICM-20948.

---

## Hardware

| Component | Aantal | Type | Aansluiting | extra info |
|---|---|---|---|
| Stappenmotor | 2 | — | Driver: TMC2209 |motor type:17HS8401 |
| Servomotor (arm) | 2 | MG996R | GPIO2, GPIO3 |
| Servomotor (grijper) | 1 | MG996R | GPIO22 — met stroomsensor |
| Servomotor (optioneel/reserve) | 1 | MG996R | GPIO4 — bedraad op PCB, nog niet aangesloten/geïmplementeerd |
| Ultrasoonsensor | 1 | RCWL-1601 | GPIO19 (Echo), GPIO20 (Trig) |
| LDR | 2 | 47 kΩ spanningsdeler (pull-up naar 3V3) | GPIO26, GPIO27 |
| Laser (kruishaar) | 1 | — | GPIO15 via MOSFET |intesity: PWM |
| OLED | 1 | SSD1306 | I2C0: SDA=GPIO0, SCL=GPIO1 |Oled 126x64 pixels 0.96 inch |
| Gyroscoop/accelerometer/magnetometer | 1 | **ICM-20948** | I2C1: SDA=GPIO10, SCL=GPIO11. Adres 0x69 (AD0 hoog) of 0x68 (AD0 laag), driver zoekt zelf; magnetometer AK09916 op 0x0C via I2C-bypass. Driver `lib/ICM20948/icm20948.py`; controle bij levering met `tests/test_icm20948_i2c_scan.py` (verwacht WHO_AM_I `0xEA`, AK09916 `0x48`/`0x09`) |
| Stroomsensor grijper | — | 0,1 Ω shunt + opamp (gain 13×; nominaal 13,05×) | ADC2 = GPIO28 |
| LED | 1 | WS2812B | GPIO6 |type:multicoler 1 wire |
| WiFi/Bluetooth | 1 | Infineon CYW43439 (onboard Pico 2 W) | interne boardverbinding |

## Voedingen

| Onderdeel | spanning |maximale stroom |
|---|---|---|
|batterij|24V |multifuse 2,5A |
|buck convertor|24 naar 5V|5A |
|SEPA convertor|5 naar 3,3V|1A intern van de RP2350 |

## Afmetingen

**Arm (schouder/elleboog) — bijgewerkt naar CAD-exacte waarden (2026-09-21, zie *Armkinematica* verderop).** De oorspronkelijke rolmaat-schattingen bleken 15-50% af te wijken; de kolom "richting" uit de eerste versie van deze tabel is voor deze rijen **geschrapt** — bovenarm en onderarm zijn geen vaste "horizontaal"/"verticaal"-onderdelen, ze draaien mee met J1/J2. Voor de hoek-afhankelijke positie: zie de formule in *Armkinematica*.

| Component | vanaf | tot | maat |
|---|---|---|---|
| Schouderas (J1) | grond | servo-as | **103mm** (was ruw geschat op 95mm) |
| Schouderas (J1) | ultrasoon (voorkant) | servo-as | **37,2mm, áchter de ultrasoon** (was ruw geschat op 36mm — toevallig dichtbij, maar zonder richting) |
| Bovenarm | schouderservo | elleboogservo (J2) | **74,0mm** (was ruw geschat op 50mm) |
| Onderarm | elleboogservo | tandwielcentrum grijpermechanisme | **34,25mm** (was ruw geschat op 35mm — kwam al dicht in de buurt) |

**Grijper/vingers — nog ongewijzigd, met een onopgeloste inconsistentie:**

| Component | vanaf | tot | maat | richting |
|---|---|---|---|---|
| hand | handservo | 1e vingerkootje | 22mm | horizontaalvlak |
| lengte 1e vingerkootje | handservo | 2e kootje | 41mm | horizontaalvlak |
| lengte 2e vingerkootje | 1e kootje | 2e kootje | 32mm | horizontaalvlak |
| lengte vingers | 2e kootje | uiteinde vingers | 30mm | horizontaalvlak |

> **[TE VERIFIËREN]** Rij 2 ("1e vingerkootje: handservo → 2e kootje = 41mm") en rij 3 ("2e vingerkootje: 1e kootje → 2e kootje = 32mm") overlappen: beide eindigen bij "2e kootje" maar beginnen ergens anders. Was rij 2 bedoeld als "1e kootje → 2e kootje", of zit er een tussenliggend punt tussen? Dit bepaalt de exacte `ARM_L3_CM` (pols→vingertop) in `lib/gripper/geometry.py`, nu op 125mm (22+41+32+30) gezet als voorlopige som.

**Chassis — ongewijzigd:**

| Component | vanaf | tot | maat | richting |
|---|---|---|---|---|
| totale lengte CAR | ultrasoon | achterkant batterij | 230mm | horizontaal |
| zwenkwiel | wielas | zwenkwiel | **150mm** (2026-10-22 opgegeven; stond eerder als 155mm "wiel → zwenkwiel") | horizontaal |
| zwenkwiel | grond | montagevlak | 50mm | verticaal |

**Afstandssensoren t.o.v. de wielas — [GEMETEN] 2026-11-23 (schuifmaat):** assenstelsel van de kar met de oorsprong in het midden van de wielas (het draaipunt bij rotatie op de plaats); x = naar rechts van de middellijn, y = vooruit, z = hoogte boven de grond.

| Sensor | x (zijwaarts) | y (vóór de wielas) | z (hoogte) | opmerking |
|---|---|---|---|---|
| ~~Ultrasoon (RCWL-1601), voorkant~~ | ~~−3,5mm~~ | ~~≈ 33mm~~ | ~~85mm~~ | **verwijderd 2026-11-25** (ToF-only, zie *tests/test_lichtbak_scan.py*). Was links van de middellijn (gezien vanuit de kar), 1,5mm vóór het frame; voorkant frame → wielas = 31,5mm |
| ToF (VL53L1X) | **0mm** | **36mm** | **73mm** | **sinds 2026-11-25 in het midden**, precies tussen de LDR's (was +32mm = rechts gezien vanuit de kar; de lichtbak-metingen van 2026-11-24 zijn nog met die oude positie gedaan) |

- De **"~80mm vóór de as"** in de commentaren van `tests/test_autodrive.py` en `tests/test_drive.py` (afgeleid als 230 − 150) is **fout**. De ultrasoon zit maar ~33mm vóór de wielas. Die commentaren moeten worden aangepast zodra die bestanden weer onder handen worden genomen.
- Beide sensoren zitten dicht bij de bovenrand van de lichtbak (100mm hoog). Daardoor kan hun bundel over de bak heen vallen op de fles of de achtergrond.
- Een afstand D die een sensor meet, omrekenen naar de afstand vanaf de wielas, onder een hoek φ: `d(φ) = D/cos φ − x·tan φ − y` (met de x en y van de sensor uit deze tabel).

**Gewichtsverdeling en massa — [GEMETEN] 2026-10-22, arm in rust, zonder last:**

| Steunpunt | Belasting | Aandeel |
|---|---|---|
| Aandrijfwiel links | 0,55 kg | 34 % |
| Aandrijfwiel rechts | 0,55 kg | 34 % |
| Zwenkwiel (150 mm achter de wielas) | 0,50 kg | 31 % |
| **Totaal** | **1,60 kg** | (gewogen totaalmassa: 1636 g, zie *Ontwerpbasis*) |

- **[BEREKEND]** Zwaartepunt: 0,50 / 1,60 × 150 mm ≈ **47 mm achter de wielas** (momentenevenwicht om de wielas).
- De **accu zit bewust helemaal achterin** als contragewicht voor de arm: bij tillen met de grijper schuift het zwaartepunt naar voren, gaat er meer last op de aandrijfwielen en minder op het zwenkwiel. Het zwenkwiel daarom **niet** naar voren verplaatsen; het is ook het achterste steunpunt tegen achterover kantelen.
- **Gevolg voor draaien op de plaats:** het zwenkwiel beschrijft een cirkel met r = 150 mm. Staat het dwars (na een richtingswissel), dan schuift het in plaats van te rollen. Remkoppel ≈ μ × 0,50 kg × 15 cm = **μ × 7,5 kg·cm**, tegen een maximaal aandrijfkoppel van 2 × μ × 0,55 kg × halve spoorbreedte (5,6–6,8 cm) = **μ × 6,2–7,5 kg·cm**. De aandrijfwielen slippen dus eerder dan dat het zwenkwiel schuift, tot het omklapt. Gemeten: `rotate_deg(+360)` op gladde vloer direct na een linksom-beweging gaf 311° (gyro); op een ruwe mat 335° in beide richtingen. Oplossing in software: `rotate_deg_gyro()`; mechanisch: een kogelzwenkwiel (1″ kogel, bv. Pololu #2692 + ~21 mm afstandsstuk).
- **Voor later (massatraagheid):** met de puntmassa's hierboven ligt het draaipunt bij rotatie op de plaats op de wielas, het zwaartepunt 47 mm daarachter. Een eerste schatting van het traagheidsmoment om de verticale as door het wielasmidden vraagt nog de massaverdeling van accu (positie en massa), motoren en arm; die zijn nog niet apart gewogen.

De robotcontroller is een **Raspberry Pi Pico 2 W** met een **RP2350** microcontroller en een onboard **Infineon CYW43439** wireless controller. In MicroPython wordt deze via de CYW43-driver aangestuurd. De webserver/websocket-besturing gebruikt WiFi; de geplande softwarearchitectuur houdt netwerk- en hoofdcontroltaken op core 0 en reserveert core 1 voor ICM-20948/displaytaken. Deze coreverdeling moet nog als geheel op hardware worden gevalideerd.

Zie [hardware/gpio_pinout.md](hardware/gpio_pinout.md) voor de volledige GPIO-tabel en verificatiestatus.

### Ontwikkelomgeving

| Onderdeel | Configuratie |
|---|---|
| Robotboard | Raspberry Pi Pico 2 W |
| Microcontroller | RP2350 |
| Robotfirmware | MicroPython voor Pico 2 W — **exacte versie/build nog vastleggen** |
| Ontwikkel-PC | Fedora Linux 44 |
| Desktop | KDE Plasma |
| PC-tests | CPython; pure-Python tests uit `tests/` |
| Hardwarevalidatie | logic analyzer voor PIO/STEP-timing; multimeter/meetopstelling voor voeding en sensorkalibratie |

> **[TE VERIFIËREN] Reproduceerbaarheid:** leg vóór de definitieve hardwaretest de exacte MicroPython-versie/build en de gebruikte CPython-versie vast. De software gebruikt RP2350-specifieke voorzieningen zoals PIO2 en `rp2.DMA()`.

---

## Software modules

### PIO State Machine toewijzing

| SM | Module | Functie |
|---|---|---|
| SM0 | stepper/stepper.py *of* stepper_ramp.py | Stapgenerator motor A |
| SM1 | stepper/stepper.py *of* stepper_ramp.py | Stapgenerator motor B |
| SM2 | stepper/stepper.py *of* stepper_ramp.py | Stapenteller motor A |
| SM3 | stepper/stepper.py *of* stepper_ramp.py | Stapenteller motor B |
| SM4 | ultrasoon/ultrasoon.py | Ultrasoonsensor trigger + echometing |
| SM8 | LDR/ldr_scan_isr.py | Variabele klok voor LDR-sampletiming (PIO2 SM0) |

PIO0 is hiermee vol (4 van 4 SM's). `stepper.py` en `stepper_ramp.py` zijn **alternatieven** — ze claimen dezelfde SM's en dezelfde GPIO's, dus importeer er altijd maar één.

### DMA-kanaaltoewijzing

| Kanaal | Module | Functie |
|---|---|---|
| 2 stuks (dynamisch geclaimd via `rp2.DMA()`) | stepper/stepper_ramp.py | Rampatabel → TX-FIFO van SM0 / SM1 |

De RP2350 heeft 16 DMA-kanalen; `treq_sel = (pio_num << 3) + sm_num` (klopt ook op RP2350, `DREQ_PIO2_TX0 = 16`).

---

### `lib/stepper/stepper.py`

Dual stappenmotor controller op basis van PIO. Beide motoren lopen onafhankelijk via eigen SM en teller-SM.

**Constanten:**
- **[GEMETEN]** `WHEEL_CIRC = 21,33 cm` — wielomtrek. Geschiedenis: 20,94 → **8,8 % te korte afstanden** (50 cm gecommandeerd → 45,6 cm gereden) → 19,1 (oude banden) → **herijkt naar 21,33 cm op 2026-11-01**, nadat bleek dat het (los van de bandenwissel) goed afstellen van het zwenkwiel zelf de belaste rolomtrek weer had veranderd: 30 cm gecommandeerd gaf op het meetlint 33,5 cm, bij twee snelheden (19,1 en 24 cm/s) even veel — dus geen snelheidsafhankelijke slip. Zie *Odometriekalibratie* hieronder.
- **[GEMETEN]** `TRACK_WIDTH = 13,6 cm` — geometrische spoorbreedte hart-op-hart (alleen documentatie).
- **[GEMETEN]** `TRACK_WIDTH_EFF = 11,26 cm` — effectieve spoorbreedte, gebruikt voor elke rotatie- en koersberekening (`STEPS_PER_DEG`). Gemeten 2026-10-21 met de ICM-20948-gyro: een gecommandeerde 360°-rotatie gaf 434,9° (kompas ~420°). Het ASA-frame zakt onder accu en motoren door, waardoor de banden op de binnenrand van het loopvlak lopen.
- `STEPS_REV = 12800` — stappen per omwenteling (**1/64 microstepping**, TMC2209: 200 volle stappen × 64). MS-pinnen hardwired: **MS1 → GND, MS2 → VCC_IO** *(in de huidige documentatie als +5 V aangegeven; fysiek verifiëren)* (zie [hardware/gpio_pinout.md](hardware/gpio_pinout.md)).
- **[BEREKEND]** `CM_PER_STEP ≈ 14,9 µm/stap`
- **[BEREKEND]** `STEPS_PER_DEG ≈ 159` — stappenverschil tussen de wielen per graad koersverandering. Resolutie dus **0,0063°**.
- **[BEREKEND/CONFIG]** `F_PIO = 15 MHz` — 150 MHz sysclk / 10, dus een **integer klokdeler** (geen jitter van de fractionele deler). `speed_to_delay()` geeft bij de topsnelheid van 12800 stappen/s de waarde **576**. De delaylus van déze PIO is twee instructies (`nop().side(0)` + `jmp(y_dec)`), dus elke eenheid is 2 cycles en de **snelheidsresolutie is 0,17 %**. De STEP-puls blijft 11 cycles = **733 ns**, ruim boven het TMC2209-minimum van ~100 ns.
  > De vaak genoemde 1167 cycles en 0,085 % horen **niet** hier maar bij `_delay_for()` in `stepper_ramp.py`, waar de delaylus één cycle per eenheid is. Verwissel die twee niet.

> **`OVERHEAD` in `speed_to_delay()`:** blijft op de op hardware gemeten 9. De PIO-lus kost werkelijk 13 cycles vaste overhead terwijl de formule er 18 aanneemt; bij 15 MHz zakt die **systematische** afwijking bij topsnelheid automatisch van ~2,3 % naar ~0,43 %, dus hermeten is niet meer nodig. (Eerder stond hier ~11 %; dat was te hoog ingeschat.) Daar komt nog de afkapping van `int()` bij, maximaal 2 cycles ≈ 0,17 %.

**Publieke functies:**

| Functie | Beschrijving |
|---|---|
| `mov(dir, speed, dist)` | Beide motoren gelijktijdig. `dir='f'/'b'`, speed in cm/s, dist in cm |
| `s1(dir, speed, dist)` | Alleen motor A |
| `s2(dir, speed, dist)` | Alleen motor B |
| `rotate(dir, speed, dist)` | Draai op de as. `dir='l'/'r'`, dist in cm (booglengte wiel) |
| `stop()` | Stop beide SM's direct |
| `enable()` / `disable()` | Zet driver-enable aan/uit |
| `status()` | Print positie en status van beide motoren |
| `distance()` | Print en geef PIO-stapafstand terug (cm) |
| `reset_PIO_distance()` | Reset hardware-tellers naar nul |
| `pio_pos1()` / `pio_pos2()` | Lees aantal stapjes motor A/B uit PIO |

**Werking stapgenerator (PIO):**
- `pull(noblock)` haalt een delay-waarde uit de TX FIFO (of hergebruikt de vorige).
- De delay bepaalt de stapfrequentie → snelheid.
- De teller-SM telt STEP-flanken en genereert een IRQ als het doel bereikt is.
- IRQ-handler stopt de bijbehorende motor-SM en werkt de softwarepositie bij.

**Beperking:** er is geen ramp. De snelheid wordt in één keer gecommandeerd, dus vanuit stilstand moet de rotor binnen één microstap (78 µs) naar de eindsnelheid springen. Dat is een oneindige versnelling: de rotor kan het veld niet volgen, verliest synchronisme en de motor blijft zoemend staan. Dit is een **synchronisme-fout, geen koppel-fout** — zie de koppelbegroting hieronder. `stepper_ramp.py` lost dit op.

---

### `lib/stepper/stepper_ramp.py`

Dual stappenmotor controller **met ramp** (PIO + DMA) en doorlopende koerscorrectie. Vervangt `stepper.py`.

Het is een **API-grotendeels compatibele opvolger, geen drop-in replacement.** De namen `mov`, `s1`, `s2`, `rotate`, `stop`, `enable`, `disable`, `status`, `distance`, `pio_pos1/2` en `reset_PIO_distance` bestaan nog met dezelfde betekenis, maar bij migratie zijn dit de breekpunten:

| Verschil | Gevolg |
|---|---|
| Geen globale `sm0`..`sm3` meer | code die daar direct aan komt, breekt |
| De generator-SM's blijven **permanent actief** en stallen op een lege FIFO | wachten op `sm0.active()` werkt niet meer; gebruik `busy()` |
| `distance()` print niets en geeft **één signed middenafstand** i.p.v. twee motorafstanden | aanroepers die twee waarden uitpakken, breken |
| De bewegingsfuncties geven `True`/`False` i.p.v. impliciet `None` | alleen relevant als de returnwaarde gebruikt werd |
| Andere stop- en voltooiingssemantiek | `halt()` / `brake()` / `emergency_stop()` zijn nu drie verschillende dingen |
| `reset_PIO_distance()` weigert tijdens een beweging | roep eerst `halt()` of `brake()` aan |
| Ongeldige invoer geeft `ValueError` i.p.v. stil door te rekenen | een negatieve `dist` werd eerder stil positief gemaakt |

#### Ontwerpbasis

| Grootheid | Waarde |
|---|---|
| Massa kar | **[GEMETEN]** 1636 g |
| Wielomtrek / -radius | **[GEMETEN/BEREKEND]** 19,1 cm / 3,04 cm |
| Spoorbreedte (hart-op-hart) | **[GEMETEN]** 13,6 cm geometrisch, **11,26 cm effectief** (gyro) |
| Motor | 17HS8401 — NEMA 17, 1,7 A, 52 N·cm, 1,8 Ω, 3,2 mH, rotor 68 g·cm² |
| Driver | TMC2209, standalone, **stealthChop**, 1/64 microstepping |
| VREF / motorstroom | **[BEREKEND, TE VERIFIËREN]** Was 1,0 V (~0,71 A RMS); **verhoogd naar 1,5 V** (2026-09-19) → ca. **1,07 A RMS** volgens huidige driveraannames; controleer sense-resistor/driveruitvoering |
| Motorspanning | 24 V (6S Li-ion, 25,2 V vol → ~18 V leeg). Draait sinds 2026-09-19 ook daadwerkelijk op 24 V i.p.v. eerdere 12V-bankproeven |
| Bereik snelheid | **[ONTWERPWAARDE, TE VERIFIËREN]** start 0,1 omw/s = 1,91 cm/s · max 1,0 omw/s = 19,1 cm/s (huidige `V_MAX_CM_S` in de code, ongewijzigd). Met de hogere voedingsspanning (24 V i.p.v. 12 V, meer headroom om de wikkelinductie snel op te laden) is een **verdubbeling naar 2,0 omw/s = 38,2 cm/s elektrisch haalbaar** — nog niet in de code doorgevoerd, wacht op hardwarevalidatie (max. startsnelheid/versnelling, zie *Nog te verifiëren op hardware*) |

**Koppelbegroting [BEREKEND]** — deze begroting ondersteunt de keuze voor een ramp en laat op papier ruime koppelmarge zien; de werkelijke marge moet met de huidige motorstroom en belasting op hardware worden bevestigd:

| Post | Koppel per wiel |
|---|---|
| Versnellen van 1636 g bij 55 cm/s² | 1,37 N·cm |
| Rotor-inertie (68 g·cm²) | 0,013 N·cm |
| Rolweerstand (ruim geschat) | ~1,2 N·cm |
| **Totaal nodig** | **~2,6 N·cm** |
| **Beschikbaar bij VREF 1,5 V** | **~32,6 N·cm** (was ~22 N·cm bij 1,0 V) → factor ~12,5 marge (was factor 8) |

De post "versnellen" is `m·a/2 × r` = 1,636 kg × 0,55 m/s² ÷ 2 wielen × 0,0304 m; de eigen traagheid van de wielen zit er nog niet in, maar die is bij deze marge niet interessant. Beschikbaar koppel schaalt hier lineair mee met de motorstroom (`52 N·cm × I/1,7 A`, dezelfde aanname als bij de vorige VREF-waarde).

Bij 32,6 N·cm en wielradius 3,04 cm is de trekkracht ~10,7 N per wiel (~21,4 N totaal) tegen een gewicht van 16,1 N — dat overschrijdt het gewicht van de kar, dus de **wielen slippen nog eerder** dan bij VREF 1,0 V, en zeker eerder dan dat de motor koppel tekortkomt. VREF = 1,5 V geeft ~4,1 W dissipatie i.p.v. 10,4 W bij vol stroom (was 1,8 W bij 1,0 V). stealthChop volstaat nog steeds: het praktische plafond is ~300 rpm en de kar draait op 60–120 rpm (bij een eventuele snelheidsverdubbeling). De SPREAD-pin hoeft niet verbonden te worden.

#### FIFO-woordformaat

Elk 32-bit woord in de TX-FIFO codeert een heel **segment** in plaats van één stap:

| Bits | Inhoud |
|---|---|
| 15..0 | aantal stappen in dit segment − 1 (max 65536) |
| 31..16 | delay per stap in PIO-cycles (max 65535) |

Daardoor kost een ramp van 2200 stappen maar 256 woorden = **1 kB**. Eén 32-bit woord per stap zou 2200 × 4 = **8800 bytes ≈ 8,6 KiB per ramp** kosten. Vier losse tabellen (op/af voor twee motoren) zouden samen ongeveer **34,4 KiB** vragen, exclusief Python-objectoverhead. Segmentcodering reduceert dit sterk. Een kruisfase tot **97,8 cm** past in één enkel woord.

De PIO-lus is 7 instructies; vaste overhead **5 cycles per stap** (0,43 % bij topsnelheid).

#### Fasen van een beweging

| Fase | Bron | CPU-kosten |
|---|---|---|
| Ramp op | DMA-tabel, 256 woorden | **0** — segmenten van ~2 ms zijn te snel voor MicroPython; DMA is hier vereist en immuun voor GC-pauzes |
| Kruisfase **zonder** bijsturing | zelfde DMA-transfer, 1 woord | **0** |
| Kruisfase **met** bijsturing | CPU pusht 1 woord per 20 ms per motor | ~0,1 % (≈100 `put()`/s) |
| Ramp af | DMA-tabel, 256 woorden | **0** |

Een complete beweging van 50 cm zonder bijsturing is **513 woorden = 2052 bytes in één DMA-transfer** — hetzelfde nul-overhead gedrag als het oude concept, mét ramp. Er is daarbij **geen interrupt**: `stepper_ramp.py` configureert nergens een DMA- of PIO-IRQ. Tijdens de uitvoering doet de CPU niets, en voltooiing wordt gepolld met `busy()`. (De oude `stepper.py` hierboven had wél `sm2.irq`/`sm3.irq`.)

**Bij een lege FIFO stalt `pull(block)` met STEP laag.** Gevolgen:
- de motor houdt zijn positie, er gaat geen stap verloren;
- CPU-latency (ook een GC-pauze van tientallen ms) beïnvloedt de **staptiming niet** — de PIO genereert met hardware-precisie. Te late CPU betekent dat de correctie één slice later komt, geen timingfout;
- loopt de FIFO écht leeg, dan is het gevolg een korte pauze, geen glitch. Dit is netjes degraderend faalgedrag, in tegenstelling tot een CPU-getimede pulsgenerator.

Met 3 slices vooruit in de FIFO is de runway **60 ms** en de regellatentie eveneens ≤60 ms.

**DMA en CPU mogen nooit gelijktijdig in dezelfde FIFO schrijven** — de volgorde zou door elkaar lopen en de twee motoren konden verschillende segmentvolgordes krijgen, waarmee de ramp én de koers onbetrouwbaar worden. Daarom:

- tijdens de opramp pusht de CPU niets; `Move.service()` wacht tot `dma.active()` van **beide** motoren `False` is. De DMA is dan gestopt met *schrijven* terwijl de FIFO nog data bevat — precies de voorsprong die de CPU nodig heeft.
- de ramp-af-DMA wordt pas gestart nadat de CPU is gestopt met pushen.

> Wachten tot de rampstappen ook *uitgevoerd* zijn zou fout zijn: dan loopt de FIFO leeg en pauzeert de motor tussen ramp en kruisfase.

**Brugsegment.** Als de opramp-DMA klaar is met schrijven staan er nog maximaal 4 woorden in de FIFO. Aan het eind van de ramp zitten we op topsnelheid, dus die 4 woorden zijn samen maar ~3 ms — met `service()` elke 10 ms zou de FIFO alsnog leeglopen. Daarom eindigt de opramptabel met één **brugsegment** op kruissnelheid van `BRIDGE_SLICES × SLICE_MS` = 40 ms. Die stappen horen bij de kruisfase maar worden niet bijgestuurd; een correctie 40 ms eerder of later maakt niets uit.

**S-curve:** de snelheid volgt een smoothstep (3p²−2p³) in de afgelegde weg, dus de versnelling is nul aan begin én eind van de ramp — geen koppelschok op de overgangen. Kost niets extra, want de tabel wordt in Python gegenereerd en daarna alleen door DMA afgespeeld. `ACCEL_CM_S2 = 55` bepaalt de ramp-*afstand* (3,28 cm); de piekversnelling is 1,5× = 82 cm/s² = 0,084 g en de ramp *duurt* 0,55 s.

Een beweging korter dan 2 × 3,28 = 6,6 cm haalt de topsnelheid niet en krijgt automatisch een driehoekig profiel.

#### Exacte afstand

Bijsturen verandert **wanneer** stappen komen, niet **hoeveel**. Per motor wordt `committed` bijgehouden: de som van alle weggeschreven `repeat`-waarden. Het afremmpunt wordt op `committed` bepaald, niet op een gemeten positie, dus het **gecommandeerde gemiddelde stappentotaal is exact** — onafhankelijk van wanneer de regellus toevallig aanroept. De *fysieke* afstand is dat niet: microstepping-nauwkeurigheid, wielslip, bandvervorming en de kalibratie van `WHEEL_CIRC` komen daar nog overheen. Per slice geldt `repeat_A + repeat_B = 2 × base`, waardoor het midden van de kar precies `base` stappen opschuift terwijl het verschil de koers verandert.

Beide motoren krijgen per slice dezelfde slice-**duur** (20 ms) en een verschillend stappenaantal; daardoor blijven ze in de tijd synchroon (**berekende** afrondingsfout < 20 µs op 20 ms; nog niet met een logic analyzer nagemeten).

#### Odometrie — signed, want de teller-SM kent de DIR-pin niet

De teller-SM's tellen **STEP-flanken** en weten niets van de richting. Een ruwe pulsteller is daarom géén positie: bij een rotatie op de plaats lopen beide tellers positief op terwijl de wielen tegengesteld draaien. Elke motor houdt daarom naast de monotone pulsteller een **signed positie** bij die bij elke richtingswisseling het teken meeneemt.

| Functie | Betekenis |
|---|---|
| `pio_pos1()` / `pio_pos2()` | monotone pulsteller (ongesigneerd), gebruikt door `busy()` |
| `_Motor.travel()` | signed positie in stappen: vooruit positief, achteruit negatief |
| `distance()` | `(travel_A + travel_B) / 2 × CM_PER_STEP` — een rotatie geeft ~0 cm, achteruit telt negatief |
| `heading()` | `(travel_A − travel_B) / STEPS_PER_DEG` — werkt ook bij een rotatie op de plaats |

> **Let op:** de tellers tellen STEP-pulsen/commando's, geen gegarandeerde fysieke wielverplaatsing. Bij slip of een gemiste motorstap kan de odometrie dus afwijken. De ICM-20948 levert een onafhankelijke meting van draaisnelheid en oriëntatie, maar geen absolute lineaire X/Y-positie; lineaire slip van beide wielen vraagt een externe positiereferentie om rechtstreeks te detecteren.

#### Koerscorrectie — cascade LDR + gyro

Koersverandering komt van een **verschil in stappenaantal** tussen de wielen. Bij fire-and-forget, waar beide motoren aan hetzelfde totaal vastzitten, geeft een snelheidsverschil netto **nul** koersverandering (de kar maakt een boog en komt in dezelfde richting terug). In de kruisfase ligt dat totaal niet vast, dus daar integreert een snelheidsverschil wél tot een blijvende koersverandering.

| Lus | Sensor | Frequentie | Rol |
|---|---|---|---|
| Buiten | LDR A/B-verschil | enkele Hz (1× per 5 slices) | bepaalt **waar** we heen moeten; A ≈ B = recht op de bron. Levert het setpoint voor de draaisnelheid |
| Binnen | ICM-20948 gyro-Z | elke slice (~50 Hz) | onderdrukt **storingen**: hobbels, gleuven, ongelijke vloer, wielslip. Regelt het verschil tussen gewenste en gemeten draaisnelheid weg |

Dit is **geen dubbele besturing**: de LDR bepaalt de richting, de gyro alleen de storingsonderdrukking.

Let op wat de binnenlus wél en niet doet. Hij regelt het verschil tussen gewenste en gemeten **draaisnelheid** weg, dus hij dempt een verstoring *zolang die plaatsvindt*. Hij integreert geen hoekfout, dus de verdraaiing die er onderaan de streep uit komt wordt daarna niet teruggedraaid; de LDR-buitenlus doet dat. Zonder LDR (`damp_yaw_rate()`) is er dus **geen koershouden** — alleen demping, met bovendien blijvende drift door gyrobias. Bij een kortdurend afgedekte lichtbron blijft de kar daarom ongeveer rechtdoor gaan, maar hij komt niet op de oude koers terug.

De **magnetometer/kompas** wordt tijdens het rijden expres níet gebruikt — de stappenmotoren verstoren het veld (zie de ICM-20948-stappenmotorkalibratie). Het kompas is voor de terugweg, waar een absolute koers nodig is.

De **acceleratiemeter** wordt níet voor slipdetectie gebruikt. Dat idee — "stappen zonder versnelling betekent slip" — werkt niet: bij constante snelheid is de voorwaartse versnelling per definitie nul, dus normaal rijden en volledig doorslippen zien er identiek uit.

Wat er wél in zit is een **koersvolgfout** op gyro-Z: wijkt de gemeten draaisnelheid aanhoudend af van wat er werkelijk is weggeschreven, dan staat `HeadingController.yaw_tracking_error` op `True`. Dat is een *aanwijzing*, geen slipbewijs — regeldynamiek, gyrovertraging, verzadiging en een verkeerde gain geven hetzelfde beeld. Lineaire slip (beide wielen recht vooruit) is er sowieso niet mee te zien; dat vraagt een externe positiereferentie.

**Stuurgezag:** bij een snelheidsdifferentie van ±20 % is de draaisnelheid ±32 °/s; bij ±5 % is dat ±8 °/s. Resolutie 0,0063° (1 stap verschil). Die 32 °/s geldt **bij topsnelheid**: het gezag is een fractie van de rijsnelheid en schaalt dus evenredig mee (bij 5 cm/s nog 8,4 °/s). `turn_authority_deg_s(rate)` rekent dat uit en `Move()` zet er het plafond van de `HeadingController` mee.

#### Waarom niet de PIO-klok variëren

Het alternatief — `SMn_CLKDIV` tijdens runtime wijzigen — is bewust **niet** gebruikt, ook al is het technisch mogelijk via `machine.mem32`:
- het zit buiten het datapad, dus niet synchroon met de segmentgrenzen;
- de stappenaantallen zijn dan niet meer exact bekend;
- de delay-waarden staan in PIO-cycles, dus een klokwijziging herschaalt de rampatabel onderweg (en de versnelling schaalt met f²).

Als globale **snelheids-override** (alles langzamer, bv. bij een obstakel) blijft de klokdeler wel bruikbaar.

#### Publieke API

| Functie | Beschrijving |
|---|---|
| `mov(dir, speed, dist)` | Beide motoren, fire-and-forget mét ramp, nul CPU-overhead |
| `s1(dir, speed, dist)` / `s2(...)` | Idem, één motor |
| `rotate(dir, speed, dist)` | Draai op de as, `dist` = booglengte per wiel in cm |
| `rotate_deg(graden, speed)` | Draai op de as over een hoek. Positief = rechts |
| `rotate_deg_gyro(graden, gyro_rate, speed=5)` | Draai op de as, gestuurd op de **gyro** (`gyro_rate = gyro_z_deg_s(sensor)`). Remt op de gyrohoek met een onderweg geleerde ondergrondfactor `k` en corrigeert daarna langzaam tot ±0,5°. Nodig omdat de stappenhoek afhangt van ondergrond en draairichting: `rotate_deg(360)` gaf op gladde vloer 311–370°, op een ruwe mat 335°. Getest 2026-10-21 op gladde vloer: ±360° met fout 0,33/0,38° (laser 3 mm / 6 mm op 50 cm). Blokkeert ~8,5 s per 360° bij 5 cm/s |
| `drive(dist, speed, correction=fn)` | Beweging **met** doorlopende bijsturing; geeft een `Move` terug |
| `adrive(...)` | asyncio-variant van `drive()` |
| `Move.service()` | Vul de FIFO's bij en pas de correctie toe. ≥1× per 10 ms aanroepen. `False` = klaar |
| `Move.finish()` | Breek de beweging af en rem netjes af — ook tijdens de opramp, waar eerst de lopende DMA transactioneel wordt gewist en daarna vanaf de wérkelijke snelheid wordt afgeremd |
| `HeadingController(ldr_diff, gyro_rate)` | Cascade-koersregelaar. Geef de **controller zelf** mee aan `correction=`: dan zet `Move()` zijn stuurgezag op de werkelijke rijsnelheid en krijgt hij terugkoppeling over wat er is weggeschreven |
| `gyro_z_deg_s(sensor, sign=None)` | **Vereist** rond de ICM-20948: de driver levert radialen/s, de regelaar rekent in graden/s. Past `GYRO_Z_SIGN` toe |
| `damp_yaw_rate(gyro_rate)` | Demping van de draaisnelheid op alleen de gyro. **Houdt geen koers vast** — heette daarom eerder ten onrechte `hold_heading()`; zie de cascade-uitleg hierboven |
| `turn_authority_deg_s(rate)` | Maximale draaisnelheid bij een gegeven rijsnelheid |
| `halt()` (= `stop()`) | Onmiddellijke stop, drivers blijven **aan**: de motoren houden hun positie. Dit is het gedrag van `stepper.stop()` |
| `brake()` | Nette stop: remt af vanaf de **geschatte** huidige snelheid (uit de voortgang door het profiel) |
| `emergency_stop()` | Noodstop: drivers **uit**, DMA stil, FIFO's leeg. Motoren lopen vrij, de kar kan doorrollen |
| `distance()` / `heading()` | Signed odometrie uit de hardware-tellers. `heading()` is positief naar rechts, hetzelfde teken als `rotate_deg()` en als de bijsturing |
| `creep(dist, speed)` | Kleine correctiebeweging; de enige functie met een **signed** afstand |
| `busy()` | True zolang niet alle weggeschreven stappen uitgestuurd zijn |
| `stopping_distance_cm(speed)` | Afstand die de kar ná `finish()` nog aflegt: afremramp + wat al in de FIFO's staat |
| `info()` | Print alle afgeleide ontwerpgetallen (geen hardware nodig) |
| `meet_frequentie()` | Meet de werkelijke STEP-frequentie tegen `_delay_for()`, om `CYCLES_FIXED` te verifiëren |

**Op tijd beginnen met afremmen.** `finish()` stopt niet onmiddellijk — de afremramp en de al weggeschreven slices liggen vast:

| Snelheid | afremramp | in FIFO | **committed** | + ultrasoonlatentie (50 ms) |
|---|---|---|---|---|
| 19,1 cm/s | 3,28 cm | 1,15 cm | **4,43 cm** | 0,96 cm |
| 10 cm/s | 0,88 cm | 0,60 cm | **1,48 cm** | 0,50 cm |
| 5 cm/s | 0,19 cm | 0,30 cm | **0,49 cm** | 0,25 cm |

```python
doel = approach.brake_target_cm(snelheid)   # lib/gripper/approach.py
cm, kind = ultrasoon.read_cm()
if kind == 'ok' and cm <= doel:
    mv.finish()
```

Rem daarom voor de laatste ~25 cm af naar 5 cm/s: dat brengt de stoponzekerheid van 5,4 cm naar 0,74 cm, en dat is robuuster dan proberen 4,43 cm exact te voorspellen.

> Een volledige stap-voor-stap uitleg van de PIO/DMA/FIFO-werking en van het sturen staat in [stepper_ramp.md](stepper_ramp.md).

Ongeldige invoer wordt geweigerd met `ValueError` (onbekende richting, snelheid ≤ 0, acceleratie ≤ 0, niet-eindige getallen). Een nulafstand geeft `False` terug zonder de hardware aan te raken — een DMA-transfer met `count=0` is firmware-afhankelijk gedrag en wordt vermeden. Een nieuw commando **overschrijft** een lopende beweging (er wordt niet geblokkeerd tot die klaar is).

Een gevraagde snelheid onder `V_START_CM_S` wordt gerespecteerd en levert géén ramp op: de startsnelheid is een *bovengrens* voor veilig starten, niet een minimum.

#### Kentallen

| | |
|---|---|
| Topsnelheid 12800 stappen/s | delay 1167 cycles, resolutie 0,085 % |
| Startsnelheid 1280 stappen/s | delay 11714 cycles |
| Ramp | 2200 stappen = 3,28 cm, 256 segmenten, max snelheidssprong 1,78 % per segment |
| Kruis-slice | 20 ms = 256 stappen |
| 360° op de plaats | 28632 stappen per wiel = 2,24 wielomwentelingen = 2,24 s bij 1 omw/s |
| Noodstop | `ENA` hoog + `dma.active(0)` + `sm.init()` om de FIFO te wissen |

#### Odometriekalibratie (nog uit te voeren)

Twee kalibraties, in te passen in de kalibratiesessie. Zonder deze stuurt de kar structureel scheef, hoe goed de ramp ook is:

1. **Afstandsschaal** — rijd een opgemeten 1,00 m, meet de werkelijk afgelegde afstand, corrigeer `WHEEL_CIRC`. Vangt zowel de resterende meetfout als de belaste rolomtrek. **Alternatief zonder meetlint/1 m vrije ruimte:** laat de kar een bekend aantal stappen recht op een vaste wand af rijden en lees de ultrasoonsensor vóór en na (`lib/ultrasoon/ultrasoon.py` → `read_cm()`, 0,1 cm resolutie); het verschil is de werkelijk afgelegde afstand. Werkt ook over kortere afstand (bv. 30–40 cm), dus geschikt als de kar aan een korte kabel (USB) hangt.
   > **[GETEST, CORRECTIE 2026-11-02] Eerste poging (2026-11-01) leek niet bruikbaar, maar de echte oorzaak was een firmware-bug, niet de omgeving.** 30 cm gecommandeerd, ultrasoon-vóór/-ná gaf maar 17,3 cm verschil — een meetlint bevestigde dat de kar daadwerkelijk ~30 cm reed. Destijds toegeschreven aan de omgeving/bundelhoek. **Echte oorzaak, gevonden 2026-11-02:** `lib/ultrasoon/ultrasoon.py` had een factor-2-bug in de tijdmeting (zie `ultrasoon.py` hieronder) — elke ultrasoon-afstand kwam ~2x te laag uit, dus ook het vóór/ná-verschil. Met de factor-2-fout erin zou het verwachte verschil ongeveer 15 cm zijn geweest (17,3 gemeten) — dat past veel beter dan een omgevingsverklaring. **Met de fix (bevestigd op hardware: sensor las 20,8cm, meetlint klopte exact) is de ultrasoon-methode voor `WHEEL_CIRC` waarschijnlijk wél bruikbaar** — nog niet herhaald met de gefixte sensor.
2. **Rotatieschaal** — commandeer exact 360° (28632 stappen per wiel, tegengesteld), meet de resthoek met de ICM-20948, corrigeer `TRACK_WIDTH`. De effectieve spoorbreedte is door tyre-scrub meestal 1–5 % groter dan de geometrische 136 mm.
   > **[GEMETEN] Herijkt 2026-11-01 na de nieuwe banden, iteratief met 3 metingen.** `rotate_deg(360)` kwam volgens het kompas (magnetometer-heading vóór/ná, ±5° absolute nauwkeurigheid) met de oude 11,26cm maar tot 321,9° (-38,1°) — visueel bevestigd door de gebruiker ("ca 30 graden te weinig") → voorstel 12,59cm. Herhaling met 12,59cm gaf nog +9,95° op 360° → voorstel 12,25cm. Een derde meting over 3 omwentelingen (1080° in één commando, zodat de vaste ±5° kompasruis relatief kleiner wordt t.o.v. het signaal) gaf +34,85° op 1080° → 12,20cm, in lijn met de 12,25-herhaling. **Eindwaarde: `TRACK_WIDTH_EFF = 12,20 cm`** (was 11,26 cm). Bijgewerkt in `lib/stepper/stepper.py`, `lib/stepper/stepper_ramp.py` én `lib/LDR/ldr_scan_isr.py` (`WHEEL_BASE_CM`, moet gelijk blijven). De scan-richtingscorrecties `ROT_SCALE_L`/`ROT_SCALE_R` in `ldr_scan_isr.py` zijn inmiddels ook hermeten (zie hieronder) — beide naar 1,0, de links/rechts-asymmetrie is met de nieuwe banden verdwenen.

> **Band-aanpassing uitgevoerd (2026-11-01):** nieuwe TPU-banden (2 perimeters, 10% vulling, radius +0,5mm, profiel verwijderd) gemonteerd. De horizontale laserlijn staat nog steeds iets te laag — niet verder opgelost, geaccepteerd, want de **verticale** lijn (die telt voor koers/scan-uitlijning) is goed. Direct na montage leek `WHEEL_CIRC` nog te kloppen (30cm meetlint-check), maar dat was gemeten met een nog **niet goed afgesteld zwenkwiel**; na het afstellen van het zwenkwiel (dezelfde dag, los van de bandenwissel) bleek de werkelijke afstand structureel +11,7% (33,5cm i.p.v. 30cm commando), bij meerdere snelheden — dus een echte `WHEEL_CIRC`-verschuiving (19,1 → **21,33 cm**), geen snelheidsslip. `TRACK_WIDTH_EFF`/`WHEEL_BASE_CM` zijn proportioneel meegeschaald en met het kompas herbevestigd (12,20 → **13,66 cm**). Een volledige 1,00 m-herkalibratie (nauwkeuriger dan de 30cm-meetlint-check) is nog niet gedaan. De 370°-scan is herverifieerd vóór deze zwenkwiel-correctie (zie hieronder) — de closed-loop null-seek compenseert een resterende schaalfout bij de laatste graden, dus die uitkomst blijft geldig, maar een herhaling met de huidige constanten is niet gedaan. De `bundel()`-hertest is bewust **overgeslagen** (2026-11-01, gebruikersbeslissing): `bundel()` meet een eigenschap van de lichtbron zelf (de bundelbreedte `w`), niet van de kar/banden.

#### Koersvolgfout (voorheen "slipdetectie")

`HeadingController.yaw_tracking_error` wordt gezet als de **gemeten** draaisnelheid aanhoudend (10 ticks) meer dan 8 °/s afwijkt van de draaisnelheid die er **werkelijk is weggeschreven**.

Twee dingen daarbij, waar dit eerder misging:

- **Vergelijk met wat er echt gebeurd is, niet met het setpoint.** Het stuurgezag is een fractie van de rijsnelheid, dus bij lage snelheid is er veel minder gezag dan de ±32 °/s bij topsnelheid. Werd er tegen het geklemde setpoint vergeleken, dan kon de regelaar 25 °/s "commanderen" terwijl de wielen er fysiek maar ~8 °/s konden leveren — en dat verschil las als slip. `Move()` zet daarom het plafond op `turn_authority_deg_s(r1)` en meldt via `note_applied()` terug wat er na afronden en aftoppen echt is weggeschreven.
- **Een afwijking is geen slipbewijs.** Regeldynamiek, gyrovertraging, verzadiging en een verkeerd afgestelde gain geven exact hetzelfde beeld. De vlag heet daarom `yaw_tracking_error` en niet `slipping`.

> Wat níet werkt: "motor actief + weinig voorwaartse versnelling". Bij constante snelheid is de voorwaartse versnelling immers nul, dus die test zou de hele kruisfase als slip melden. **Lineaire** slip (beide wielen slippen recht vooruit) is met wielodometrie en een IMU principieel niet te zien; daarvoor is een externe positiereferentie nodig.

#### Tests

[`tests/test_stepper_ramp_math.py`](tests/test_stepper_ramp_math.py) — **226 pure-Python tests, geen hardware nodig** (`machine` en `rp2` worden gestubd, draait ook op de PC met CPython):

```
python3 tests/test_stepper_ramp_math.py
```

Gedekt: exact stappentotaal van `ramp_words()` / `cruise_words()` / `profile_words()` over het hele afstandsbereik (0 t/m 200 000 stappen), monotone snelheid in beide ramprichtingen, delay- en repeat-velden binnen bereik, driehoeksprofiel, nulafstanden, invoervalidatie, de slice-rekenkunde (gelijke duur, exact midden), de signed odometrie bij rotatie en achteruit, `Move.finish()`, en de DMA → CPU overgang (dat de CPU niet pusht zolang de DMA nog schrijft).

Als regressie ook de drie toestandsfouten die hierin zaten: `finish()` tijdens de opramp-DMA (waarbij `busy()` eeuwig `True` bleef), een nieuw commando tijdens een lopende beweging (DIR en tellers gingen om zonder eerst te stoppen), en de tekenconventie (`rotate_deg(+90)` gaf `heading() = −90`).

[`tests/test_gripper_geometry.py`](tests/test_gripper_geometry.py) — 32 tests voor de grijpergeometrie, eveneens zonder hardware.

#### Nog te verifiëren op hardware

- **Drie losse tekenconventies.** Ze corrigeren verschillende fouten en horen dus niet in één constante — een omgekeerd gemonteerde ICM-20948 vraagt een ander gyroteken zonder dat er iets mankeert aan de motorbekabeling. Publiek geldt overal: **positief = naar rechts**.
  - `MOTOR_TURN_SIGN` (+1 / −1): welke fysieke motor links of rechts zit. Test: `rotate_deg(+90)` moet naar **rechts** draaien en `heading()` moet daarna ≈ +90 geven.
  - `GYRO_Z_SIGN` (+1 / −1): opgeheven wielen, draai de kar met de hand naar rechts — `gyro_z_deg_s(sensor)()` moet **positief** zijn.
  - `LDR_DIFF_SIGN` (+1 / −1): houd een lamp rechts van de kar — `ldr_diff()` moet **positief** zijn.
- `CYCLES_FIXED = 13`: de vaste PIO-cyclusoverhead **per stap binnen een segment** (STEP hoog `mov[7]` + `nop[2]` = 11, delaylus = delay + 1, `jmp(y_dec)` = 1). De STEP-puls was eerst 3 cycles (200 ns); daarmee miste de TMC2209 ~40 % van de pulsen (`rotate_deg(+90)` draaide 54°). Met 733 ns, zoals `stepper.py`: 90,8° (gemeten 2026-10-21). Daar komt per **segmentovergang** nog 4 cycles bij voor `pull`/`out`/`out`/`mov`, die niet in de formule zitten; de effectieve overhead is dus `13 + 4/repeat`. Bij de 256 rampsegmenten is dat 0,02 %, bij segmenten van 1 stap 0,4 %.

  **Op hardware gemeten (2026-11-01, `meet_frequentie()`, aandrijfwielen vrij van de grond):** bij 5 cm/s afwijking −0,03 % (impliceert `CYCLES_FIXED≈13,7`), bij topsnelheid 19,1 cm/s afwijking −0,21 % (impliceert `≈15,4`). De overhead is dus licht snelheidsafhankelijk — niet helemaal "fixed" — maar de afwijking blijft in beide gevallen klein. `CYCLES_FIXED=13` **ongewijzigd gelaten**: bijstellen zou de nauwkeurigheid niet merkbaar verbeteren. Geen logic analyzer gebruikt (niet beschikbaar); de pulsbreedte (733ns) en eventueel wegvallende stappen bij 1/2/8-staps-segmenten zijn dus nog niet onafhankelijk bevestigd.
- Maximale startsnelheid en maximale versnelling, met de ICM-20948 als onafhankelijke referentie (de PIO-teller kan een stall niet zien). De aangenomen 0,1 omw/s is conservatief — 20 volle stappen/s ligt ruim binnen het pull-in gebied van elke NEMA 17.
- **Snelheidsverdubbeling (2026-09-19).** Met VREF 1,0→1,5 V en de motor nu ook echt op 24 V i.p.v. eerdere 12V-bankproeven is `V_MAX_CM_S` elektrisch ruim onderbouwd te verdubbelen (19,1 → 38,2 cm/s, zie *Ontwerpbasis*/koppelbegroting hierboven) — bewust nog niet doorgevoerd in `stepper_ramp.py`, want dat verandert ook ramptijd, remweg (`stopping_distance_cm()`) en alle kentallen die op 19,1 cm/s gebaseerd zijn. Eerst hier valideren, dan pas `V_MAX_CM_S` aanpassen én de kentallen-tabel herzien.
- Regelversterkingen `kp_ldr` en `kp_gyro`. De standaard `kp_ldr = 25` geeft bij een vol LDR-verschil 25 °/s, net onder het plafond van 32,2 °/s, dus de regelaar verzadigt normaal niet.
- `fifo_join=PIO.JOIN_TX` is **niet** gebruikt (niet geverifieerd in deze MicroPython-versie). Werkt het, dan verdubbelt de FIFO-runway van 60 naar 140 ms.

---

### `lib/servo/servo_crl.py`

`ServoController` klasse voor 3× MG996R servo (servo 1, 2, 4) + kruishaarlaser.

**Init:** `sc = ServoController()` — alle servo's gaan direct naar rustpositie.

**Kalibratie (duty %), per servo — handmatig gekalibreerd 2026-09-19:**

Bron: [`config.json`](config.json) (sectie `"servo"`). `lib/servo/servo_crl.py` leest dit bestand bij het opstarten; ontbreekt het (of de servo-sectie erin), dan gelden dezelfde waarden als hardgecodeerde fallback (`DEFAULT_REST_PCT`/`DEFAULT_MAX_PCT` in dat bestand). **Elke servo heeft nu zijn eigen duty-bereik** (`pct_min[nr]`/`pct_max[nr]`) — dit vervangt de oude, gedeelde 2,5–12,5%-mapping die niet bij de werkelijke hardware paste.

| Servo | GPIO | Functie | Rust = 0° (duty%) | Max = 180° (duty%) | Overig |
|---|---|---|---|---|---|
| 1 | GPIO2 | Onderste scharnier arm (schouder) | 3,08% (ingetrokken) | 13,0% (gemeten uiterste) | Horizontaal gestrekt: 12,5% (`horizontal_pct`, losse referentiepositie — zit niet in de graden-mapping) |
| 2 | GPIO3 | Bovenste scharnier arm (elleboog) | 2,6% (ingetrokken) | 13,0% (gemeten uiterste) | — |
| 4 | GPIO22 | Grijper | 3,0% (maximaal open) | 8,6% (maximaal dicht) | Rust = open, zodat de grijper bij `servo_rest()` teruggaat naar de open stand |

`rest_pct[nr]` is een **losse, vrij aanpasbare** waarde (initieel gelijk aan `pct_min[nr]`, dus rust ligt bij 0°) — `set_rest_pct()` verandert alleen waar "rust" naartoe wijst, niet de onderliggende graden↔duty-mapping (`pct_min`/`pct_max` zelf), zodat de huidige fysieke positie van een servo niet ongewild springt zodra de rustwaarde wijzigt.

> **"Graden" is een genormaliseerde schaal, geen letterlijke hoekmeting.** De werkelijke mechanische slag van de gebruikte servo's is iets **groter dan 180°**. `servo_pos()`/`_deg_to_pct()` verdelen 0–180° lineair tussen `pct_min[nr]` (rust) en `pct_max[nr]` (max) — dat zijn de betrouwbare, gemeten ankerpunten; "180°" zelf is puur een normalisatie-eenheid, geen exacte fysieke hoek.

> **Correctie:** de eerder in `te_doen_NL.md` genoemde "grijper nooit meer dan 90° open"-veiligheidsgrens klopt niet (bevestigd door de gebruiker) en is losgelaten. De harde `pct_min`/`pct_max`-klem per servo (hierboven) is de eigenlijke veiligheidsgrens en vervangt een aparte hoek-gebaseerde regel.

**PWM-tick:** GPIO5 (INPUT) moet fysiek verbonden zijn met GPIO2 (servo1 PWM). De **rising edge** triggert de servo-update ISR @ 50 Hz — bewust niet de falling edge, die verschuift met de gecommandeerde servohoek (zie `lib/servo/servo_crl.py`). Via `attach_tick_callback()` kan een externe, allocatievrije functie op dezelfde harde IRQ meeliften; dat wordt gebruikt voor fase-gesynchroniseerde LDR-sampling, zie *Rijden naar de lichtbron met LDR-correctie* → **Fase-gesynchroniseerde achtergrond-sampling** hieronder.

**Publieke methoden:**

| Methode | Beschrijving |
|---|---|
| `servo_pos(nr, graden, graden_per_sec)` | Relatief t.o.v. rust (nooit onder rust). Voorbeeld: `servo_pos(1, 30)` → rust+30° |
| `servo_rest(nr=None)` | Terug naar rust. Zonder argument: volgorde 4→1→2 @ 20°/s |
| `set_rest_pct(nr, pct)` | Stel rustpositie in als duty-%, geklemd tussen `pct_min[nr]`/`pct_max[nr]` van díe servo |
| `servo_cur(mA, graden_per_sec)` | **SETPOINT-modus**: PI-regelaar houdt servo 4 op ingestelde stroom |
| `servo_cur_limit(mA)` | **LIMIT-modus**: positie is leidend, stroom wordt begrensd door PI-limiter |
| `update_cur_limit(mA, reset_integrator)` | Pas stroomlimiet aan tijdens runtime |
| `clear_cur_limit()` | Zet LIMIT-modus uit |
| `stop_cur()` | Zet SETPOINT-modus uit |
| `laser_power(percent)` | Laser duty-cycle 0–100% via MOSFET |
| `laser_off()` | Laser uit |
| `close()` | Deinit alle PWM en verwijder IRQ |

**Stroomregeling servo 4 (grijper):**
- Shunt: 0,1 Ω, niet-inverterende opamp gain `1 + 47 kΩ / 3,9 kΩ = 13,05×` (in software 13,0×), gemeten op ADC2 (GPIO28).
- Terugrekening: `I = V_ADC / (R_shunt × gain)`; bij 1 A is `V_ADC ≈ 1,3 V`.
- EMA-filter (α=0,2) op de gemeten stroom.
- SETPOINT-modus: PI stuurt positie bij zodat stroom op setpoint blijft.
- LIMIT-modus: positie is leidend; PI-limiter trekt terug als stroom de limiet overschrijdt.
- **[BEKENDE BEPERKING, gevonden 2026-11-12]** de LIMIT-modus reageert TE TRAAG om een snelle stroomopbouw af te remmen bij een directe sprong naar een ver doel (bv. `servo_pos(4, 180, ...)` vanuit rust). Doorgerekend (`LKp=0,05`, `LKi_s=0,3`, `limit_deadband=30mA`): bij 300mA overschrijding duurt het ~0,2-0,3s voordat de correctie (`bias_deg`) de normale stapgrootte (`speed*dt`) zelfs maar inhaalt, laat staan de target voldoende terugtrekt. Hardware-waarneming (`tests/test_autodrive.py`'s eerste grijp-aanpak): stroom liep door tot ~500mA, 2,5× de ingestelde 200mA-limiet, voordat er enig effect zichtbaar was. `tests/test_autodrive.py`'s `grijp_dicht()` omzeilt dit nu met kleine stappen (`GRIJP_STAP_GRAD=2°`) en een eigen, snelle stroomcheck na elke stap i.p.v. op de LIMIT-modus te vertrouwen; diagnosetool: `tests/test_grijpstroom.py`. De LIMIT-modus zelf (`LKp`/`LKi_s`-afstemming) is NIET aangepast — dat raakt elk gebruik ervan in het project, dus bewust buiten scope gelaten.

**`config.json` (projectroot):** centraal configuratiebestand voor kalibratiewaarden. Secties: `"servo"` (per servo-nummer als string-key `rest_pct`/`max_pct`/optioneel `horizontal_pct`), `"ldr"` (`r_fixed_ohm`, `b_gamma`/`b_ln_c`, `gamma`/`beam_w_deg`, `rot_scale`/`rot_scale_l`/`rot_scale_r`), `"icm20948"` (`mag_offset`/`mag_scale`/`mount`), `"vl53l1x"` (`range_scale_correction`) en `"stepper"` (`wheel_circ_cm`, `track_width_cm`, `track_width_eff_cm`, `cycles_fixed`, `v_max_cm_s`/`v_start_cm_s`/`accel_cm_s2`, `motor_turn_sign`/`gyro_z_sign`/`ldr_diff_sign`). Elke module leest zijn eigen sectie bij het opstarten via een `_load_X_config()`-functie die bij een ontbrekend bestand of sectie altijd `{}` teruggeeft (nooit een crash); de in de code zelf aanwezige constante is dan de fallback. `"stepper"`.`track_width_eff_cm` is de ENIGE bron voor zowel `TRACK_WIDTH_EFF` in `lib/stepper/stepper_ramp.py`/`lib/stepper/stepper.py` als `WHEEL_BASE_CM` in `lib/LDR/ldr_scan_isr.py` — voorheen twee losse constanten die handmatig gelijk gehouden moesten worden. Netwerk-sectie (SSID/wachtwoord) is nog niet geïmplementeerd (zie de betreffende to-do-items).

---

### `lib/ultrasoon/ultrasoon.py`

Ultrasoonsensor RCWL-1601 via PIO (SM4). Meet asynchroon in de achtergrond met ping-pong buffer.

**Config:**
- `PIO_FREQ_HZ = 2 MHz`
- `INTERVAL_MS = 50` — meetinterval
- `TIMEOUT_US = 30 000` — maximale echo-wachttijd (≈ 5 m)

**Publieke functies:**

| Functie | Retourwaarde | Beschrijving |
|---|---|---|
| `read_us()` | `(us, kind)` | kind: `'ok'`, `'timeout'`, `'overflow'` |
| `read_cm()` | `(cm, kind)` | Afstand in cm, afgerond op 0,1 cm |

> **[BUG GEVONDEN EN GEFIXT, 2026-11-02] Factor-2-fout in de tijdmeting.** Gebruiker meldde dat `read_cm()` structureel ~2x te laag uitkwam (10cm gemeten was in werkelijkheid 20cm). Oorzaak: de `COUNT_HIGH`/`WAIT_RISE`-telllussen in `usonic_pio()` kosten **2 PIO-cycli per aftelling** (`jmp(pin,...)` + `jmp(x_dec,...)`), dus bij `PIO_FREQ_HZ=2MHz` komt 1 aftelling overeen met **1 µs**, niet 0,5 µs. De code deelde de tellerwaarde echter door `_PIO_SCALE=2` (in `read_us()`) en vermenigvuldigde de timeout-drempel ermee (`_TIMEOUT_CYCLES = TIMEOUT_US * _PIO_SCALE`), alsof 1 aftelling een halve µs was — dat halveerde de gemeten afstand en verdubbelde de werkelijke timeout (60ms i.p.v. de bedoelde 30ms). **Fix:** beide toepassingen van `_PIO_SCALE` op deze teller verwijderd (`_TIMEOUT_CYCLES = TIMEOUT_US`, `measured_us = measured_cycles`). Bevestigd op hardware: sensor las na de fix 20,8cm, meetlint klopte exact. **Dit verklaart ook waarom de eerdere ultrasoon-gebaseerde `WHEEL_CIRC`-poging (2026-11-01) een te klein vóór/ná-verschil gaf** — zie *Odometriekalibratie* hierboven; dat werd destijds ten onrechte aan de omgeving toegeschreven.
>
> **Gevolg voor al het eerdere ultrasoon-gebruik:** elke eerder gemeten of gelogde `read_cm()`/`read_us()`-waarde van vóór 2026-11-02 was ~2x te laag — dit raakt `STOP_DIST_CM`, elke afstandsbeslissing op basis van de ultrasoon, en elke eerdere test die de ultrasoon als referentie gebruikte. **[TE VERIFIËREN]** welke constanten/metingen die hierdoor geraakt zijn opnieuw bekeken moeten worden.
| `stop()` | — | Stop de SM |

> **API-conventie:** `read_us()` en `read_cm()` retourneren altijd een tuple `(waarde, kind)`. Controleer `kind == 'ok'` voordat de waarde numeriek wordt gebruikt; bij `timeout` of `overflow` mag de afstand niet als geldig getal in de regelaar terechtkomen.

De ldr-scan routine gebruikt inmiddels een eigen PIO-blok (SM8, zie tabel hierboven) in plaats van hetzelfde blok als de ultrasoonsensor (SM4) — de RP2350 heeft 3 onafhankelijke PIO-blokken. Hiermee is het eerder gemelde PIO-conflict tussen ultrasoon en ldr-scan opgelost; SM4 hoeft niet meer gestopt te worden tijdens de LDR-scan.

---

### `lib/LDR/ldr_scan_isr.py`

LDR-scan module. Draait het karretje via `stepper.rotate()`, samples LDR A en B synchroon met een PIO-klok (SM8 / PIO2 SM0) via ISR.

**Status: herzien algoritme geïmplementeerd; nog op hardware verifiëren.**

**Scan-algoritme (herzien):**

1. **Volledige-omwentelingsscan (370°).** Draai in één richting 370° en sample beide LDR's apart. Geen pre-roll/terugdraaien vooraf: een volle omwenteling bevat altijd het maximum en de 10° overlap houdt een piek rond 0°/360° van de rand af. De 0–10° regio komt twee keer in de buffer voor; de helderste geldige A−B-nuldoorgang wordt gekozen.
   - *Randvoorwaarde:* de kar moet vrij op zijn as kunnen draaien (differentieel, `WHEEL_BASE_CM`) zonder kabels die bij 360°+ mee-twisten.
2. **Grove piekbepaling per LDR.** De LDR's staan horizontaal uit elkaar, dus er ontstaan twee helderheidsmaxima; de richting van de bron ligt op het **kruispunt A ≈ B** (na gain-correctie), niet op het maximum van de som. Zie ook de "Rijden naar de lichtbron"-sectie.
3. **Kortste weg terug (idee 2).** Na 370° staat de kar op eindhoek 370°; naar piekhoek θ is terugdraaien `370 − θ` en doordraaien `(θ − 10) mod 360`. Kies de kleinste. Laat de laatste graden altijd in dezelfde richting eindigen (bv. altijd in scan-richting; bij terugdraaien iets voorbij en dan vooruit terug), zodat de backlash constant en kalibreerbaar is.
4. **Closed-loop eindpositie via null-seek A−B (idee 3).** Grof naar de verwachte piekpositie op stappen (open-loop), daarna in kleine stapjes bijregelen met `measure_now()`. Gebruik hierbij **niet** de opgeslagen maximum-magnitude als drempel (de bewegings-scan smeert de piek uit, en de absolute helderheid kan intussen gedrift zijn), maar zoek de **nuldoorgang van het verschil A−B** (na gain-correctie):
   - Het verschilsignaal is scherper dan de vlakke som-piek → betere hoekresolutie.
   - Het is ongevoelig voor absolute helderheidsdrift (dimt het licht, dan zakt de som maar blijft de nul op dezelfde hoek).
   - Begrens de fijnregeling tot een venster rond de verwachte positie (bv. ±15°); vind je binnen het venster geen duidelijke nuldoorgang, val dan terug op de stappen-target. Dit voorkomt weglopen bij licht-verandering/ruis.
   Dit corrigeert stepper-slip: de kar draait tot de LDR's daadwerkelijk de uitgelijnde toestand meten, niet tot een geteld stappen-aantal.

**Config:**
- `LDR_PIN_A = GPIO26`, `LDR_PIN_B = GPIO27`
- `WHEEL_BASE_CM = 12,20 cm` — effectieve spoorbreedte, voor graden→cm omrekening. **Stond op 18,5 cm** (370°-scan draaide 503°), daarna op de geometrische 13,6 cm (nog ~21 % te veel, gyro-meting 2026-10-21), daarna op 11,26 cm (gemeten, oude banden), en **herijkt naar 12,20 cm op 2026-11-01** na de nieuwe banden (zie *Odometriekalibratie* en `TRACK_WIDTH_EFF` in `stepper_ramp.py`). Moet gelijk blijven aan `TRACK_WIDTH_EFF` in `stepper_ramp.py`; een restcorrectie die alleen voor de scan geldt, hoort in `ROT_SCALE`.
- `ROT_SCALE_L = 1,0`, `ROT_SCALE_R = 1,0` — correctie per draairichting. **Hermeten 2026-11-01** na de nieuwe banden (kompasmeting, `rotate_deg(+360)`/`rotate_deg(-360)`): rechtsom 357,1°, linksom 357,6° — beide ~0,7-0,8% van 360°, binnen de kompasruis (±5°) van elkaar en van 1,0, dus geen richtingsafhankelijke correctie meer. Oude meting (2026-10-21, OUDE banden) met `stepper.rotate()` 360° bij 5 cm/s: rechtsom 360,0°, linksom 370,1° en 369,8° op de gyro (laserstip 8 cm verder op 50 cm ≈ 9,1°) — toen draaide de kar linksom nog ~2,7 % verder, waarschijnlijk door het zwenkwiel en de gewichtsverdeling; met het nieuwe profielloze/gekroonde loopvlak is die asymmetrie kennelijk verdwenen.
- `RETURN_FORWARD_ONLY = True` — na de scan altijd doordraaien in scanrichting naar de lamp in plaats van de kortste weg. Bij een richtingswissel klapt het zwenkwiel om (ruk en slip).
- **[CONFIG]** `LDR_R_FIXED_OHM = 47 000` — pull-up naar 3V3 (R29/R30), ook in `config.json` → `"ldr"`. **Geschiedenis: 10 000 → 1000 → 10 000 → 47 000.** Met de huidige lamp loopt de LDR van ~4,7 kΩ (15 cm) tot ~450 kΩ (4 m); 47 kΩ ligt op het geometrisch midden en geeft ~350–1000 echte 12-bit codes per e-voud over dat hele bereik (rond 0° ≈ 16–46 codes per graad koersfout). 200 kΩ wint boven ~2 m, maar zakt bij 13 cm (grijpafstand) van ~16 naar ~4 codes per graad. Oude toelichting: De stap naar 1 kΩ was voor meer resolutie op de bundelas (1 kΩ geeft ~9,1–16,7 % full-scale i.p.v. ~0,99–1,96 % bij 10 kΩ voor een LDR van 100–200 Ω, ca. 372–683 tegen 41–80 echte 12-bit counts), maar is met de nieuwe, fellere lichtbron weer teruggedraaid. **[TE VERIFIËREN]** of de eerdere zorg — dat de bundelas-Q-daling van ~34 LSB met 10 kΩ nog maar ~4,4 LSB overhoudt en in de ruis verdwijnt — met de fellere bron nog geldt. MicroPython `read_u16()` schaalt deze ruwe ADC-waarde naar 16 bit, dus 12-bit ADC-counts en `read_u16()`-counts mogen niet door elkaar worden gebruikt.
- **[CONFIG]** `LDR_R_MIN_OHM = 100` — ondergrens procentschaal (100 %). Was 60 en daarna 20 Ω; met 47 kΩ is het gemeten minimum ~4,7 kΩ (15 cm), 100 Ω laat ruim marge voor een fellere bundelas.
- **[CONFIG]** `LDR_R_MAX_OHM = 5 000 000` — **was 20 000**, waardoor de procentschaal al vlakbij vastklemde (4 m ≈ 300–450 kΩ). 5 MΩ ligt ruim boven 4 m (extrapolatie ~15 m) en onder de donkerwaarde (~8–15 MΩ).
- **[GEKALIBREERD 2026-10-19]** `LDR_B_GAMMA = 1,0772`, `LDR_B_LN_C = −0,6005` (ook in `config.json` → `"ldr"`) — vervangen de vaste `LDR_GAIN_B = 1,136`. Cel B wordt naar cel A omgerekend met een machtsverband: `ln R_B' = (ln R_B − LN_C) / GAMMA`. De cellen verschillen in helling, niet in een vaste factor: de beste vaste gain liet op 0,15–4 m tot 0,20 restfout in ln R over (~5° koersfout), de machtscorrectie 0,036 (~1°). Meetdata en analyse: [`Meting_LDR_afstand_hoek.md`](Meting_LDR_afstand_hoek.md).
- **Richtingssignaal** `ldr_diff = ln R_A − ln R_B'` (`diff_from_adc()`, `measure_diff()`, `read_synced_diff()`): positief = bron rechts (B is de rechter cel), dus `LDR_DIFF_SIGN = +1`. Op 0,5 m: ±0,02 bij 1°, ±0,2 bij 5°, ±0,75 bij 10°, ±1,4 bij 15°; monotoon tot ±15°, teken klopt tot ±25°. Bewust geen (A−B)/(A+B), die explodeert als beide cellen donker zijn.
- `TARGET_SAMPLES_PER_DEG = 3` — bij 370° ≈ 1110 opgeslagen scanpunten. De drie resultaatarrays gebruiken samen ~13 KB; de drie 10-elements-ringbuffers voegen circa 80 bytes toe.

**Fysieke montage (gemeten 2026-09-19, hermeten met schuifmaat 2026-11-23):**
- LDR's zitten **55 mm boven de grond**, **39 mm uit elkaar** in het horizontale vlak (was 40 mm). Ze liggen symmetrisch op de middellijn van de kar, precies midden tussen de wielen, op **y ≈ 25 mm vóór de wielas** (assenstelsel zie *Afmetingen* → *Afstandssensoren t.o.v. de wielas*). De kokers staan evenwijdig (zie ook punt 2 hierboven, "LDR's staan horizontaal uit elkaar"). De **laser (kruishaar) zit precies in het midden** tussen de twee LDR's.
- Elke LDR zit in een **koker van 5 mm diameter**, op **15 mm diepte** vanaf de opening. Dat geeft de LDR een eigen richtinggevoeligheid ("tunnelhoek", zie `tests/test_ldr_beam.py`), los van de bundelbreedte van de lichtbron zelf (zie *Rijden naar de lichtbron* → Spleet van de lichtbron):
  ```
  tunnelhoek (halfhoek) = atan(straal / diepte) = atan(2,5 / 15) ≈ 9,5°   (volledig ≈ 19°)
  ```
  Dit is de **ontvangsthoek van de sensor**; de "spleet"-discussie elders gaat over de **uitzendhoek van de bron**. Beide beperken de bruikbare hoek, maar zijn onafhankelijke, niet-optelbare grootheden (de een is bij de ontvanger, de ander bij de zender) — verwar ze niet met elkaar bij een foutbegroting.

**Delertopologie:** `R_FIXED` is de **pull-up** naar 3V3, de LDR de pull-down naar GND. Fel licht → lage LDR-weerstand → **lage** ADC-waarde. `_adc_to_res_ohm()` rekent daarop. Controle: schijn licht op LDR A en lees de ruwe ADC; gaat die naar **nul**, dan is de aanname juist.

**100Hz-netrimpel:** een 230V-ledlamp geeft voornamelijk 100Hz-rimpel (periode circa 10 ms). `measure_now()` middelt daarom 10 samples met 1 ms tussenruimte. De bewegende `scan()` gebruikt nu hetzelfde tijdvenster zonder te blokkeren: SM8 triggert iedere 1 ms, waarna een vooraf gealloceerde ringbuffer van tien A/B/stepperposities met lopende sommen wordt bijgewerkt. Ieder opgeslagen scanpunt bevat het gemiddelde van de laatste tien LDR-samples én de gemiddelde stepperpositie uit exact hetzelfde venster. De filtergroepsvertraging van circa 4,5 ms wordt daardoor niet als hoekverschuiving geïnterpreteerd. De 1kHz-data worden met een fase-accumulator gedecimeerd naar circa drie opgeslagen punten per graad, zodat het RAM-gebruik rond 1110 scanpunten blijft.

**Fase-gesynchroniseerde achtergrond-sampling (alternatief voor `measure_now()`):**

`measure_now()` middelt de netrimpel weg door **over** een volle 10ms-periode te samplen — correct, maar blokkerend. Een tweede aanpak, gekoppeld aan de servo-PWM-tick (zie *Servo-aansturing* → PWM-tick hierboven): sample bewust altijd op **dezelfde fase** t.o.v. de netrimpel, getriggerd door de rising edge van servo1's 50Hz-PWM (GPIO2→GPIO5). Dat middelt de rimpel niet weg, maar **bevriest** hem op één punt van de golf — geen ruis meer (de fase ligt vast), wel een **statische bias** ter grootte van de rimpelwaarde op dat punt. Voor een differentieel signaal (A−B, of een Q-verschil tussen twee tijdstippen) valt die bias grotendeels weg, want beide kanalen zien 'm in dezelfde IRQ-call vrijwel gelijktijdig; voor een absolute meting verdwijnt hij in de gefitte constanten (`GAMMA`, `LDR_GAIN_B`).

> **Servo-PWM-klok en 230V-net zijn onafhankelijke oscillators** — de fase driftlangzaam weg, orde seconden-tot-minuten voor een volledige cyclus. "Statisch" geldt dus per meting of per rijsegment, niet over een sessie van meerdere minuten (bv. de `input()`-gestuurde bank-metingen in `gamma()`/`bundel()`).

Implementatie: `ServoController.attach_tick_callback(fn)` (`lib/servo/servo_crl.py`) roept `fn` aan **in de harde PWM-IRQ zelf**, vóór het schedulen van de servo-update — dus zo dicht mogelijk op de fysieke flank. `lib/LDR/ldr_scan_isr.py`'s `_sync_tick()` gebruikt dat om `SYNC_BURST_N = 8` samples per tick (back-to-back, geen 1ms-spacing — dat middelt alleen ADC-/thermische ruis, niet de netrimpel) op te tellen in een ping-pong-buffer; `read_synced()` leest niet-blokkerend de laatst-klare buffer (max ~20 ms oud, één servo-PWM-frame). Slaat over tijdens een actieve `scan()`, omdat twee IRQ's die tegelijk hetzelfde ADC-kanaal omschakelen elkaars mux-instelling kunnen verstoren.

**Publieke functies:**

| Functie | Beschrijving |
|---|---|
| `scan(dir, speed_cm_s, graden=370, start_graden=0, go_max=True, excel=False, out_csv=...)` | 370°-scan met 1kHz-sampling, 10×1ms-ringgemiddelde en uitlijning op A−B=0. `excel` staat sinds 2026-11-02 standaard uit (diende alleen om het positioneergedrag tijdens de ontwikkeling te controleren; dat is nu op hardware bevestigd) |
| `measure_now(n=10, interval_ms=1)` | Direct LDR-waarde lezen (%, tuple A/B), 1 ms-gemiddeld tegen 100Hz-netrimpel (blokkerend, ~10 ms) |
| `enable_irq_timing(True/False)` / `irq_timing_stats()` | Meet optioneel de ISR-uitvoeringstijd (gemiddelde tijd in µs gedeeld door 10 is het CPU-percentage bij 1 kHz), het grootste gat tussen twee ISR-starts (`gap_max_us`) en het aantal gemiste 1ms-ticks (`missed_ticks`) |
| `start_synced_sampling(servo_controller)` / `stop_synced_sampling(...)` | Koppel/ontkoppel LDR-sampling aan de 50Hz-servo-PWM-tick |
| `read_synced()` | Niet-blokkerend: laatste fase-gesynchroniseerde LDR-waarde (%, tuple A/B), max ~20 ms oud |
| `attach_stepper_reader(fn)` | Koppel stepper.pio_pos1 als positiebron voor de scan |

**`scan()` retourneert:**
```python
{
  'samples': int,                 # aantal gemeten samples
  'sample_ms': 1,                  # vaste ADC-sampleperiode
  'average_samples': 10,           # ringvenster van 10 ms
  'output_interval_ms': float,     # interval tussen opgeslagen scanpunten
  'irq_timing': dict,              # optionele ISR-duur- en gatmeting
  'est_time_s': float,            # geschatte scanduur
  'total_deg': 370.0,
  'dist_cm': float,
  'alignment': dict,              # bron, nuldoorgang en beide LDR-piekindices
  'alignment_angle_deg': float,   # grove richting binnen 0..360 graden
  'peak_a_index': int,
  'peak_b_index': int,
  'backtrack': dict,              # kortste route + backlash-benadering
  'null_seek': dict,              # resultaat begrensde closed-loop fijnregeling
  'csv_path': str,
  'csv_error': str,
}
```

---

### Rijden naar de lichtbron — positioneren op de bundelas

**Doel: de kar positioneert zich *recht voor* de lichtbron**, op `STOP_DIST_CM = 13,3 cm` (ultrasoon) van het voorwerp — bij de default `OBJECT_W_CM = 6,0 cm`. Rond dit niet af naar 13 cm: bij een **ontwerpdoel** voor de eindnauwkeurigheid van ~0,3 cm eet die afronding de hele foutbegroting op. Dat is meer dan ernaar kijken, en dat verschil bepaalt het hele algoritme.

#### Twee onafhankelijke grootheden, twee signalen

De lichtbron is een **bundelbron** (spleet), geen rondstraler. Daardoor zijn er twee vrijheidsgraden die je apart moet regelen:

| Signaal | Meet | Doel | Regelaar |
|---|---|---|---|
| **A − B** | de *peiling* naar de bron | nul → recht ernaar kijken | `HeadingController`, per slice |
| **Q** (zie onder) | de *positie* t.o.v. de bundelas | maximaal → recht ervóór staan | zijstap tussen de benen |

> **A − B zegt niets over je positie t.o.v. de bundelas.** Je kunt perfect uitgelijnd staan (A = B) en tóch bijna geen licht ontvangen omdat je de bron schuin van de zijkant bekijkt. Nul je alleen de peiling, dan rijdt de kar een achtervolgingskromme: hij kijkt steeds naar de bron maar houdt zijn laterale afwijking. Dat is geen regelprobleem maar een **observeerbaarheidsprobleem** — geen enkele versterking op A − B lost het op, want de informatie zit er niet in.

#### Genormaliseerde helderheid Q

Ontvangen licht is `E = I(φ)/d²`, met `φ = atan(y/d)` de hoek waaronder de bron de kar ziet en `y` de laterale afwijking van de bundelas. Normaliseer de afstand eruit met de ultrasoon:

```
Q = −(1/γ)·ln(R) + 2·ln(d)          ( = ln I(φ) op een constante na )
```

waarbij de lichtsterktes van beide LDR's worden **opgeteld als `R_A^(−1/γ) + R_B^(−1/γ)`** — niet de weerstanden gemiddeld, want die schaal is logaritmisch en niet lineair in licht.

- **Q constant terwijl je nadert** → je zit op de bundelas (φ = 0 op elke afstand).
- **Q daalt terwijl je nadert** → je zit ernaast, want φ groeit. Uit de daling volgt `y`.

Zonder deze normalisatie is dit niet te meten: van 100 naar 12 cm stijgt de 1/d²-term al met een factor ~19 (zie de tabel hieronder), en dat overschaduwt elke laterale gradiënt.

#### Waarom het licht dichtbij juist afneemt

Met de huidige **[AANNAME/VOORLOPIGE SCHATTING]** `w ≈ 33°` (1/e-halfhoek) en een laterale afwijking van 20 cm:

| Afstand | φ | `I(φ)` | 1/d² | ontvangen licht |
|---|---|---|---|---|
| 100 cm | 11,3° | 0,89 | 1,0× | 0,33 |
| 60 cm | 18,4° | 0,73 | 2,6× | 0,70 |
| **40 cm** | 26,6° | 0,52 | 5,2× | **1,00 ← piek** |
| 20 cm | 45,0° | 0,16 | 13× | 0,74 |
| 12 cm | 59,0° | 0,041 | 19× | 0,29 |

De kolom `1/d²` is genormeerd op de rij van 100 cm en rekent met de **schuine** afstand √(d² + y²), niet met `d` alleen; de laatste kolom is `I(φ)` × die factor, genormeerd op de piek.

De bundelafval verslaat 1/d². Vuistregel: **het ontvangen licht piekt rond `d ≈ 2y` en stort daarna in.**

Omgekeerd geldt: **sta je op de bundelas, dan groeit het signaal juist terwijl je nadert.** Het blindheidsprobleem bestaat alleen zolang je scheef staat — dus op de as komen op middellange afstand lost het volledig op.

#### `y` berekenen uit één recht meetbeen

```
Q₁ − Q₂ = (atan(y/d₂)/w)² − (atan(y/d₁)/w)²        →  oplossen naar y (bisectie)
```

Kleine-hoekbenadering voor het gevoel: `y ≈ w·√( ΔQ / (1/d₂² − 1/d₁²) )`.

Eén rechte rit levert dus de **grootte** van de afwijking; alleen het **teken** kost nog één dither (arc links/rechts, kijken welke kant Q verhoogt). Dat is aanzienlijk goedkoper dan iteratief gradiënt-klimmen.

De beenlengte komt uit de **odometer** (nominale stapresolutie 14,9 µm — dat is de resolutie, niet de nauwkeurigheid: microstepping, slip en de kalibratie van `WHEEL_CIRC` zijn een orde grover), niet uit de ultrasoon; die wordt alleen gebruikt voor de absolute startafstand. Daarmee werkt de afstandsfout één keer door in plaats van twee keer — een factor 1,4 winst.

#### Faseopbouw

| Fase | Afstand | Snelheid | Signaal | Actie |
|---|---|---|---|---|
| 1 Zoeken | — | — | A − B, 370°-scan | peiling naar de bron |
| 2 Naderen + meten | 60 → 45 cm | 19,1 cm/s | ΔQ | bereken `y` |
| 3 Teken | 45 cm | 8 cm/s | dither | links of rechts van de as |
| 4 Zijstap | 45 cm | 8 cm/s | odometrie | berekende correctie `y` |
| 5 Herhalen | 45→30, 30→20 cm | 19,1 cm/s | ΔQ | verfijnen, `Q` moet vlak worden |
| 6 Afremmen | 25 cm | → **5 cm/s** | — | stopafstand van 4,4 → 0,5 cm |
| 7 Naar binnen | 20 → 13,3 cm | 5 cm/s | A − B nul, Q bewaken | op de as groeit het signaal |
| 8 Stoppen | 13,3 cm | — | ultrasoon | `mv.finish()` op `approach.brake_target_cm()` |

Fase 2 en 5 kosten geen extra tijd — die afstand moet je toch rijden.

#### Foutbegroting

Twee heel verschillende grootheden:

- **Koers (waar de kar naar kijkt): ruim beter dan ±1°.** De A − B nuldoorgang is scherp, de gyro onderdrukt storingen, en de stapresolutie is 0,0063°.
- **Laterale positie t.o.v. de bundelas: dit is de beperking.**

Detectiedrempel voor `y` per meetbeen (beenlengte uit de odometer, ultrasoon ±3 mm, Q-drift 0,01). **Herijkt 2026-11-01 met de gemeten `w = 43,3°`** (was een ongemeten aanname van 33°; de bundel is dus breder dan gedacht, wat de laterale resolutie overal slechter maakt dan eerder berekend):

| Been | gemeten model (w ≈ 43,3°) | model met gehalveerde spleet (w ≈ 21,7°) |
|---|---|---|
| 60 → 45 cm | 5,99 cm | 2,98 cm |
| 45 → 30 cm | 3,96 cm | 1,97 cm |
| 30 → 20 cm | 2,90 cm | 1,44 cm |
| 20 → 14 cm | 2,27 cm | 1,12 cm |
| **eindafwijking, één doorgang** | **≈ 2,9 cm** (was ≈2cm) | **≈ 1,4 cm** (was ≈1cm) |

Deze getallen komen uit `nauwkeurigheid()` in [`tests/test_ldr_beam.py`](tests/test_ldr_beam.py).

De eindwaarde wordt gezet door het laatste been waarop je nog kúnt **bijstellen**, en dat is het been 30 → 20 cm (2,90 cm, afgerond ≈ 2,9 cm). Het been 20 → 14 cm staat er alleen ter informatie in: daar kan wel gemeten maar niet meer gecorrigeerd worden, want de zijstap moet vóór 20 cm klaar zijn (zie *Stilstaand nameten*). **De beperking is de ultrasoon en de lichtdrift, niet de LDR of de ADC** — ADC-ruis draagt ~0,02 procentpunt bij en is verwaarloosbaar.

Hoe die laterale afwijking zich verhoudt tot wat de grijper kan verdragen staat in *Grijpergeometrie en eindpositionering* hieronder. Met de herijkte cijfers: **de huidige opstelling (zonder gehalveerde spleet) is krapper dan eerder gedacht** — zie de bijgewerkte tabel daar.

#### Spleet van de lichtbron

| Effect van halveren | Factor | Beoordeling |
|---|---|---|
| `I(φ)` valt 2× sneller af → Q-signaal ×4 | **y-precisie ×2** | hoofdvoordeel |
| lichtstroom ×0,5 → R van 100 → 162 Ω | | bonus: weg van LDR-verzadiging |
| zoekkegel ×0,5 (halfwaarde 36,1° → 18,0°, herijkt 2026-11-01 met w=43,3°; was 27,5°→13,7°) | | risico voor fase 1 |

**Zet de spleet verticaal** (hoog en smal): dan versmal je de bundel horizontaal, precies de as waarop je precisie nodig hebt, terwijl hij verticaal breed blijft en hoogteverschillen vergeeft. Een horizontale spleet doet het omgekeerde.

Ter vergelijking: de spleet halveren wint een factor 2, de ultrasoonfout halveren maar √2. De spleet is dus de goedkoopste winst.

#### Randvoorwaarden / afhankelijkheden

- **`γ` (LDR-exponent) gemeten (2026-11-01):** `gamma()`, 5 punten op de as (15-60cm): **γ = 0,51** over alle 5 punten (R² = 0,987); zonder het 15cm-punt (near-field — de lichtbron heeft een eindige spleetbreedte en is dichtbij geen zuivere puntbron) **γ = 0,55** (R² = 0,993, gebruikt als nieuwe default). Flink lager dan de vorige, ongemeten aanname `γ = 0,7`.
- **`w` (bundelhalfhoek) gemeten (2026-11-01):** `bundel()`, 9 hoeken (0-50°) op een boog met radius 41cm rond de bron, LDR steeds recht op de bron gericht. **w = 43,3°** (spreiding 5,9° = 13,5% van w, ruim onder de 30%-drempel waarbij het Gaussische model niet meer zou kloppen — goede fit). Dat is **breder** dan de oude, ongemeten aanname van 33° — de eerdere verwachting dat de lagere gemeten `γ` (0,55, dicht bij het `0,5`-voorbeeld) een smallere `w` zou geven klopte dus niet; de echte meting wint. Halfwaarde-halfhoek = `w × 0,8326` = **36,1°**, dichter bij de onafhankelijke fabrieksschatting (**[TE VERIFIËREN]**, 2026-09-19: opgegeven openingshoek ~90° → teruggerekend `w ≈ 54°`) dan de oude 33°-aanname was, al blijft er verschil. Alle downstream foutbegrotingen (*Foutbegroting* hierboven, *Laterale nauwkeurigheid versus grijpertolerantie* hieronder) zijn met deze nieuwe waarde herrekend.
  **Constructie (gemeten):** de lichtspleet is **verticaal, 8 mm breed**, met de LED's **~8 mm achter het front**. Een zuivere geometrische aperture-inschatting voor een puntbron op die diepte (`atan(halve breedte / diepte) = atan(4/8) ≈ 26,6°` halfhoek) ligt merkbaar smaller dan de gemeten ~45°, dus de LED's stralen zelf al breder uit dan de spleet minimaal zou toelaten — de spleet vignetteert gedeeltelijk, maar is niet de enige beperkende factor. **[TE VERIFIËREN]** Een scherpe "90° en dan donker"-overgang past eigenlijk beter bij een (deels) aperture-gedomineerd, hard afgekapt profiel dan bij de nu aangenomen **Gaussische** bundelvorm (`exp(-(φ/w)²)`), die per definitie geleidelijk uitdooft en nooit echt "donker" wordt. Dit is een aanwijzing dat het Gaussische model bij grote hoeken kan afwijken van de werkelijkheid, ook al is het dichtbij de as (waar de kar meestal werkt) waarschijnlijk een goede benadering — pas te beoordelen met een echte `bundel()`-meting.
- **LDR-gain-kalibratie** (gevoeligheidsverschil A/B) — **gedaan 2026-10-19** met een machtscorrectie, zie `LDR_B_GAMMA`.
- **Odometriekalibratie** (`WHEEL_CIRC`, `TRACK_WIDTH`).
- **Hardware/code-koppeling:** R29/R30 zijn nu **47 kΩ** (eerder 10 kΩ → 1 kΩ → 10 kΩ), en `LDR_R_FIXED_OHM` in [`lib/LDR/ldr_scan_isr.py`](lib/LDR/ldr_scan_isr.py) en `config.json` staan op 47 000. Oude toelichting: Blijft die op 1000 staan terwijl de hardware op 10 kΩ zit, dan is elke weerstandswaarde een factor 10 fout zonder dat iets faalt — `tests/test_ldr_beam.py` z'n `controleer_config()` vangt dat verschil af. **[TE VERIFIËREN]** de gevoeligheidszorg die destijds tot de stap naar 1 kΩ leidde: de `y`-meting moet een ΔQ van ~0,01 zien, wat met 1 kΩ ongeveer **38 u16-LSB's** was tegen ~4,5 LSB's met 10 kΩ — een factor 8,4. Of de nieuwe, fellere lichtbron dat verschil compenseert (hoger signaalniveau, dus effectief meer LSB's per ΔQ) moet nog op hardware bevestigd worden. De 10×1ms-middeling in `measure_now()` en `scan()` (zie boven) onderdrukt alleen de 100Hz-netrimpel, niet deze ADC-quantisatiegrens.
- `LDR_R_MIN_OHM` staat nu op **100 Ω**; dit laat ruime marge onder het gemeten minimum van ~4,7 kΩ zonder de procentschaal vroeg af te kappen.
- **Grijsfilter** over de opening als de LDR fysiek verzadigt (100 Ω is erg laag voor CdS). Geen diffusor en geen kleinere opening — die verpesten de richtingsgevoeligheid.
- **Arbitrage met het kompas:** tijdens de nadering is de **LDR leidend** voor de richting; de gyro-Z doet alleen storingsonderdrukking (dat is dus geen dubbele besturing). De **magnetometer** wordt tijdens het rijden níet gebruikt omdat de stappenmotoren het veld verstoren; die is voor de terugweg, waar een absolute koers nodig is.

> **Waarom niet meer segmentgewijs:** de eerdere aanpak (rij kort segment → stop → meet → `rotate()` → herhaal) is vervangen. Bij segmenten van 1–2 cm wordt de topsnelheid nooit gehaald, want de ramp alleen al is 3,28 cm op plus 3,28 cm af. Bovendien kost stop-draai-rij-door ordes meer CPU en wandkloktijd dan bijsturen per slice (~0,1 % CPU), en een stapsgewijze rotatie kan een hobbel of gleuf niet onderdrukken.

---

### Armkinematica — hoogte en reikwijdte van de grijper (J1 + J2)

Waar de grijper zich bevindt (hoogte boven de grond, horizontale afstand tot de ultrasoon) als functie van de schouder- (J1) en elleboog-hoek (J2). CAD-exact afgeleid uit twee FreeCAD-zijaanzicht-projecties (2026-09-21, `hardware/FreeCAD/Assembly_Grijper_zijaanzicht*.dxf`) bij twee bekende standen — rust (J1=J2=0°) en volledig gestrekt (J1=J2=180°) — en geïmplementeerd in [`lib/gripper/geometry.py`](lib/gripper/geometry.py) (`arm_positie_cm()`, `vingertop_cm()`).

**Assen en oorsprong:** x = horizontaal, positief naar de lichtbron/het voorwerp toe, oorsprong bij de voorkant van de ultrasoon; z = hoogte boven de grond (de bovenkant van het controlbord ligt 75mm boven de grond en diende als tussenstap voor de CAD-meting).

**Vaste maten (CAD-exact):**

| Grootheid | Waarde | Betekenis |
|---|---|---|
| Schouderas (J1) | x = −3,72 cm, z = 10,30 cm | vast punt, beweegt nooit |
| Bovenarm (schouder → elleboog) | 7,40 cm | **was ruw geschat op 5 cm** |
| Onderarm (elleboog → polsmechanisme/tandwielcentrum) | 3,425 cm | was geschat op 3,5 cm — kwam al dicht in de buurt |
| Pols → vingertop | 12,5 cm | **[TE VERIFIËREN]** — komt uit de oudere handmatige vingerafmetingen (22+41+32+30mm), die onderling een niet-opgehelderde inconsistentie hadden (zie *Bekende issues/TODO*) |

**Hoekconventie** (`label_j1`/`label_j2` zijn de 0–180 servo-graden zoals `servo_pos()` ze aanneemt: 0° = rust, 180° = max):

```
alpha1  = label_j1                    0° = horizontaal-achter, 90° = recht omhoog, 180° = horizontaal-voor
alpha2  = label_j1 + 90 − label_j2    onderarmhoek (absoluut), zelfde conventie
alpha_h = alpha2 + 90                 handhoek — vaste 90° t.o.v. de onderarm, GEEN eigen servo
```

Een schouderhoek die een volle 180° draait, gaat vanzelf door **recht omhoog** (bij 90°) — dat verklaart waarom zowel "rust" als "volledig gestrekt" met een horizontale bovenarm gemeten zijn, aan weerszijden van diezelfde verticale doorgang.

**De twee validatiepunten:**

| Stand | J1 | J2 | Elleboog (x,z) | Pols (x,z) | Vingertop (x,z) |
|---|---|---|---|---|---|
| Rust | 0° | 0° | (−11,12 ; 10,30) | (−11,12 ; 13,73) | (+1,38 ; 13,73) |
| Volledig gestrekt | 180° | 180° | (+3,68 ; 10,30) | (+3,68 ; 13,73) | (+16,18 ; 13,73) |

(cm, x t.o.v. ultrasoon, z boven de grond)

Bij rust reikt de vingertop dus al **1,4 cm vóór** de ultrasoon — dit is de eerder gevonden verklaring voor waarom de grijper naar rust gebracht moet worden vóór je de ultrasoon-metingen doet (anders botst/overlapt hij ermee). Bij volledige uitstrekking reikt de grijper tot **~16,2 cm vóór** de ultrasoon, op **13,7 cm** hoogte.

> **Gevalideerd met een derde, onafhankelijk meetpunt (2026-09-21).** De formule is gekalibreerd op twee uitersten (0° en 180°); bij een tussenliggende, niet voor de kalibratie gebruikte stand (J1=12,5% / J2=12,2% duty, ≈171°/166° label) voorspelt de formule een vingertop op **163,3 mm** vóór de ultrasoon, tegen een gemeten **160 mm** — verschil ~3,3 mm (~2%), waarschijnlijk grotendeels toe te schrijven aan de niet-CAD-exacte `ARM_L3_CM` (pols→vingertop). Dat bevestigt dat de servo-graden binnen deze nauwkeurigheid lineair met de fysieke hoek meebewegen. Zie ook de mechanische botsingsrandvoorwaarde bij `lib/servo/servo_crl.py` (schouder in rust + elleboog >30° van zijn rust af = botsing met het controlbord) — die combinatie treedt bij dit model op zodra `label_j1` klein is en `label_j2` ver van 0 afligt.

---

### Grijpergeometrie en eindpositionering

De kaken sluiten **horizontaal**, maar de vingertoppen bewegen daarbij naar **voren**. Gemeten (herijkt 2026-10-31, arm volledig gestrekt J1=J2=180°):

| | Kaakopening | Toppen t.o.v. ultrasoon |
|---|---|---|
| rust/maximaal open (J10=3% PWM) | **8,5 cm** (was 8,7cm, 2026-09-21) | **11 cm** (was 12cm) |
| dicht (J10=8,6% PWM) | **0,5 cm** tussen de toppen (was 2cm) | **15,5 cm** (was 15cm) |

> Rust draait het vingerscharnier net voorbij de 90°-referentiestand (bij het scharnier exact op 90° meet je wél 8,7cm/12cm — geen meetfout, maar het vierstangenmechanisme zelf: de horizontale projectie van de vinger piekt bij 90° en neemt daarna weer iets af). Omdat de code "maximaal open" als "wat er bij rust gebeurt" definieert, zijn de constanten op de rust-meting gezet; `rest_pct` is bewust niet aangepast.
>
> **Vingerprofiel:** elke vinger heeft een symmetrische concave uitsparing in het midden (niet aan de top); bij dicht is de opening daar 8mm tegen 5mm aan de toppen zelf — bedoeld om kleine/ronde voorwerpen tussen de uitsparingen vast te houden.
>
> **Vingerlengte (scharnier → top): 2,7 cm** — dit is de eigenlijke "kaakdiepte". Twee vingers kunnen samen dus maximaal 2×2,7 = **5,4 cm** tot in het hart van een voorwerp reiken. Voorwerpen breder dan 5,4cm (zoals de huidige default `OBJECT_W_CM = 6,0cm`!) kunnen niet met de vingertoppen voorbij het midden grijpen — de toppen pinchen dan alleen het oppervlak, geen harde onmogelijkheid maar een minder stabiele greep.

```
tip_pos_cm(opening) = 11 + (8,5 − opening) × 4,5/8      →  ~0,5625 cm vooruit per cm sluiten
```

> Dit is een **rechte door twee meetpunten**, geen exacte formule. Het mechanisme is geïdentificeerd uit het bovenaanzicht (2026-09-21): een **parallellogram-vierstangenmechanisme** — vanaf de tandwielas loopt een balk naar de achterkant van de vinger, en vanaf een vast scharnier op de handplaat een tweede, **exact even lange** balk (beide 42,0 mm) naar het midden van de vinger. Omdat de balken gelijk zijn en het vaste-scharnieren-frame (30,84 mm) exact gelijk is aan de afstand tussen de twee vingerbevestigingspunten, blijft de **oriëntatie van de vinger constant**; hij verschuift alleen langs een cirkelboog.
>
> **Derde meetpunt (2026-10-31): de afwijking is groter dan gedacht.** Bij J4 op 78° (opening 7,5cm) is 13,5cm gemeten tegen 11,56cm voorspeld door de rechte lijn — **1,94cm (17%) afwijking**, veel meer dan de ~2% bij de armkinematica-validatie. Verklaring: de vinger verschuift (geen rotatie) langs een cirkelboog, dus top-positie (x) én opening (y) zijn beide een cosinus/sinus van **hetzelfde** scharnierhoek, 90° in fase verschoven. Rust zit al dicht bij de top van de sinus (vandaar 8,5 i.p.v. 8,7cm) — en precies daar is de cosinus (x) het steilst. Een rechte lijn is dus fundamenteel de verkeerde vorm, met de grootste fout juist in het praktisch relevante midden (objectbreedtes 3-8cm).
>
> **Cirkelboog-fit** op de 3 meetpunten (x=top-afstand, y=opening/2): middelpunt (11,51; 0,29)cm, straal **3,99cm** — opvallend dicht bij de ontworpen balklengte (4,2cm), wat de cirkelboog-hypothese sterk onderbouwt. Nog **geen** vervangformule ingebouwd: het dichte-eind-meetpunt ligt dicht bij het x-extreem van deze cirkel, en met maar 3 ruisgevoelige handmetingen is niet zeker hoe de boog zich daar precies gedraagt. Een betrouwbare vervanger vraagt meer meetpunten (vooral rond de dichte kant) of een herleiding uit de bekende mechanismematen — bewust nog niet gedaan. **De `stop_dist_cm()`/`grip_window_cm()`-tabel hierboven is dus onbetrouwbaar voor echte tussenliggende objectbreedtes**, alleen de twee uitersten (8,5cm/11cm open en 0,5cm/15,5cm dicht) zijn hard gevalideerd.

#### De ultrasoon is alleen bruikbaar met de arm in rust

Tijdens het rijden staan de servo's in rustpositie: de kaken liggen dan **achter** de ultrasoon en vallen buiten de bundel, dus de afstandsmeting is zuiver (bevestigd 2026-10-31: met de arm ingeklapt zit de top van de vinger 4,2cm áchter de voorkant van de ultrasoon). Bij een halve openingshoek van 15° is die bundel 6,4 cm breed op 12 cm en **8 cm breed op 15 cm**, en de kaken staan 8,5 cm open — **zodra de arm uitklapt kijkt de sensor dus naar de eigen vingers.** Vanaf dat moment is er geen afstandsterugkoppeling meer.

#### Drie afgeleide grootheden

Deze geometrie zat eerst in `stepper_ramp.py`. Dat maakte een generieke motordriver afhankelijk van de afmetingen van één grijper en de stopstrategie van één missie; het staat nu in [`lib/gripper/geometry.py`](lib/gripper/geometry.py) (puur rekenwerk, geen imports) en [`lib/gripper/approach.py`](lib/gripper/approach.py) (`finetune()`, `mean_dist_cm()`, `brake_target_cm()`).

**Herijkt 2026-10-31** (nieuwe `GRIP_OPEN_CM`/`GRIP_MIN_CM`/`TIP_NEAR_CM`/`TIP_FAR_CM`):

| Objectbreedte | Stopafstand `stop_dist_cm()` | Grijpvenster `grip_window_cm()` | Laterale tolerantie `lateral_tolerance_cm()` |
|---|---|---|---|
| 3 cm | 14,1 cm | 11,0 – 14,1 (**3,1 cm**) | ± 2,75 cm |
| 4 cm | 13,5 cm | 11,0 – 13,5 (**2,5 cm**) | ± 2,25 cm |
| 5 cm | 13,0 cm | 11,0 – 13,0 (**2,0 cm**) | ± 1,75 cm |
| 6 cm | 12,4 cm | 11,0 – 12,4 (**1,4 cm**) | ± 1,25 cm |
| 7 cm | 11,8 cm | 11,0 – 11,8 (**0,8 cm**) | ± 0,75 cm |
| 8 cm | 11,3 cm | 11,0 – 11,3 (**0,3 cm**) | ± 0,25 cm |

**Stopafstand:** contra-intuïtief maar juist — een *smaller* voorwerp vraagt een *grotere* stopafstand. Smaller betekent verder sluiten, dus meer vooruitgang van de toppen, dus moet de kar verder terug blijven staan. De default `OBJECT_W_CM = 6.0` geeft `STOP_DIST_CM = 12,4 cm`.

**Grijpvenster:** de vooruitgang van 4,5 cm is een *gratis* venster bovenop de stopnauwkeurigheid. De ondergrens is conservatief `TIP_NEAR_CM` (11,0cm); de werkelijke ondergrens kan lager, bepaald door de **kaakdiepte** — nu bekend: de vingerlengte (scharnier→top) is **2,7 cm**, dus in principe tot 11,0 − 2,7 = **8,3 cm**, zodra de vingers over de objectrand heen mogen reiken. Nog niet verwerkt in `grip_window_cm()`: vraagt een bewuste ontwerpkeuze (vinger om het voorwerp, of raakt de palm eerst?).

**Laterale tolerantie:** de kaken vegen tijdens het uitklappen door de ruimte waar het voorwerp staat. Bij een grotere afwijking raakt één kaak het voorwerp en **stoot die het om** — een vervelender faalmodus dan alleen misgrijpen.

> **Voorstel: klap de arm uit bóven het voorwerp en laat hem daarna zakken.** Met twee armscharnieren (servo 1 en 2) kan hetzelfde eindpunt via verschillende paden bereikt worden. Van boven naar beneden komen de kaken om het voorwerp heen in plaats van er horizontaal in; dat elimineert de veegbotsing volledig en kost geen hardware.

#### Laterale nauwkeurigheid versus grijpertolerantie

Herijkt 2026-11-01 (`w` gemeten: 43,3° i.p.v. de oude ongemeten aanname van 33° — de bundel is breder dan gedacht, dus de laterale fout groter dan eerder berekend) en 2026-10-31 (`GRIP_OPEN_CM` 8,7→8,5cm):

| Objectbreedte | Grijper-tolerantie | Gemeten bundel (≈ ± 2,9 cm) | Model gehalveerde spleet (≈ ± 1,4 cm) |
|---|---|---|---|
| 3 cm | ± 2,75 cm | ✗ te krap | ✓ ruim |
| 4 cm | ± 2,25 cm | ✗ te krap | ✓ |
| 5 cm | ± 1,75 cm | ✗ te krap | ⚠ op de grens |
| 6 cm | ± 1,25 cm | ✗ te krap | ✗ te krap |
| 7 cm | ± 0,75 cm | ✗ te krap | ✗ te krap |

**Ontwerpverwachting — sterk bijgesteld.** Met de nu gemeten `γ`/`w` is de huidige opstelling (zonder gehalveerde spleet) voor **geen enkele** praktische objectbreedte meer ruim genoeg — eerder leek dat nog zo tot 4cm. Zelfs met een gehalveerde spleet is alleen 3-4cm comfortabel; 5cm staat op de grens en 6cm+ blijft te krap. Dit is geen reden tot paniek (de foutbegroting is pessimistisch: ultrasoon-fout en Q-drift worden lineair opgeteld, niet kwadratisch gecombineerd), maar wel een duidelijk signaal dat de spleet-halvering als losstaande maatregel waarschijnlijk niet voldoende is voor bredere voorwerpen — een kleinere `w` (scherpere bundel) en/of een nauwkeurigere ultrasoon/odometrie-keten zijn dan ook nodig. Nog te doen vóór een harde conclusie: de laterale fout ook echt op de robot valideren met `meet_y()` (deze tabel is nog puur rekenwerk).

#### Stilstaand nameten — het laatste correctiemoment

Omdat de bundel vrij is zolang de arm in rust staat, kan er ná het stoppen maar vóór het uitklappen een verse, gemiddelde meting worden gedaan. Dan vallen de rijsnelheid en de meetlatentie uit de fout:

| | Onzekerheid in de afstand |
|---|---|
| stoppen bij 5 cm/s (committed + latentie) | 0,74 cm |
| **stilstaand nameten + kruipcorrectie** | **ontwerpdoel ≈ 0,3 cm**; hardwarevalidatie nodig |

`approach.finetune(read_cm, object_w_cm)` doet dit (in [`lib/gripper/approach.py`](lib/gripper/approach.py)): gemiddelde over 8 **onafhankelijke** metingen (wachttijd > `INTERVAL_MS` = 50 ms, anders lees je dezelfde gebufferde waarde) en daarna `creep()` naar het doel. Bij 2 cm/s is er praktisch geen ramp nodig, dus de kruipbeweging is meteen exact en zacht. Na een correctie wordt **altijd** opnieuw gemeten, ook na de laatste poging — anders zou het oordeel op de meting van vóór die correctie gebaseerd zijn.

De **laterale** afwijking kan níet worden nagemeten: de `y`-bepaling uit de Q-daling vraagt beweging over twee afstanden. Stilstaand kan alleen worden geverifieerd dat A − B genulled is, en dat is de *peiling*, niet de laterale positie. **De laterale correctie moet dus af zijn op 20–45 cm.**

#### Eindsequentie

| Stap | Actie | Ultrasoon | Terugkoppeling |
|---|---|---|---|
| 1–7 | naderen, bundelas, afremmen naar 5 cm/s | bruikbaar | LDR + gyro + ultrasoon |
| 8 | stoppen rond `STOP_DIST_CM` | bruikbaar | |
| 9 | **`finetune()`** — stilstaand nameten, gemiddeld | bruikbaar | laatste correctiemoment; ontwerpdoel ± 0,3 cm |
| 10 | **`creep()`** naar `stop_dist_cm(breedte)` | bruikbaar | |
| 11 | arm uitklappen **boven** het voorwerp, dan zakken | **blind** | open-loop |
| 12 | grijpen; toppen lopen 12 → 15 cm vooruit | **blind** | stroombegrenzing via PI op ADC2 |

Vanaf stap 11 is alles open-loop; **stap 9–10 is het laatste correctiemoment.** In stap 12 is er nog wél terugkoppeling via de grijperstroomsensor: een greep in de lucht geeft een andere stroomcurve dan een greep om een voorwerp. Dat is het enige "gelukt of niet"-signaal, en het is er al.

---

### `tests/test_ldr_beam.py` — LDR- en bundelkarakterisering

Meetscript voor de constanten waarop de bundelas-positionering rust. Alles vanuit de REPL aan te roepen.

| Functie | Wat | Waar |
|---|---|---|
| `controleer_config()` | of code en gewijzigde hardware bij elkaar passen (draait bij import) | — |
| `gamma()` | LDR-exponent uit 5 afstanden op de as; fit `ln R = 2γ·ln d`, meldt R² | bank |
| `bundel()` | profiel `I(φ)` op een boog met vaste radius, LDR steeds op de bron gericht | bank |
| `nauwkeurigheid()` | haalbare `y`-resolutie per been, met en zonder gehalveerde spleet | geen hardware |
| `meet_y()` | laterale afwijking uit de Q-daling over één rechte rit | op de kar |
| `dither_teken()` | aan welke kant van de bundelas de kar zit | op de kar |

De twee bankmetingen zijn zo opgezet dat ze elk **één factor isoleren**: `gamma()` houdt φ constant (op de as) en varieert alleen de afstand; `bundel()` houdt de afstand én de tunnelhoek constant en varieert alleen φ. `meet_y()` waarschuwt als A − B niet genulled is — dan meet je tunnelvignettering in plaats van de bundel.

---

### `tests/test_lichtbak_scan.py` — scheve lichtbak (ToF, ultrasoon, LDR)

**Vraag:** wat zien de sensoren als de lichtbak onder een hoek α t.o.v. de aanrijlijn staat (tot ±45°), op 20–50 cm? De kar staat op de gradenboog rond de lamp (kar onder α ≡ bak over α gedraaid), laser op de lamp. α positief = kar staat, kijkend naar de bak, **rechts** van de bundelas.

| Functie | Wat |
|---|---|
| `sweep(afstand, alfa)` | kar draait gyro-gestuurd van −40° tot +40° (stappen van 2°) en logt per stap ToF (4 ROI's), ultrasoon en LDR naar `/lichtbak_scan.csv` |
| `lr_meting(afstand, alfa)` | stilstaand: ook de ROI's links/rechts, naar `/lichtbak_lr.csv` |
| `roi_test()` | live ToF per ROI, om de oriëntatie van de ROI's te controleren |
| `laser_aan()` | laser aan om te richten (aansturing op afstand via `mpremote exec`, `sweep(..., vraag=False)`) |

**ToF-ROI's** (nieuw in `lib/VL53L1X/vl53l1x.py`: `set_roi()`, `spad_nummer()`, `signal_mcps`/`ambient_mcps`). Oriëntatie **[GEMETEN] 2026-11-24** met een karton op 15 cm voor een wand op 30 cm: ST-tabel rij 12 (SPAD 59) kijkt **omhoog**, rij 3 (SPAD 195) **omlaag**, kolom 3 (SPAD 159) **links**, kolom 12 (SPAD 231) **rechts** (gezien vanuit de kar). Kleine 4×4-ROI's hebben **100 ms** timing budget nodig: met 33 ms gaven ze op 50 cm vrijwel nooit een geldige meting. Elk ROI heeft een eigen afstandsoffset (tegen een vlakke wand: `m4` ~2 cm korter dan 16×16) — **[TE KALIBREREN]** tegen een haakse wand op 20 en 30 cm.

**Resultaten [GEMETEN] 2026-11-24** (data: `lichtbak_scan_2026-11-24.csv` en `lichtbak_lr_2026-11-24.csv` in de projectroot; runs `3715_50_+0`, `3942_50_+0` (oude ToF-budget) en `5081_50_+20` (zwenkwiel op de mat) niet gebruiken):

- **LDR-nul** (θ waar `ldr_diff` = 0, kar met de laser op de lamp gericht):

  | α | 50 cm | 30 cm | 20 cm |
  |---|---|---|---|
  | 0° | −1,5° | −1,1° | −0,6° |
  | +20° | −2,0° | −1,5° | −1,6° |
  | +30° | −2,5° | −2,2° | −2,1° |
  | +45° | −3,7° | −2,8° | −2,6° |
  | −45° | +3,9° | +2,9° | +2,8° |

  De nul schuift symmetrisch naar de bundelas, ~3–4° bij 45° (kleiner dan de 0,5 m-meting van 2026-10-19 in [`Meting_LDR_afstand_hoek.md`](Meting_LDR_afstand_hoek.md)). Op 20 cm is 3° ≈ 1 cm zijwaarts; samen met de fles-offset s·sin α (2,1 cm bij 45°) valt dat buiten de grijpertolerantie van ±1,75 cm, dus bij grote α is correctie nodig.
- **Ultrasoon is blind voor een scheve bak:** bij α ≥ 30° op 20–30 cm kaatst het voorvlak de bundel weg en leest de ultrasoon 67–85 cm i.p.v. ~20 cm. Bij α = 0 ziet hij de bak juist over ±35° (brede bundel), dus voor de hoek van de bak is hij onbruikbaar. `_obstakel_afstand()` in `tests/test_autodrive.py` (bij twee geldige metingen de kleinste) vangt dit op — die regel is dus essentieel.
- **ToF ziet de bak in alle standen**, met de kleine ROI's betrouwbaar op 20–30 cm (`m4`/`onder` binnen ~1–2 cm van de verwachte afstand). Het volle 16×16-venster kijkt op 50 cm deels over de bak (100 mm hoog) heen en meet dan ~5 cm te ver.
- **De lamp verstoort de ToF niet:** recht in de lamp kijkend stijgt `ambient` ~50× (0,2 → 10,8 MCPS), maar de afstand blijft binnen ~0,5 cm gelijk (witte LED, vrijwel niets op 940 nm). Niet getest: daglicht en grotere afstanden.
- **α uit een sweep** (ToF-afstand als functie van θ): lukte nog niet — bij grote α meet de ToF een "V" met het minimum op de hoek van de bak (voorvlak + schuin zijvlak), geen enkel vlak.
- **α uit links/rechts (stilstaand):** R−L t.o.v. de meting bij α = 0 (nulpunt +0,8 cm op 30 cm, −1,8 cm op 20 cm):

  | α | 30 cm | 20 cm |
  |---|---|---|
  | +20° | −2,3 cm | −1,0 cm |
  | −20° | +4,5 cm | +2,0 cm |
  | +45° | −5,6 cm | −1,4 cm |
  | −45° | geen meting rechts | geen meting rechts |

  Het teken klopt altijd; de grootte klopt alleen op 30 cm bij positieve α (verwacht D·tan α·0,21 rad = 2,3 en 6,3 cm). Op 50 cm onbruikbaar. De asymmetrie komt doordat de ToF 32 mm **rechts** van de lamplijn zit: het rechter ROI kijkt dan naar (of langs) de rechterrand van de bak.

**Gevolg / plan:** de ToF is voor deze taak bruikbaarder dan de ultrasoon. Voorstel (2026-11-24): de ToF naar het midden verplaatsen (tussen de LDR's, zelfde hoogte 73 mm) en de ultrasoon verwijderen — maar eerst de missie in software één keer **ToF-only** draaien met de ultrasoon nog gemonteerd. Bij verwijderen moet het nulpunt van de armgeometrie (`lib/gripper/geometry.py`, nu de voorkant van de ultrasoon) mee naar de ToF, en moeten de ROI-oriëntaties opnieuw met het karton gecontroleerd worden.

**ToF-kalibratie tegen het voorvlak van de lichtbak [GEMETEN] 2026-11-24** (α = 0, laser op de lamp, meetlint lampfront → voorkant ultrasoon; verwachte ToF-afstand = meetlint + 0,3 cm):

| werkelijk (ToF) | `onder` | `m4` | `vol` | US (t.o.v. meetlint) |
|---|---|---|---|---|
| 15,3 | 15,3 | 13,5 | 15,6 | 14,7 (−0,3) |
| 20,3 | 20,0 | 18,5 | 21,3 | 19,2 (−0,8) |
| 30,3 | 31,3 | 29,1 | 31,6 | 29,9 (−0,1) |

`onder` is rond de grijpafstand zonder correctie nauwkeurig (≤ 0,3 cm), `m4` heeft een vaste offset van ~−1,8 cm.

**ToF-only-proef in `tests/test_autodrive.py` [GETEST] 2026-11-24.** Schakelaar `ALLEEN_TOF` (`import test_autodrive as a; a.ALLEEN_TOF = True; a.main()`): ROI `onder` (4×4, 100 ms), obstakelstop en fijnpositionering op de ToF.
- **Eerste rit zonder vangnet: de kar reed de lichtbak omver** (geen schade) — de ToF gaf tijdens het rijden geen bruikbare stop. Sindsdien blijft de **ultrasoon vangnet**: `_obstakel_afstand()` neemt in `ALLEEN_TOF` het minimum van de ToF en de ultrasoon.
- **Vertraging:** tijdens het rijden liep de ToF 4–5 cm (bij 19 cm/s) achter op de ultrasoon (100 ms integratie + leeftijd van de meting). Gecorrigeerd met de odometer (`_tof_gecompenseerd()`: min de sinds het uitlezen gereden afstand en min v × `TOF_LATENTIE_S` = 0,10 s), en de cruise rijdt nu in **twee fasen**: volle snelheid tot ≤ `VERTRAAG_CM` = 40 cm, dan `LANGZAAM_CM_S` = 8 cm/s tot `STOP_CM`.
- **Ritten α = 0° en α = 30°:** beide stoppen netjes (11,2 / 11,6 cm, de stop kwam steeds van de ultrasoon), fijnpositionering op de ToF binnen het venster (11,49 / 11,01 cm), grijpen en terugrit gelukt. Bij 30° viel de ultrasoon op ~30 cm twee keer weg (las ~60 cm) en nam de ToF het over. Bij de stop meette de ToF bij 30° ~1,5 cm meer dan de ultrasoon: dat is geometrie (de ToF kijkt 32 mm naast de lamp op het scheve vlak: 3,2 × tan 30° ≈ 1,8 cm), geen vertraging — nog een reden om de ToF naar het midden te verplaatsen.
- **Hardware 2026-11-25:** ultrasoon verwijderd, ToF naar het midden verplaatst (zelfde hoogte en oriëntatie, dus de ROI-oriëntaties gelden nog).
- **Code omgebouwd naar ToF-only (2026-11-29):** zie *Missie zonder ultrasoon* hieronder. `tests/test_drive.py` en `tests/test_ultrasoon.py` gebruiken de ultrasoon nog en zijn als VEROUDERD gemarkeerd (niet starten).

**Randscan — scheefstand en flesrichting [GEMETEN] 2026-11-29** (`randscan()` in `tests/test_lichtbak_scan.py`, idee van de gebruiker na de handmatige meting in [`tests/TOF_afstand_hoek.md`](tests/TOF_afstand_hoek.md)). De kar staat met de ToF (nu in het midden) op ~10 cm voor het voorvlak, laser op de lamp, en draait langzaam (0,6 cm/s wielsnelheid ≈ 5°/s, gyro-gestuurd, ToF-ROI `m4` op 33 ms) naar links en naar rechts tot de afstand > d0 + 4 cm springt (de rand). Elke meting (hoek, afstand) wordt gelogd in `/randscan.csv`.
- **Alleen de twee randen is onvoldoende:** een scheve bak en een bak die iets opzij staat verschuiven allebei vooral het midden tussen de randen (bij α = 10° maar 1,4°, net als 2,5 mm zijwaarts). Bij gelijke randen gaf de randen-fit één keer zelfs het verkeerde teken (α = −20° gemeten als +14°).
- **Wel goed: α uit het afstandsprofiel binnen het vlak.** Dat hangt alleen van α en de afstand af, niet van een zijwaartse verschuiving (fit van de afstand langs de ToF-straal tot een vlak, draaipunt op de wielas, ToF 36 mm ervóór). Daarna volgt het midden van het voorvlak uit de randen, en de fles ligt 3 cm daarachter.
- `m4` meet ~1,8 cm te kort (`RS_D0_OFFSET_CM`); de randen liggen 1,7° verder dan het model (`RS_RAND_BIAS_GRAD`, gekalibreerd bij α = 0).

| boog-α | α uit profiel (2 runs) | richting fles | wielas → fleshart |
|---|---|---|---|
| 0° | +2,0 / +3,5° | +0,7 / +1,6° | 16,5 cm |
| +20° | +25,0 / +23,5° | +5,5 / +4,8° | 16,4 cm |
| −20° | −20,0 / −20,5° | −2,2 / −2,2° | 16,4 cm |
| +40° | +43,0 / +43,5° | +10,6 / +10,3° | 15,0 cm |
| −40° | −41,0 / −39,0° | −8,3 / −6,4°* | 15,5 cm |

De twee runs per stand: eerst links en eerst rechts (bij een richtingswissel kan het zwenkwiel slippen; dat bleek weinig uit te maken). α klopt over ±40° op ~4° (een fout van 4° in α verschuift de fles maar ~2 mm), de flesrichting is op ~1° herhaalbaar (~3 mm op 16 cm). Zonder randscan zou de kar bij ±40° ~10° (~2,5 cm) naast de fles richten — buiten de grijpertolerantie. \* De analyse op de pc ([`tests/analyse_randscan.py`](tests/analyse_randscan.py), data `randscan_2026-11-29.csv`) reageert op één uitschieter bij de rand; met de randen van de Pico (twee metingen bevestiging) liggen die twee runs dichter bij elkaar. De profielfit draait sinds 2026-11-29 ook op de Pico (~1,3 s); de code staat in [`lib/gripper/randscan.py`](lib/gripper/randscan.py) (`scan()`, `bereken()`), `randscan()` in het testscript is een wrapper. Bij vaste α is de beste afstand D lineair op te lossen, dus alleen α wordt doorzocht.

**Missie zonder ultrasoon [GETEST] 2026-11-29** (`tests/test_autodrive.py`, `import test_autodrive as a; a.main()`):
- **Nulpunt:** alle afstanden in [`lib/gripper/geometry.py`](lib/gripper/geometry.py) zijn nu t.o.v. de voorkant van de ToF (`US_NAAR_TOF_CM` = 0,3 telt de oude ultrasoon-metingen om): `STOP_DIST_CM` = 12,71 cm, `TIP_NEAR_CM` = 11,3, `SHOULDER_X_CM` = −3,42. `tests/test_gripper_geometry.py` bijgewerkt (die faalde al sinds de herijking van 2026-10-31).
- **Nadering:** snelle fase met het volle 16×16-venster (33 ms, vertragingscorrectie 50 ms) tot 40 cm, dan 8 cm/s met venster `onder` (100 ms, correctie 100 ms) tot `STOP_CM`.
- **Vangnet** (de ultrasoon is weg): (1) de langzame fase rijdt nooit verder dan gemeten afstand − `STOP_CM` + 2 cm; (2) 0,5 s geen geldige ToF-meting → stoppen en de missie afbreken. Na een vensterwissel worden de eerste 2 metingen genegeerd en metingen < 3 cm gelden als ongeldig: de droge test vond een eerste meting van **0 mm met status geldig** na een vensterwissel.
- **Randscan in de missie (stap 2c)**, na de fijnpositionering: draai naar de fles en corrigeer de afstand. De absolute afstand van de randscan (m4 + 1,8 cm) is op ~11 cm ~0,5 cm te groot; daarom wordt alleen het verschil t.o.v. de fijnpositionering gebruikt.
- **Grijper staat ~0,6 cm rechts van de middellijn** (`geo.GRIJPER_X_CM`): bij α = +40° en −40° zat de fles beide keren ~0,5–0,75 cm links van het grijpermidden (geen randscanfout, die zou spiegelen). Gebruiker: arm zo laten, software compenseert (~1,9° extra naar links). Daarna zat de fles goed.
- **Terugrit:** de 180°-draai gaat nu op de gyro (niet op stappen: het zwenkwiel slipt bij een richtingswissel) en verrekent de richtdraai van stap 2c; de kruipcorrecties tellen mee in de terugrijafstand. Bij α = −40° kwam de kar eerst terug op 28° i.p.v. 40° op de boog. Let op: na de 180°-draai zit de ToF 3,6 cm **achter** de wielas, dus bij een perfecte terugkeer meet je de ToF ~7 cm verder van de lamp dan bij de start. Resterende afwijking: de aanrijroute is niet recht (LDR-sturing, enkele graden) en de 15 cm achteruit gebeurt na de richtdraai — **[TE DOEN]** gegist bestek over de hele heenweg.
- **Ritten:** α = 0°: randscan α = +2,0°, fles +0,4°; α = +40°: α = +38,6° / +39,9°, fles +8,8° / +8,7° (zonder grijpercorrectie); α = −40°: α = −36,2° / −37,9°. Alle ritten stopten op 12,3–12,7 cm, fijnpositionering 11,74–11,84 cm, grijpen en terugrit gelukt.
- **LDR-nul bij grote scheefstand:** op 1 m wijst de laser bij ±40° net naast de behuizing van de lichtbak. Oorzaak: de lamp straalt gericht (w = 43°), dus de LDR die dichter bij de bundelas zit ontvangt iets meer licht, en de nul schuift ~4° naar de bundelas toe (≈ 7 cm op 1 m, zie de sweeps van 2026-11-24). Bij het naderen wordt dat in cm kleiner; de randscan corrigeert de rest.

**Afzetbak — voorbereiding [GEMETEN] 2026-12-02.** Doel: een tweede, identieke bak (zonder lamp) staat binnen 1 m van de lichtbak, nooit erachter (hooguit haaks ernaast), met het voorvlak naar de lichtbak. Na het grijpen zoekt de kar die bak met de ToF, zet de fles erop en rijdt terug naar het startpunt. Draagstand van de arm met fles: `ARM_DRAAG_GRAD` = 20° in `tests/test_autodrive.py` (bij 10° liep de fles tegen de arm); de fles zit dan achter de ToF, dus die blijft vrij zicht houden.

`zoekscan(label)` in `tests/test_lichtbak_scan.py`: 360° rondkijken (gyro-gestuurd) per ToF-venster, log in `/zoekscan.csv` (data: `zoekscan_2026-12-02.csv`, met de lichtbak als stand-in, rechts van de kar):

| bak | `vol` (16×16, 33 ms) | `vol200` (16×16, 200 ms) | `8x8_200` |
|---|---|---|---|
| lege ruimte (1,2 m vrij) | geen spookvoorwerpen binnen 120 cm (de vloer geeft geen echo); de omgeving op 121–219 cm | idem | alleen hier en daar 123–153 cm |
| 50 cm | 75–98°, 47–52 cm | 81–101°, 49–53 cm | 87–103°, 47–53 cm |
| 100 cm | 83–96°, veel gaten | **81–97°, 100–115 cm, aaneengesloten** | 2 metingen |
| 120 cm | niets | 81–85°, 117–122 cm, 2 metingen | 1 meting |
| 100 cm, 40° gedraaid, 5°/s | — | **85–95°, 6 metingen, 103–121 cm** | — |

`m4` en `onder` zien in een lege ruimte niets (bereik < ~1 m). **Conclusie: zoeken met `vol200`, langzaam (~5°/s); betrouwbaar tot ~1 m, op 1,2 m net.** Daarom zoekt de kar niet vlak voor de lichtbak maar op een punt ~40 cm vóór de lichtbak op de loodlijn door het voorvlak (de richting volgt uit α van de randscan): daarvandaan ligt het hele zoekgebied (halve cirkel van 1 m vóór de lichtbak) binnen ~1,1 m. Zoekregel: het dichtstbijzijnde aaneengesloten stuk met afstand ≤ ~115 cm, de richting van de lichtbak en alles achter de lijn van zijn voorvlak overslaan.

**Zoekmodule [GETEST] 2026-12-02** ([`lib/gripper/zoek.py`](lib/gripper/zoek.py)): `scan()` (360° met `vol200`, ~5°/s), `segmenten()` en `vind_bak(log, uitsluiten)`. Een stuk telt als bak als het aaneengesloten is (≤ 1 ongeldige meting ertussen), ≤ 115 cm, ≥ 2 metingen, en binnen 10° naast het stuk aan beide kanten een meting ligt die ongeldig of ≥ 25 cm verder is — niet per se de directe buur: aan de rand loopt de afstand geleidelijk op omdat het brede venster half bak, half achtergrond ziet. Op de logs: lege ruimte → niets; 50 cm → 91°; 100 cm → 87°; 100 cm 40° gedraaid → 88° (bak op ~90°); 120 cm → niets. Op de kar (`zoek_test()` in `tests/test_lichtbak_scan.py`, zoek en draai ernaar): bak op ~80 cm **recht → laser 7 mm naast het midden (~0,5°)**; bak scheef → 3,5 cm naast het midden (de naar de kar gedraaide kant kaatst sterker terug). Afstand uit de zoekscan 82–85 cm bij een gemeten ~75 cm — niet kritisch, de nadering stopt op de ToF. Zoekgrens 125 cm i.p.v. 115 (een kleine bak wordt ~7–10 cm te ver gemeten: 82 cm bij 75 cm werkelijk; muren op 121 cm vallen weg door de contrastregel).

**Volledige missie met afzetten [GETEST] 2026-12-02** (`tests/test_autodrive.py`): LDR-scan → naar de lichtbak (snel tot 40 cm, langzaam tot `STOP_CM`, beide op het volle ToF-venster, drempel pas na 2 opeenvolgende metingen) → fijnpositioneren (venster `onder`) → randscan + richten → grijpen, arm naar de draagstand (20°), 15 cm achteruit → **naar het zoekpunt 40 cm vóór de lichtbak op de loodlijn** (ligging uit de randscan + gegist bestek) → 360° zoeken (`zoek.py`; de lichtbak zelf en alles > 10 cm achter zijn voorvlak uitgesloten) → naar de afzetbak (zonder LDR) met **herrichten bij ~40 cm** (scan ±25°) → fijnpositioneren + randscan + richten → **fles neerzetten** (arm 170°, grijper open, arm naar rust) → 15 cm achteruit → op gegist bestek terug naar de start. Vindt de kar de afzetbak niet, dan zet hij de fles bij de start neer. Eerste volledige rit: de zoekscan zag de lichtbak (39 cm, terecht uitgesloten) en de afzetbak (52 cm); herrichten vond de bak op −0,1°; **fles binnen 1 cm op de afzetbak, kar binnen 1 cm terug op het beginpunt.** Onderweg opgelost: een herstart van de ToF vlak vóór het rijden gaf een onzinmeting (nu: venster alleen herstarten als het verandert, 3 metingen weggooien, drempels pas na 2 bevestigingen); het kleine venster in de langzame fase liet het vangnet afgaan (nu het volle venster). Armsnelheid nu 180°/s (bij lage snelheid slingert de arm), grijper 20°/s; webserver: armsnelheid-slider 10–180°/s, de joystick bepaalt bij de arm alleen de richting (op de kar getest 2026-12-03).

**Gegist bestek [GETEST] 2026-12-02** ([`lib/stepper/gegist.py`](lib/stepper/gegist.py), test: [`tests/test_gegist.py`](tests/test_gegist.py)). Positie (x, y) van het midden van de wielas en koers h t.o.v. het startpunt; koers uit de geïntegreerde gyro (met bij de start gemeten bias), afstand uit de signed odometer (`stepper_ramp.distance()`). Tijdens rijden roept de lus `tick()` aan; blokkerende bewegingen (gyro-draai, creep, randscan) gaan via `pauze()`/`hervat(afstand, gemeten_draaihoek)`. `naar_start()` geeft de draai en de afstand terug naar de oorsprong, `naar_beginkoers()` de draai terug naar de beginrichting. Test: route 40 cm, +90°, 30 cm, −135°, 30 cm, 10 cm achteruit (~2,4 m met drie draaien), dan in twee benen terug en terug naar de beginkoers: **eindigde ~1 cm links en ~1 cm vóór het startmerk, koers binnen meetnauwkeurigheid.** **In de missie [GETEST] 2026-12-02** (`tests/test_autodrive.py`): het bestek start ná de LDR-scan (die draait alleen op de plek, dus dat is ook het startpunt) en volgt de cruise, fijnpositionering, randscan (`randscan.netto_draai`), richtdraai en de 15 cm achteruit. De terugrit (stap 4) is nu: draai naar de start, rechtuit in twee benen (10 cm/s, laatste 15 cm opnieuw berekend), draai naar de beginkoers (de richting na de scan); de oude kompas-terugrit is vervallen. Rit bij α = +40°: heenweg boog ~14° naar rechts (LDR richting de bundelas), terugkeer **op de juiste afstand en ~2 cm opzij** van het startmerk (was ruim 20 cm bij −40° met de oude terugrit).

Ook gewijzigd: de afstand voor de harde grens van de langzame fase wordt nu met het volle ToF-venster gemeten (venster `onder` gaf op ~35 cm voor een 40° scheve bak 3x geen geldige meting en de missie brak af).

**STOP / HERVAT / AFBREKEN in de missie [GETEST] 2026-12-03** (`tests/test_autodrive.py`, `lib/stepper/stepper_ramp.py`). `stepper_ramp.vraag_stop()` stopt de wielen hard (`halt()`: drivers blijven bekrachtigd, geen stapverlies, dus het gegist bestek blijft kloppen) en zet een vlag; `busy()` en `Move.service()` gooien dan `stepper_ramp.Gestopt` (anders zou een wachtlus na `halt()` denken dat de beweging klaar is). Draaiers geven de tot dan gedraaide hoek mee in `Gestopt.gyro` (`rotate_deg_gyro`, `zoek.scan`; de randscan telt hem op in `netto_draai`), zodat het bestek ook een onderbroken draai meetelt. De LDR-scan en de servo-wachtlussen (`wacht_arm_klaar`, `wacht_servo_klaar`, `grijp_dicht`) controleren de vlag ook. De missie is opgedeeld in stappen (`_stap(sc, naam, fn, ...)`); bij `Gestopt` worden J1+J2 en de grijper bevroren op hun huidige stand (grijpen op stroom: positie vasthouden), de ToF opnieuw op het volle venster gestart en wacht de missie op `hervat()` (de onderbroken STAP opnieuw, vanaf de plek waar de kar nu staat: elke stap bepaalt zijn doel opnieuw uit de sensoren of het gegist bestek; de 15 cm achteruit rijdt alleen het restant; fijnpositioneren + randscan draaien eerst terug naar de beginkoers van de stap) of `afbreken()` (veilig afsluiten: grijper en arm naar rust, laser uit). De kar mag tijdens een STOP **niet met de hand verplaatst** worden. Test zonder webserver: `missie_met_stops()` / `main(stops)` geeft via een timer een STOP x seconden na het begin van een stap en hervat of breekt af na y seconden. Volledige missie met 5 STOPs (cruise, randscan, grijpen, zoekscan, terugrit): elke keer correct hervat, fles op de afzetbak, terug op het startpunt (op het oog). STOP tijdens de randscan op −14,7° → eerst +13,9° terug, fijnpositioneren binnen het venster; STOP tijdens het grijpen + AFBREKEN → veilig afgesloten. Vanuit de webserver werkt STOP tijdens de missie pas als de missie op de tweede kern draait (volgende stap).

**Vangnet ook in de snelle fase (2026-12-03):** één run reed op ~60 cm recht op de lichtbak af en duwde hem weg ("geen bak gevonden binnen 300 cm"); oorzaak onbekend (de cruise-regels waren niet bewaard, de ToF werkte daarna gewoon, een herhaling ging goed). Nu stopt ook de snelle fase na `VANGNET_GEEN_TOF_SNEL_MS` = 1000 ms zonder geldige ToF-meting, en het cruise-log telt geldige/ongeldige metingen met de laatste foutstatus. Het wegduwen is volgens de gebruiker ook al eens gebeurd toen de ultrasoon er nog was, dus de oorzaak zit waarschijnlijk niet in de sensor. Daarom ook een **startgrens** die niet van metingen onderweg afhangt: vlak voor de snelle fase stilstaand de afstand meten en nooit verder rijden dan beginafstand − `VERTRAAG_CM` + `STARTGRENS_MARGE_CM` (5 cm); wordt die grens bereikt zonder ToF-drempel, dan gaat de kar door naar de langzame fase (die zijn eigen harde grens heeft). Ziet de ToF bij de start niets, dan geen grens. Getest 2026-12-03: beginafstand 46,6 cm → max 11,6 cm, drempel viel precies op de grens; bij de afzetbak 48,3 → 13,3 cm; missie compleet.

**Armsnelheid en slingeren (2026-12-03):** de arm slingert vooral als de wielmotoren stroomloos zijn (de kar wiegt mee); met bekrachtigde motoren is het bij bijna alle snelheden weg, bij lage snelheden nog licht waarneembaar. Arm- en grijpersnelheid staan nu in `config.json` (servo-sectie: `arm_snelheid_grad_s` = 90, `grijper_snelheid_grad_s` = 20, gelezen door `servo_crl.ARM_SNELHEID_GRAD_S`/`GRIJPER_SNELHEID_GRAD_S`) en gelden voor de missie en de beginstand van de arm-slider in de webserver. De webserver zet de wielmotoren automatisch weer aan zodra de arm-joystick beweegt.

---

### `webserver` — microdot-websocket (Pico 2 W)

Webserver op basis van **microdot** (asyncio) met een websocket, zodat het karretje vanuit een standaard browser bediend en uitgelezen kan worden. Is ontworpen om op **core 0** naast de hoofdcontroltaken te draaien; core 1 is gereserveerd voor ICM-20948 + display. De interactie tussen MicroPython, CYW43/lwIP, `_thread` en de control-loop moet nog onder belasting worden gevalideerd.

**Functionaliteit (gerealiseerd 2026-11-11 in `tests/test_webserver_rc.py`, opvolger van de `test_webserver.py`-PoC; uitgebreid 2026-11-13):**
- **Sensoren uitlezen** (browser, 10 Hz, ECHTE waarden): LDR A/B in %, ultrasoon- en ToF-afstand in cm, kompasrichting in graden (8-windstreken-kompasroos), J1/J2/grijper-percentages, rijsnelheid/bochtsnelheid.
- **Directe rijbesturing:** twee joysticks (links: arm/grijper -- strekken/intrekken/openen/sluiten; rechts: rijden -- voor/achter/bocht), arcade-mixing via de nieuwe `stepper_ramp.LiveDrive`-klasse (software-versnellingslimiet, GEEN vaste afstand/HeadingController zoals `Move`), met een **noodstop-knop** en een **deadman** (400 ms zonder joystick-bericht -> automatische stop). Obstakelstop: de kortste van ultrasoon/ToF tegen `geo.STOP_DIST_CM` blokkeert alleen verder voorwaarts rijden. Een verticale **slider** naast de rij-joystick begrenst de maximale rijsnelheid (client-side schaalfactor op `drive.fwd`/`turn`, 10-100%). Een **MOTOR AAN/UIT**-knop maakt de stepper-drivers stroomloos (`stepper_ramp.enable()`/`disable()`) om de kar met de hand te kunnen verplaatsen; de joystick wordt dan ook genegeerd in `control_task` (anders zou `LiveDrive` de driver bij de volgende beweging stilletjes weer inschakelen).
- **Eenmalige commando's:** LDR-scan en laser aan/uit, BLOKKEREND tijdens de aanroep (telemetrie/besturing bevriezen kortstondig, zie de aandachtspunten hieronder). Sinds 2026-11-13 ook een **AUTODRIVE**-knop (met bevestigingsdialoog) die de volledige autonome pick-up-missie uit `tests/test_autodrive.py` start -- zelfde blokkerende tradeoff, maar voor de hele missieduur (30s-2min): telemetrie EN de STOP-knop werken dan niet. `test_autodrive.py` is daarvoor opgesplitst in `missie(sc, sensor)` (de stappen, herbruikbaar) en `main()` (standalone `mpremote run`, onder een `__name__`-guard); de webserver geeft zijn EIGEN `sc`/`sensor`/`tof` door via de nieuwe `test_autodrive.set_hardware()` i.p.v. dat de missie een tweede I2C/VL53L1X-object op dezelfde bus aanmaakt.
- Arm/grijper-besturing is NIET-blokkerend: `ServoController.servo_pos()` zet alleen een doel+snelheid, de beweging zelf loopt via de hard-IRQ-gekoppelde `update_all()` (zie `lib/servo/servo_crl.py`) -- geen aparte "service"-aanroep nodig vanuit de webserver-lus.

**Netwerk:** AP-modus (kar als eigen accesspoint) heeft de voorkeur voor mobiel gebruik; station-modus optioneel. SSID/wachtwoord in de centrale `config.json`.

**Client is altijd een apart extern apparaat.** Besturing en logging (websocket én `/log.csv`) gebeuren per ontwerp altijd vanaf een **losse pc, laptop of tablet** die met het AP van de kar verbindt — nooit vanaf de pc die de Pico via USB programmeert/opvolgt (die kan gewoon op het normale netwerk blijven, los van de kar). Testscripts en documentatie (zie `tests/test_data_logging.py`) gaan hier consequent van uit.

**Afhankelijkheid:** `lib/microdot/microdot.py` (kern) + `lib/microdot/microdot_websocket.py` (websocket-extensie, zelf geschreven als platte aanpassing van upstream's `src/microdot/websocket.py` — upstream verwacht een echt `microdot/`-pakket met onderling verwijzende submodules, wat niet past bij dit project se platte `/lib` op de Pico; zie de kop van dat bestand). Importeren als `from microdot_websocket import with_websocket`, NIET `from microdot.websocket import ...` (dat laatste faalt op de Pico). Hardware-geverifieerd 2026-11-09: `tests/test_webserver.py` start AP + webserver + websocket-route zonder fouten; RAM-kost `network`+`asyncio`+`microdot`+`microdot_websocket` samen ≈ 45 KB van de 520 KB SRAM (apart gemeten: microdot_websocket.py zelf ≈ 24,5 KB boven op microdot.py's ≈ 18,8 KB).

**Aandachtspunten / beperkingen:**
- **Async-refactor grotendeels gedaan (2026-11-11):** rijden (`LiveDrive`) en arm/grijper (`servo_pos()`) zijn niet-blokkerend. **Nog open:** `ldr_scan_isr.scan()` zelf is nog een blokkerende meerdere-seconden-aanroep; tijdens een scan bevriezen telemetrie EN besturing kortstondig (de kar wordt er daarom expliciet vóór stilgezet). Sinds 2026-11-13 geldt dezelfde bewust aanvaarde tradeoff, maar veel langer (30s-2min), voor de AUTODRIVE-knop (`test_autodrive.missie()`) -- die is NIET async omgezet, bewuste keuze (gebruiker, 2026-11-13: "blokkerend, geen ingreep" i.p.v. de STOP-knop ook tijdens de missie laten werken). Een volledige async-refactor van `scan()`/de missie zelf staat nog open. **2026-12-03:** de missie zelf kan nu gestopt, hervat en afgebroken worden (zie *STOP / HERVAT / AFBREKEN* hierboven); om dat vanuit de webserver te kunnen doen en de telemetrie door te laten lopen, gaan scan en missie naar de tweede kern (`_thread`). ToF-only webserver (arm-snelheidsslider 10–180°/s, grijper max. 20°/s) op de kar getest: telemetrie, rijden, obstakelstop, arm, grijper, laser/motor/STOP, SCAN en AUTODRIVE werken; na AUTODRIVE wordt de LDR-sampling weer aangekoppeld en de laserstatus gelijkgetrokken.
- **Geheugen:** microdot + asyncio + lwIP + bestaande modules op ~520 KB RAM is haalbaar maar krap. **Gemeten (2026-11-09):** `network`+`asyncio`+`microdot`-kern+`microdot_websocket` samen ≈ 45 KB -- ruim binnen de marge.
- **Veiligheid:** deadman-stop (zie boven) en een losse STOP-knop, zodat een rijdende kar bij connectieverlies of in een noodgeval niet doorrijdt. Nog geen uitgebreide commandovalidatie (bv. tegen corrupte/kwaadwillige JSON) -- voor een AP die alleen door eigen apparaten benaderd wordt is dit vooralsnog geaccepteerd risico.
- **[BELANGRIJKE HARDWARE-BEPERKING, gevonden 2026-11-11]** PIO2 SM0 (SM-id 8) wordt door de CYW43-WiFi-chip zelf geclaimd zodra WiFi actief is (AP- óf stationmodus): `StateMachine(8, ...)` geeft dan `StateMachine claimed by external resource`. `ldr_scan_isr.py`'s `LDR_SM_ID` is daarom verzet van 8 naar 9 (PIO2 SM1; SM10/11 ook vrij bevestigd). Geldt voor ELK toekomstig PIO-gebruik zolang WiFi ooit actief kan zijn, niet alleen voor de LDR-scan.

---

## Bekende issues / TODO

- [x] `lib/LDR/ldr_scan_isr.py` — herzien scan-algoritme geïmplementeerd: 370°-scan (geen pre-roll), helderste A≈B-kruispunt i.p.v. som-maximum, kortste weg terug met vaste backlash-benadering, en begrensde closed-loop null-seek op A−B. Nog op hardware verifiëren.
- [x] **ICM-20948 driver geïmplementeerd.** Nieuwe driver `lib/ICM20948/icm20948.py` met dezelfde API als de Tuupola-driver (`acceleration`, `gyro` in rad/s, `magnetic` in µT, `temperature`, `whoami`); basic/fusion/kalibratiescripts en tests heten `ICM20948`/`test_icm20948_*`. Kalibratiewaarden gaan als `mag_offset=`/`mag_scale=` naar de `ICM20948`-constructor. De magnetometerassen worden in de driver uitgelijnd op die van accel/gyro (X gelijk, Y en Z omgekeerd volgens datasheet), wat de kantelcompensatie in `fusion.py` nodig heeft.
- [x] Na levering ICM-20948: `tests/test_icm20948_i2c_scan.py` draaien (WHO_AM_I `0xEA`, `0x0c` na bypass, AK09916 `0x48`/`0x09`). Daarna: asuitlijning van de magnetometer controleren (kop naar het noorden en 90° draaien → koers verandert ~90° in dezelfde richting als de geïntegreerde gyro-Z), `GYRO_Z_SIGN` opnieuw verifiëren (andere chip/montage), bias, magnetometerkalibratie en hardwaregedrag met draaiende stappenmotoren. **Bevestigd (gebruiker, 2026-11-12):** het kompas loopt zichtbaar correct mee in de live kompasroos van `tests/test_webserver_rc.py`, inclusief met draaiende stappenmotoren — dit dekt het hardwaregedrag-deel van deze stap.
- [x] OLED (SSD1306) — geïntegreerd en op hardware gebruikt in meerdere scripts (`tests/test_drive.py`: stap/afstand/LDR/stepper/servo-status live tijdens de missie; `tests/test_TOF.py`, `tests/test_led.py`, `tests/test_kompas_richtingen.py`/`test_kompas_vloerkalibratie.py`). Niet als één centrale, herbruikbare "displayroutine"-module (elk testscript heeft zijn eigen `toon()`-achtige functie) — dat was het oorspronkelijke voorstel in `te_doen_NL.md`, maar in de praktijk per script ingevuld.
- [x] GPIO-tabel gecontroleerd en geverifieerd tegen KiCad netlist V1.2 (zie [hardware/gpio_pinout.md](hardware/gpio_pinout.md))
- [ ] `test_all.py` converteren naar afzonderlijke testfuncties per module; `test_all.py` behouden als snelle controletest.
- [x] Stepper 1/64: `STEPS_REV = 12800` in code gezet. `F_PIO` staat op 15 MHz; de berekende resterende snelheidsafwijking is ~0,43 %.
- [x] TMC2209 MS-bedrading fysiek geverifieerd (2026-11-01): `MS1→GND`, `MS2→VCC_IO` klopt — bevestigt 1/64 microstepping (`STEPS_REV = 12800`).
- [x] `WHEEL_CIRC` gecorrigeerd naar de gemeten 19,1 cm (was 20,94 → 8,8 % te korte afstanden). `TRACK_WIDTH = 13,6 cm` toegevoegd. **Nadien verder herijkt — zie 2026-11-01 hieronder.**
- [x] `MOTOR_TURN_SIGN = +1` en `GYRO_Z_SIGN = -1` bevestigd op hardware (2026-10-21): `rotate_deg(+90)` draait naar rechts, `heading()` +90, gyro +90,8°.
- [x] **`LDR_DIFF_SIGN` bevestigd (2026-10-31):** fysieke bedrading gecontroleerd met `test_ldr.py` — LDR A links, LDR B rechts, gezien van achter de kar mee in de rijrichting (kar-eigen lichaamsframe, niet gespiegeld). Komt overeen met de eerdere richtingsmeting in `Meting_LDR_afstand_hoek.md` ("B is de rechter cel"). `LDR_DIFF_SIGN = +1` blijft dus staan.
- [x] **`CYCLES_FIXED` op hardware gemeten (2026-11-01)** met `meet_frequentie()` (geen logic analyzer beschikbaar) — zie de toelichting bij `CYCLES_FIXED` hierboven. Waarde ongewijzigd gelaten (13); pulsbreedte/wegvallende stappen nog niet onafhankelijk bevestigd zonder logic analyzer.
- [x] **Maximale snelheid gemeten (2026-11-01).** Bij de huidige `ACCEL_CM_S2=55`: 30cm gecommandeerd liep soepel (meetlint klopte, geen slip) bij 19,1/24/27/29/29,5 cm/s; bij 30 cm/s slipte een wiel (33,5cm i.p.v. 30cm). De praktische tractiegrens ligt dus net onder 30 cm/s — ruim boven de huidige `V_MAX_CM_S=19,1`. Waarde **niet verhoogd** (blijft op 19,1 met ruime marge); dit was een meting van het plafond, geen besluit om dichter tegen de grens te gaan rijden. `kp_ldr`/`kp_gyro` afstemmen staat nog open. Daarna beslissen of `stepper.py` vervalt.
- [x] **Afstandsschaal (`WHEEL_CIRC`) — eerste check na de bandwissel (2026-11-01) misleidend gebleken.** 30cm-meetlint-check gaf toen ~30cm (leek te kloppen), maar dat was vóór het zwenkwiel goed was afgesteld. Zie de volgende regel voor de echte, latere herijking.
- [x] **Rotatieschaal (`TRACK_WIDTH_EFF`) herijkt (2026-11-01)** na de nieuwe banden: 11,26 → 12,20 cm, in 3 stappen geconvergeerd (kompasmeting + visuele bevestiging, laatste stap over 3 omwentelingen voor een betere signaal/ruis-verhouding — zie *Odometriekalibratie* hierboven). `ROT_SCALE_L`/`ROT_SCALE_R` (scan-richtingscorrecties) zijn ook hermeten: beide naar 1,0, geen richtingsasymmetrie meer met de nieuwe banden.
- [x] **`WHEEL_CIRC` nogmaals herijkt (2026-11-01, los van de bandenwissel): 19,1 → 21,33 cm.** Bij het testen van max. snelheid/versnelling bleek 30cm gecommandeerd 33,5cm werkelijk af te leggen (meetlint), bij meerdere snelheden (19,1 en 24 cm/s) evenveel — dus geen snelheidsslip. Oorzaak: het goed afstellen van het zwenkwiel (dat eerst scheef stond) veranderde de belaste rolomtrek van de aandrijfwielen. Omdat `TRACK_WIDTH_EFF`/`WHEEL_BASE_CM` via `CM_PER_STEP` van `WHEEL_CIRC` afhangen, moesten die proportioneel mee (12,20 → 13,66 cm), met het kompas herbevestigd. **Les: de zwenkwiel-afstelling is een derde factor die `WHEEL_CIRC` beïnvloedt, naast de bandenwissel zelf — controleer bij toekomstige mechanische aanpassingen altijd opnieuw met een meetlint, niet alleen op het moment van de bandenwissel.**
- [x] Rijden-naar-licht: de segmentgewijze aanpak is **vervangen** door de doorlopende kruisfase met bijsturing per slice in `stepper_ramp.py`, plus positioneren op de **bundelas** via de genormaliseerde helderheid `Q`. Zie de sectie *Rijden naar de lichtbron*.
- [x] `LDR_R_MIN_OHM` uiteindelijk naar 100 in `lib/LDR/ldr_scan_isr.py`. Delertopologie gedocumenteerd in de code.
- [x] `LDR_R_FIXED_OHM`: 10 000 → 1000 (voor resolutie op de bundelas) → **weer 10 000**, na het terugzetten van R29/R30 naar 10 kΩ met de nieuwe, fellere lichtbron. Later vervangen door **47 000** na de definitieve meting. `tests/test_ldr_beam.py` (`controleer_config()`) waarschuwt als code en hardware uit elkaar lopen.
- [x] `measure_now()` en de bewegende `scan()` middelen nu **10 samples, 1 ms uit elkaar** tegen de 100Hz-netrimpel van de LED-lichtbron; `scan()` doet dit niet-blokkerend met een ringbuffer en koppelt elk gemiddelde aan de gemiddelde stepperpositie van hetzelfde venster.
- [x] **Fase-gesynchroniseerde achtergrond-sampling toegevoegd:** `ServoController.attach_tick_callback()` (`lib/servo/servo_crl.py`, GPIO5-IRQ omgezet van falling naar **rising** edge) plus `start_synced_sampling()`/`read_synced()` in `lib/LDR/ldr_scan_isr.py`. Zie *Rijden naar de lichtbron* → Fase-gesynchroniseerde achtergrond-sampling.
- [x] **Servo-timing niet verstoord (2026-10-31):** 5× een 20°-slag van servo 1 getimed (ServoController, `graden_per_sec=20`), met en zonder actieve `start_synced_sampling()`. Identiek: 980-981 ms in beide gevallen (geen meetbaar verschil). `_sync_tick()` kost dus te weinig tijd in de harde IRQ om `update_all()`/de vaste 20 ms-stap merkbaar te vertragen.
- [x] **Drift-aanname bevestigd, sneller dan verwacht (2026-10-31):** `tests/test_ldr_s.py` (RAW/AVG/SYNC naast elkaar) liet over ~6 s een gestage drift in `read_synced()` zien (A: 49,7→50,5 %, B: 51,9→53,0 %) terwijl `measure_now()` (AVG) in diezelfde tijd vlak bleef (49,6-49,9 % / 51,9-52,3 %) — exact het voorspelde fase-wegdrift-effect van de onafhankelijke 50Hz-servo- en 230V-net-oscillators. De drift is dus op de schaal van **seconden**, niet minuten (sneller dan de ondergrens die eerder aangenomen was) — voor een rijsegment van een paar seconden blijft de bias dus niet helemaal statisch. Het verschilsignaal A−B bleef wel nagenoeg constant (beide kanalen drifted gelijk op), wat de aanname bevestigt dat een **differentieel** gebruik (zoals `ldr_diff`) de bias grotendeels opheft.
- [x] **`lib/ultrasoon/ultrasoon.py` — factor-2-bug gevonden en gefixt (2026-11-02).** `read_cm()`/`read_us()` kwamen structureel ~2x te laag uit (gebruiker merkte: 10cm gemeten was in werkelijkheid 20cm). Oorzaak en fix: zie de toelichting bij `lib/ultrasoon/ultrasoon.py` hieronder. Bevestigd op hardware (20,8cm gemeten, meetlint klopte exact). **[TE VERIFIËREN]** welke eerdere metingen/besluiten die op een live `read_cm()`-waarde leunden (niet op een losse meetlint-/ruler-meting) hierdoor zijn beïnvloed — de eerdere ultrasoon-`WHEEL_CIRC`-poging is al gecorrigeerd (zie *Odometriekalibratie*); een echte stop-op-`STOP_DIST_CM`-rit is nog niet end-to-end getest, dus daar is vermoedelijk geen eerder "fout" resultaat om te herzien.
- [x] **ADC-mux-conflict getest (2026-11-01): geen probleem.** `start_synced_sampling(sc)` geactiveerd vóór een volledige 370°-scan, zodat de servo-tick (`_sync_tick()`) daadwerkelijk vuurde tijdens de scan. De scan liep schoon door (null-seek convergeerde tot 0,03% restfout) en `read_synced()` gaf ná de scan een zinnige, gebalanceerde waarde (44,4/44,2%) — geen corruptie. De bestaande softwarematige vergrendeling in `_sync_tick()` (negeert ticks zolang `_mode == "scan"`) werkt dus zoals bedoeld.
- [x] `WHEEL_BASE_CM` in `ldr_scan_isr.py` gecorrigeerd van 18,5 naar 13,6 cm — een 370°-scan draaide in werkelijkheid 503°.
- [x] **LDR-kalibratie (2026-10-19):** `LDR_GAIN_B` vervangen door de machtscorrectie `LDR_B_GAMMA`/`LDR_B_LN_C`, `LDR_R_FIXED_OHM` → 47 000 (werkelijke R29/R30), `LDR_R_MIN_OHM` 20 Ω → 100 Ω, `LDR_R_MAX_OHM` 20 kΩ → 5 MΩ, nieuw richtingssignaal `ldr_diff = ln R_A − ln R_B'`. Gebaseerd op [`Meting_LDR_afstand_hoek.md`](Meting_LDR_afstand_hoek.md).
- [x] **HeadingController op hardware getest (2026-11-01): standaardwaarden blijken al goed.** 50cm rechtuit gereden op `V_MAX_CM_S` met `read_synced_diff()` als `ldr_diff` en `gyro_z_deg_s(sensor)` als `gyro_rate`, standaard `kp_ldr=25,0`/`kp_gyro=0,6`/`deadband=0,03`. Gelogd gedrag: de eerste ~35cm bleef het LDR-verschil binnen de dode band (geen bijsturing); vanaf ~36cm liep het net erover, waarna de regelaar kalm en zonder slingeren bijstuurde (setpoint geleidelijk naar ~0,8°/s, eindigde op +0,5° afwijking over 50cm). Gebruiker bevestigde visueel: geen zigzag/slingeren. **Geen aanpassing van `kp_ldr`/`kp_gyro` nodig.**
- [x] **Opgehelderd (gebruiker, 2026-11-12):** de pull-up staat nu op 47 kΩ (niet 10 kΩ of 1 kΩ zoals de oorspronkelijke vraag vergeleek — die discussie is met de huidige 47 kΩ-keuze achterhaald). Gemeten laagste spanning op de ADC: **0,26 V** (felste licht) — bevestigt dat de LDR niet naar 0 Ω/0 V verzadigt, consistent met `LDR_R_MIN_OHM = 100 Ω` (impliceert ≈4 kΩ werkelijke LDR-weerstand bij dat punt, uit de spanningsdeler met R_FIXED=47 kΩ op 3,3 V).
- [x] **Delertopologie bevestigd (2026-11-01).** Geen nieuwe meting nodig: de bestaande reeks in `Meting_LDR_afstand_hoek.md` (4m → 0,05m) laat de ADC/spanning al gestaag dalen van ~2,9V (4m, donker) naar ~0,34V (0,2m, fel) — precies het gedrag dat `_adc_to_res_ohm()` aanneemt (LDR als pull-down, feller licht → lagere R → lagere ADC). Correctie op de oorspronkelijke verwachting hieronder: een LDR kan nooit 0Ω worden, dus de ADC zakt bij fel licht naar een **klein, niet-nul minimum** (consistent met `LDR_R_MIN_OHM = 100Ω`), niet naar 0.
- [x] **370°-scan opnieuw gecontroleerd (2026-11-01)** met de herijkte `WHEEL_BASE_CM = 12,20cm` (nieuwe banden). Twee scans uitgevoerd (de eerste ongeldig: lichtbron per ongeluk verschoven tijdens/na de scan); de tweede, met een stabiele lichtbron, vond de piek op 87,9°, de closed-loop null-seek convergeerde tot -0,015% restafwijking, en de laserstip viel visueel op de lichtbron — bevestigd door de gebruiker. `ROT_SCALE_L`/`ROT_SCALE_R` zijn hierna apart hermeten (kompasmeting, zie *Randvoorwaarden/afhankelijkheden* bij `WHEEL_BASE_CM`): beide ~1,0, de links/rechts-asymmetrie van de oude banden is verdwenen.
- [x] **`γ` gemeten (2026-11-01):** 0,55 (was 0,7, ongemeten aanname) — zie *Rijden naar de lichtbron → Randvoorwaarden/afhankelijkheden*.
- [x] **`w` gemeten (2026-11-01):** 43,3° (was 33°, ongemeten) — breder dan gedacht. Alle laterale-foutbegrotingen herrekend; de "gehalveerde spleet"-maatregel alleen is nu waarschijnlijk niet genoeg voor voorwerpen >4cm. Zie *Foutbegroting* en *Laterale nauwkeurigheid versus grijpertolerantie*.
- [ ] **Spleet lichtbron halveren — AFGEWEZEN (gebruiker, 2026-11-12): "doen we voorlopig niets aan, als we hem kleiner maken lost dit niets op."** De grijper verdraagt maar ±(8,5 − breedte)/2 cm laterale afwijking (herijkt 2026-10-31), en de huidige bundel haalt ≈ ±2,9cm (herijkt 2026-11-01 met de gemeten `w=43,3°`). Het oorspronkelijke voorstel (de spleet verticaal halveren) is dus verworpen als onvoldoende/niet de juiste hefboom — **moeten zoeken naar een andere optimalisatie** (nog te bepalen welke: scherpere bundel op een andere manier, betere ultrasoon/odometrie-nauwkeurigheid, of iets anders). Blijft open.
- [x] Laterale tolerantie van de grijper vastgesteld: **±(8,5 − objectbreedte)/2 cm** (herijkt 2026-10-31, was 8,7). Zie *Grijpergeometrie en eindpositionering*.
- [x] **Kaakdiepte opgemeten (2026-10-31):** vingerlengte (scharnier→top) = **2,7 cm**. Bepaalt een mogelijk lagere ondergrens voor het grijpvenster (tot TIP_NEAR_CM − 2,7 = 8,3cm i.p.v. de conservatieve 11,0cm) — nog niet in `grip_window_cm()` verwerkt, vraagt een bewuste ontwerpkeuze. Zie *Grijpergeometrie en eindpositionering*.
- [x] **Derde meetpunt van de grijper gedaan (2026-10-31)**, bij J4=78° (opening 7,5cm, niet precies 5cm door sterke niet-lineariteit): gemeten 13,5cm tegen 11,56cm voorspeld — 17% afwijking, veel groter dan verwacht. Cirkelboog-fit op de 3 punten (r≈3,99cm) bevestigt de vierstangen-hypothese (klopt met de ontworpen balklengte 4,2cm), maar een vervangformule is nog niet betrouwbaar te maken met deze 3 punten. Zie *Grijpergeometrie en eindpositionering*.
- [x] **Arm uitklappen boven het voorwerp en dan laten zakken**, in plaats van horizontaal naar voren vegen. Voorkomt dat een kaak het voorwerp omstoot bij een laterale afwijking. **Opgelost door een bestaande randvoorwaarde (gebruiker, 2026-11-12):** "als we het schouder en elleboog gewricht tegelijk bewegen zal de grijper vanzelf over het te pakken voorwerp schuiven." De J1+J2-botsingsrandvoorwaarde (zie hieronder: ALTIJD gelijktijdig bewegen) levert dus toevallig al de gewenste boogbeweging op — geen apart gecoördineerd bewegingsprofiel nodig. **Mechanische randvoorwaarde (2026-09-19, gebruiker):** staat servo 1 (schouder) in rust, dan maakt servo 2 (elleboog) al bij **meer dan ca. 30°** vanuit zíjn rust contact met het controlbord (PCB) — een harde fysieke botsing, geen timingkwestie.
- [x] **Tweede, tegenstrijdige botsingsrandvoorwaarde ontdekt (2026-10-31, hardwaretest).** Beweegt J1 (schouder) alléén naar 180° terwijl J2 (elleboog) nog in rust staat, dan loopt de hand (de servo-behuizing zit onder de vingers) tegen de **ultrasoonsensor** aan vóórdat J2 ook maar beweegt. Zodra J2 meebeweegt komt hij vanzelf los — geen blijvende schade bij de twee testruns die dit per ongeluk deden, maar wel een paar seconden tegen een mechanische blokkade in gecommandeerd zonder dat de software (geen encoder op J1/J2) dat kan zien.
  **Consequentie — de twee randvoorwaarden samen:** "J1 rust + J2 ver van rust" (botst op het controlbord) ÉN "J1 ver van rust + J2 nog in rust" (botst op de ultrasoon) zijn allebei onveilig. De enige veilige weg is dus: **J1 en J2 gelijktijdig bewegen** (zelfde starttijd, zelfde snelheid/aankomsttijd), nooit de ene eerst laten uitlopen en dan de andere pas starten. Bevestigd door de gebruiker (2026-10-31). **De sequentiële volgorde in `tests/test_servo.py` (J1 eerst, wachten, dan J2) is hiermee VEROUDERD/ONVEILIG voor grote hoeken (getest tot 180°; bij het eerdere testen op 90° trad dit kennelijk niet op) en moet aangepast worden naar gelijktijdige aansturing.** Servo 4 (grijper) heeft eigen, andere beperkingen (open/dicht-bereik, stroomlimiet) en zit niet in deze botsingsketen.
- [x] **Armkinematica (J1+J2) CAD-gevalideerd (2026-09-21).** Schouderpositie en schakel-lengtes exact bepaald uit FreeCAD-zijaanzicht-projecties bij rust en volledig gestrekt; hoogte/afstand-formule geïmplementeerd in `lib/gripper/geometry.py` (`arm_positie_cm()`). Zie *Armkinematica*.
- [x] **Derde tussenliggende meting voor de armformule (2026-09-21).** Gevalideerd op J1=12,5%/J2=12,2% duty (≈171°/166° label): voorspeld 163,3mm, gemeten 160mm (~2% verschil). Bevestigt de lineaire label→fysieke-hoek-aanname.
- [x] **`GRIP_OPEN_CM`/`GRIP_MIN_CM`/`TIP_NEAR_CM`/`TIP_FAR_CM` herijkt (2026-10-31):** 8,5/0,5/11,0/15,5cm (waren 8,7/2,0/12,0/15,0cm), gemeten met de arm volledig gestrekt (J1=J2=180°). Zie *Grijpergeometrie en eindpositionering*.
- [ ] **Parallellogram-vingermechanisme geïdentificeerd** (balken 42,0mm, frame 30,84mm); cirkelboog-fit op 3 meetpunten bevestigt dit (r≈3,99cm ≈ ontworpen 4,2cm, zie hierboven) maar is nog niet omgezet in een betrouwbare boogformule voor `tip_pos_cm()` — zou meer meetpunten (vooral rond de dichte kant) of een herleiding uit de bekende mechanismematen vergen. De rechte-lijn-benadering blijft in gebruik, nu met een expliciete waarschuwing dat de fout in het midden-gebied ~17% kan zijn.
- [ ] **Vingerkootjes-tabel inconsistent** (zie *Afmetingen*): "1e vingerkootje: handservo→2e kootje=41mm" en "2e vingerkootje: 1e kootje→2e kootje=32mm" overlappen. Bepaalt `ARM_L3_CM` in `lib/gripper/geometry.py` (nu 125mm als voorlopige som van alle vier de segmenten).
- [ ] Grijsfilter over de LDR-openingen als de cel fysiek verzadigt (100 Ω is erg laag voor CdS). Geen diffusor en geen kleinere opening — die verpesten de richtingsgevoeligheid.
- [x] **Naamgeving stappenmotoren — besloten (gebruiker, 2026-11-12):** niet langer "stepper A"/"stepper B" (die naam stond in code en schema omgekeerd t.o.v. elkaar), voortaan **stepper links** (connector **J4**, GPIO12/13/14, U1) en **stepper rechts** (connector **J5**, GPIO16/17/18, U2). Komt overeen met de al bestaande functionele conventie in `stepper_ramp.py` (`MOTOR_TURN_SIGN`: motor "A"/`MA` = het RECHTER wiel) — `MA` (GPIO16/17/18) = stepper rechts/J5, `MB` (GPIO12/13/14) = stepper links/J4. De variabelenamen `MA`/`MB` in de code zijn (nog) niet hernoemd; dit is vooralsnog een documentatie-/communicatieafspraak.
- [x] **BLOCKER vóór vol 6S-accubedrijf — voeding U5 buiten spec.** **Opgelost (2026-10-31):** vervangen door een 30 V/5 A pin-compatibele versie; dekt nu de volle 25,2 V (vol geladen 6S) met marge.
- [x] **Servo-rail scheiden van de logica-rail — niet nodig bevonden (gebruiker, 2026-11-12).** "De 5V voeding kan nu 5A leveren. De piekstroom zal lager liggen omdat de hoekverdraaiing gelimiteerd is. Ook hangen de meeste modulen op 3.3V, de RP2350 werkt intern op 3,3 en 1,8V. Is hiermee voldoende afgedekt." De U5-vervanging (zie de BLOCKER-regel hierboven, 30V/5A) geeft dus voldoende marge boven de eerder geschatte 3-4,5A piek van drie MG996R's; een gescheiden rail is daarmee niet nodig. Blijft wel de eerste plek om te controleren bij een onverklaarbare Pico-reset tijdens het grijpen.
- [x] **BLOCKER vóór langdurige motortest — bulk-elco bij VM-pin van U1/U2.** **Gecontroleerd (2026-10-31):** 220 µF aanwezig (≥100 µF-eis gehaald). Blijf wel: nooit de motorstekker loskoppelen terwijl VM aan staat (spanningspiek uit motorkabel-inductie, klassieke doodsoorzaak van een TMC2209).
- [x] `webserver` (microdot-websocket, Pico 2 W): sensoruitlezing, directe rijbesturing met deadman, eenmalige hoog-niveau commando's (scan/laser) — gerealiseerd in `tests/test_webserver_rc.py` (2026-11-11), zie de `webserver`-sectie hieronder. Rijden/arm zijn niet-blokkerend; `ldr_scan_isr.scan()` zelf is dat nog wel (bewust aanvaarde, kortstondige bevriezing tijdens een scan).
- [x] **Exacte MicroPython-build vastgelegd (gebruiker, 2026-11-12):** MicroPython v1.29.0 (build 2026-08-24), Raspberry Pi Pico 2 W (RP2350). Zie ook de *Afhankelijkheden*-sectie onderaan dit document.
- [x] **Botsingsrisico bij de 180°-draai in `tests/test_drive.py` gevonden en gefixt (2026-11-06, nog NIET op hardware geverifieerd).** De kar draait om de **wielas**, niet om de ultrasoon vóóraan. Het zwenkwiel zit 150mm áchter de wielas, de ultrasoon maar ~80mm vóór de as (230mm totale lengte − 150mm) — bij een 180°-draai op de plek beschrijft de achterkant dus een veel grotere boog dan de voorkant bij het stoppen gebruikte, en met de breedte van de kar erbij (hoeken steken verder uit) is de marge bij `STOP_DIST_CM` (12,4cm) te klein: de achterkant stoot het voorwerp om. Fix: vóór de 180°-draai rijdt de kar eerst `TERUG_VOOR_DRAAIEN_CM = 15,0cm` achteruit (ruime schatting, nog te verifiëren/bijstellen op hardware); de terugrit na de draai is daardoor ook `afstand_gereden − TERUG_VOOR_DRAAIEN_CM` i.p.v. de volle heenweg, anders schiet de kar 15cm voorbij het startpunt.
- [x] **VL53L1X time-of-flight-sensor toegevoegd en op hardware bevestigd (2026-11-06/08).** Nieuwe driver `lib/VL53L1X/vl53l1x.py` (poort van Pololu's VL53L1X-Arduino-library, zelf op ST's Ultra Lite Driver gebaseerd; registeradressen/init-sequentie rechtstreeks tegen de brontekst gecontroleerd) en `tests/test_TOF.py`. Gedacht doel: zijwaarts gemonteerd, naast de lichtbron-sleuf gericht op een (wit te maken) vlak oppervlak — meet de eigen IR-laserreflectie, dus onafhankelijk van de felheid van de lichtbron zelf (in tegenstelling tot de LDR's), en met een smalle bundel geen last van het vloer-reflectie-probleem dat de ultrasoon bij grotere afstanden heeft (brede conische bundel + lage montage = de bundel raakt de vloer). I2C0 (gedeeld met de OLED, adres 0x29 vs OLED 0x3C — geen conflict, bevestigd met een I2C-scan), interrupt GPIO1→Pico GPIO8 (pin 11, open-drain, externe 10kΩ pull-up naar 3V3). **VIN op 3,3V aangesloten** (niet 5V — zie eerdere toelichting, level-shifting-risico op GPIO1/XSHUT bij sommige bordjes).
  - **[GEMETEN 2026-11-08] Schaalfout gevonden en gecorrigeerd.** Eerste metingen kwamen structureel te kort uit (2m→1,9m); 9 punten tussen 10-250cm gaven een lineaire fit `gemeten = 0,9544 × werkelijk − 0,2mm` (R²=0,9998) — een vrijwel pure schaalfout van ~4,8% (te schoon/lineair over een factor 25 in afstand om een softwarefout te zijn; waarschijnlijk een kalibratie-eigenschap van dit specifieke exemplaar). Gecorrigeerd met `RANGE_SCALE_CORRECTION = 1,04779` in `vl53l1x.py`, toegepast na de bestaande ST-gain-correctie (2011/2048). Na de correctie bevestigd binnen meettolerantie.
  - 33ms timing budget/50ms periode (20Hz) gaf bij 3m regelmatig een fail-status — te verwachten bij een korte timing budget (minder signaalintegratie = minder bereik/betrouwbaarheid). **[TE VERIFIËREN]** of een langere timing budget (bv. 100-140ms) dit oplost; nog niet getest.
  - `tests/test_TOF.py` toont inmiddels een 20-samples-gemiddelde (~1x/s) i.p.v. de ruizende 20Hz-ruwe waarde, en zet de laser aan/uit voor visuele uitlijning tijdens het testen.


---

## Afhankelijkheden

**MicroPython v1.29.0 (build 2026-08-24)** voor **Raspberry Pi Pico 2 W (RP2350 + CYW43439)**. Externe libraries: `ssd1306` (SSD1306 OLED driver), `microdot` (asyncio-webserver met websocket-ondersteuning).
