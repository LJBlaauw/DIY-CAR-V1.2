**meting uitgevoerd d,m.v test TOF.py**
we hebben het karretje steeds 50 mm verplaatst over de hartlijn van een hoek. Hierbij is de voorkant en het hart van de ToF sensor boven de hartlijn van de hoek verplaatst.
Dit simuleerd de situatie alsof we de ToF sensor al verplaatst hebben naar precies het midden van de kar


afstand(mm) hoek (gemeten mm)
            0   10  20  30  40  50 

50          39  42  46  49  53  57
100         115 120 111 112 111 109
150         159 159 163 164 164 165
200         217 217 209 213 207 205 
250         262 263 265 264 261 251
300         317 319 316 314 312 309
350         364 368 371 370 368 355
400         426 425 421 418 415 404
450         480 474 472 468 463 455

---

## Analyse (2026-11-25)

- **De hoek van het vlak is uit één ToF-afstand vrijwel niet te zien.** Tussen 0° en 50° verandert de gemeten afstand maar 1–3 % (300 mm: 317 → 309, 450 mm: 480 → 455), en dat is ook nog in de orde van de ruis. De ToF meet het dichtstbijzijnde stuk binnen zijn kegel. Een scheve bak is dus zo niet te herkennen.
- **De absolute afstand ligt 5–7 % te hoog** (300 → ~317, 450 → ~480). `test_TOF.py` gebruikt het volle 16×16-venster, en dat meette tegen de lichtbak ook ~1–1,5 cm te ver (zie `globale_specificatie_NL.md` → `tests/test_lichtbak_scan.py`, ToF-kalibratie). Het kleine venster `onder` is rond de grijpafstand nauwkeuriger.
- **Onder ~50–100 mm wordt de meting onbetrouwbaar:** op 50 mm wordt 39–57 mm gemeten, en dat loopt op met de hoek. Op 100 mm is de spreiding nog ±5 mm.
- **Gevolg:** scheefstand wordt bepaald met de **randscan** (`randscan()` in `tests/test_lichtbak_scan.py`). Op ~100 mm draait de kar langzaam links en rechts tot de ToF van het voorvlak af valt. Het verschil tussen de twee randhoeken geeft α, het midden geeft de richting naar de fles. Met het draaipunt op de wielas (ToF 36 mm ervoor) liggen de randen bij α = 0 op ±22°, en het verschil is ~0,35° per graad scheefstand.
