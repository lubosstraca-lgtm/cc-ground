# SLAM ground – klasifikácia terénu pre CloudCompare

Plugin pre CloudCompare, ktorý v SLAM mračne nájde body terénu a uloží ich do štandardnej LAS klasifikácie (trieda 2). Z terénu vie vytvoriť model terénu (mesh, DXF s vrstevnicami, LandXML TIN, ASCII grid).

Výsledok používajú aj ostatné pluginy:
- **SLAM normály**: nástroj hrán číta `Classification` = 2.
- **TreeSeg**: terén z klasifikovaného mračna.
- **Ghost filter**: šum 7 / 18 sa pri výpočte terénu vynechá.

## Inštalácia

Z [Releases](../../releases) stiahni `QSLAMGROUND_PLUGIN.dll` pre svoju verziu CloudCompare a skopíruj ho do priečinka `plugins` v CloudCompare:

| CloudCompare | release |
|---|---|
| 2.14.beta (21. 11. 2026, Qt 6) | `plugin-beta` |
| 2.14.alpha (11. 5. 2025, Qt 5) | `plugin-latest` |

V menu *Plugins* pribudne **SLAM ground** s dvoma príkazmi.

## Klasifikácia terénu

Vyber jedno alebo viac mračien a spusti **Klasifikácia terénu**.

**Územie (predvoľby):**

| | bunka | okno | max. schod | tolerancia nad / pod | max. sklon |
|---|---|---|---|---|---|
| Zástavba – exteriér | 0,25 m | 6 m | 0,30 m | 0,08 / 0,20 m | 40° |
| Interiér budovy | 0,25 m | 6 m | 0,25 m | 0,06 / 0,15 m | 40° |
| Les / vegetácia | 0,25 m | 4 m | 0,50 m | 0,15 / 0,30 m | 55° |

Zmena ktoréhokoľvek parametra prepne územie na *Vlastné*.

**Vstupy:**
- **Normály** (ak ich mračno má, napr. z pluginu SLAM normály): body strmých plôch (steny, čelá obrubníkov a schodov) nikdy nie sú terén. Bez normál sa päta steny do výšky tolerancie od terénu nedá odlíšiť.
- **Trajektória skenera** (mračno polôh): plochy, po ktorých sa chodilo, sú vždy terén. Patria sem aj malé terasy a schody medzi opornými múrmi a filter ich nikdy neodstráni ako objekt.
- **Šum:** body tried 7 a 18 v poli `Classification` (napr. z Ghost filtra) nevstupujú do výpočtu a ich trieda sa nemení. Triedy sa dajú zmeniť.
- **Terén z iného mračna** (napr. letecký lidar, pole `Classification` = 2):
  - predvolene len **doplní** miesta, kde SLAM terén nevidí, s plynulým prechodom,
  - voliteľne terén zo SLAM **nahradí**,
  - výškový posun medzi mračnami sa odhadne z miest, kde obe vidia terén, a voliteľne sa odstráni (posun nad 0,3 m vypíše varovanie).

**Výstup do mračna (kontrakt pre ostatné pluginy):**

| pole | obsah |
|---|---|
| `Classification` | terén → **2**; bod, ktorý mal 2 a už nie je terén → **1**; triedy **6 a vyššie** (budovy, šum, voda, …) a vynechané body sa **nemenia**; ak pole chýba, vytvorí sa (ostatné body 1) |
| `HeightAboveGround` | výška nad modelom terénu (m), rovnaké pole ako v TreeSeg |
| `SN Ground` | voliteľne 0/1 pre staršie verzie SLAM normál |

Do metadát mračna sa zapíše verzia, dátum, územie a parametre (`SlamGround.*`). Metadáta sa uložia do BIN súboru, ale nie do LAS.

Klasifikované mračno sa dá rovno uložiť (LAS / LAZ – `Classification` ako trieda bodu, BIN, …).

## Model terénu (DTM)

Pri klasifikácii aj samostatne príkazom **Model terénu z klasifikácie**. Ten vezme body s danou hodnotou poľa (predvolene `Classification` = 2), napríklad po ručných úpravách alebo z leteckého lidaru.

- **Mesh v CloudCompare:** trojuholníková sieť s poľom `Height`, ako podobjekt mračna.
- **DXF (R12):**
  - vrstevnice `VRSTEVNICE` / `VRSTEVNICE_HLAVNE` (interval a hlavná každá n-tá),
  - body s kótou `TEREN_BODY` / `TEREN_KOTY` v pravidelnej sieti,
  - voliteľne TIN ako `3DFACE` vo vrstve `TEREN_TIN`.
- **LandXML 1.2:** TIN povrch (body *severník východník výška*), import ako terénny model napr. do OpenSite Designer.
- **ASCII grid** (`.asc`, bez dát = −9999).

Model sa vzorkuje v sieti s daným krokom na **okrúhlych súradniciach** (v globálnom systéme mračna, teda s global shiftom). Vynechajú sa miesta ďalej ako *Max. od nameraného* od nameraného terénu. Pod autami, budovami a hustým krovím je model len dopočítaný, takže sa tam neexportuje.

## Príkazový riadok

```
CloudCompare -SILENT -O mracno.las -SLAM_GROUND -PRESET EXTERIOR -DTM C:\vystup\dtm -DTM_FORMATS dxf,xml -C_EXPORT_FMT LAS -SAVE_CLOUDS
```

| prepínač | význam |
|---|---|
| `-PRESET EXTERIOR\|INTERIOR\|FOREST` | územie |
| `-CELL`, `-WINDOW`, `-MAX_STEP`, `-MAX_DROP`, `-TOLERANCE`, `-BELOW`, `-MAX_SLOPE`, `-MIN_LEVEL_AREA`, `-COARSE_WINDOW` | parametre (m, °, m²) |
| `-NO_NORMALS`, `-NO_REFINE` | bez normál, bez spresnenia |
| `-KEEP_NOISE`, `-NOISE_CLASSES 7,18` | šum |
| `-NO_HAG`, `-SN_GROUND` | polia |
| `-DTM base`, `-DTM_FORMATS dxf,xml,asc`, `-DTM_STEP`, `-DTM_MAX_DIST`, `-CONTOURS`, `-SPOT_SPACING` | model terénu |

## Ako to funguje

1. **Najnižší povrch:**
   - v mriežke (predvolene 0,25 m) sa berie druhý najnižší bod bunky, takže jeden bod šumu pod terénom nevadí,
   - bunky s menej ako 3 bodmi sa vynechajú,
   - strmé body (podľa normály) a vynechané triedy sa nepočítajú.
2. **Úrovne:**
   - súvislé plochy bez schodu nad *Max. schod* (oporný múr, okraj terasy alebo strechy auta ich oddelí, svah ani rampa nie),
   - plocha sa ponechá, ak je najväčšia, väčšia ako *Min. plocha úrovne*, alebo sa po nej chodilo so skenerom,
   - vyvýšené plochy áut, stánkov a soklov vypadnú.
3. **Robustný filter oknom:**
   - cez okno sa preloží lokálna kvadratická plocha, aby terén mohol byť sklonený a zakrivený,
   - bunka vyššia ako 20. percentil reziduí + *Max. schod* je objekt,
   - bunka nižšia o viac ako *Max. pokles* je šum,
   - bunky pod trajektóriou sa ako objekt nikdy neodstránia,
   - voliteľne sa najprv pustí hrubý filter s veľkým oknom.
4. **Doplnenie medzier:** medzery sa vyplnia hladkou membránou (nie schodmi od najbližšej bunky) a model sa vyhladí len v rámci úrovne, takže hrana oporného múru ostane ostrá.
5. **Spresnenie:** model sa v dvoch krokoch posunie z najnižších bodov na priemer bodov terénu v bunke. Horná hranica pásma je pri poslednom kroku 5 cm, aby tráva a lístie nezdvihli model. Svahy, obrubníky aj drsný terén sa tak modelujú v rámci šumu skenera.
6. **Externý terén:** doplní miesta bez SLAM terénu (alebo ich nahradí).
7. **Klasifikácia:**
   - terén sú body v pásme −*pod* … +*nad* okolo modelu, ktoré nie sú strmé ani vynechané,
   - pri hrane dvoch úrovní sa bod testuje aj voči susednej úrovni (horný okraj terasy pri opornom múre).

### Porovnanie

Syntetické scény so známym terénom (`test/scenes.h`). Model terénu: RMSE / 99. percentil chyby v bodoch terénu, s normálami:

| scéna | tento plugin | SLAM normály (GroundCore) | TreeSeg |
|---|---|---|---|
| budova na svahu, auto, lavička, šum pod terénom | 1 / 2 mm | 17 / 30 mm | – |
| terasy, oporný múr 1,6 m, malá terasa so schodmi | 1 / 2 mm | 9 / 11 mm | – |
| násyp 1:1,5, cesta s obrubníkmi, priekopa | 13 / 68 mm, terén 99,4 % bodov | 49 / 135 mm, 85,9 % | – |
| interiér, nábytok, zrkadlový ghost pod podlahou | 1 / 2 mm | 10 / 11 mm | – |
| les: svah, roklina, kry do 10 m, kmene, ležiace kmene | 3 / 10 mm, terén 100 % | 34 / 99 mm | 182 / 830 mm (bez šumu) |

TreeSeg je nastavený na les, preto je porovnaný len tam (bez bodov šumu pod terénom, ktoré jeho model terénu stiahnu nadol). V žiadnej scéne s normálami sa objekt vyšší ako tolerancia nezaradil ako terén. Testy bežia v CI (`test/run_scenes.cpp`, `test/run_export.cpp`).

## Build

GitHub Actions (`.github/workflows/build-windows.yml`):
1. otestuje jadro bez CloudCompare (Linux),
2. preloží plugin proti CloudCompare 2.14.alpha (`cc2fc1a6`, Qt 5.15.2) a 2.14.beta (`99d4ad28`, Qt 6.8.3),
3. vydá releasy `plugin-latest` a `plugin-beta`.

Jadro (`qSlamGround/core`) je čisté C++17 bez CloudCompare a Qt:

```
g++ -O2 -std=c++17 -pthread -IqSlamGround/core test/run_scenes.cpp qSlamGround/core/GroundCore.cpp -o run_scenes && ./run_scenes
```
