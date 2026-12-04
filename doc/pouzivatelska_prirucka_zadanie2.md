# Zadanie 2 – používateľská príručka (supervízne riadenie)

Táto príručka popisuje, ako pomocou aplikácie **Kobuki HMI – Supervisory control** naplánovať a dozorovať misiu mobilného robota Kobuki s LiDAR-om a kamerou. Robot jazdí po misii autonómne: operátor na známej mape zadá prejazdové a operačné body, spustí misiu a sleduje jej priebeh. Počas misie robot v obraze kamery hľadá loptu a keď ju nájde, vyznačí ju na mape. Každá misia sa automaticky nahráva a dá sa neskôr prehrať.


## Obsah

1. [Štart](#1-štart)
2. [Čo aplikácia robí](#2-čo-aplikácia-robí)
3. [Prehľad obrazoviek](#3-prehľad-obrazoviek)
4. [Výber mapy](#4-výber-mapy)
5. [Operátorská obrazovka](#5-operátorská-obrazovka)
6. [Pripojenie k robotu a lokalizácia](#6-pripojenie-k-robotu-a-lokalizácia)
7. [Plánovanie misie](#7-plánovanie-misie)
8. [Vykonávanie misie](#8-vykonávanie-misie)
9. [Vyhľadávanie objektu (lopty)](#9-vyhľadávanie-objektu-lopty)
10. [Bezpečnosť: STOP, nárazník, automatické zastavenie](#10-bezpečnosť-stop-nárazník-automatické-zastavenie)
11. [Alarmy a hlásenia](#11-alarmy-a-hlásenia)
12. [Záznam a prehrávanie misie](#12-záznam-a-prehrávanie-misie)
13. [Farebné režimy a veľkosť okna](#13-farebné-režimy-a-veľkosť-okna)
14. [Súbory, ktoré aplikácia vytvára](#14-súbory-ktoré-aplikácia-vytvára)
15. [Riešenie problémov](#15-riešenie-problémov)


## 1. Štart

1. Zapnite robot a overte, že je s počítačom v rovnakej sieti.
2. Spustite aplikáciu `demoRMR.exe`.
3. Na úvodnej obrazovke **NO MAP LOADED** vyberte mapu prostredia: tlačidlom **📁 SELECT MAP…** alebo jedným z tlačidiel pod nadpisom **Bundled maps** (`simulator` = svet simulátora, `mapa` = mapa laboratória).
4. V pravej časti horného panela je oranžové pole **ROBOT NOT CONNECTED**. Zadajte IP adresu robota (pre simulátor `127.0.0.1`) a stlačte **Connect**.
5. Počkajte, kým sa pole zmení na zelený text **Connected [IP]** a na mape sa objaví robot s bodmi LiDAR-u. Ak robot stojí na mape inde, než v skutočnosti je, použite nástroj **Set pose** (pozri [6.2](#62-lokalizácia-a-nástroj-set-pose)).
6. Naplánujte trasu nástrojmi v hornom paneli (**Transit**, **Operation 1**, **Operation 2**) kliknutím do mapy (pozri [kapitolu 7](#7-plánovanie-misie)).
7. Stlačte **▶ Start mission** v karte **MISSION** v ľavom stĺpci. Robot prejde všetky body a počas jazdy hľadá loptu.
8. V núdzi stlačte veľké červené tlačidlo **STOP** (alebo klávesu **medzerník** či **Esc**). Jazdu znova povolíte tlačidlom **RELEASE STOP** a misiu obnovíte tlačidlom **▶ Resume**.
9. Po skončení misie sa zobrazí výsledok (konfety pri nájdenej lopte, obrazovka **MISSION FAILED**, ak sa lopta nenašla). Záznam misie si pozriete tlačidlom **RECORDINGS**.
10. Prácu ukončíte zatvorením okna. Robot pritom zastaví.


## 2. Čo aplikácia robí

Aplikácia je rozhranie medzi operátorom a autonómne jazdiacim robotom. Spracúva tieto zdroje dát:

| Zdroj | Na čo slúži |
| --- | --- |
| **Súbor s mapou** | známa mapa prostredia (steny), na ktorej sa plánuje misia |
| **Robot Kobuki** (odometria, batéria, nárazník) | poloha a rýchlosť robota, stav batérie, prijímanie príkazov rýchlosti |
| **LiDAR** (360° diaľkomer) | lokalizácia v mape, detekcia prekážok na trase, zobrazenie okolia |
| **Lokalizačný systém AMCL** | odhad polohy robota v mape |
| **Kamera robota** | živý obraz, vyhľadávanie lopty, fotografia nájdenej lopty |

Hlavné funkcie:

- **editor misie**: zadávanie prejazdových bodov a dvoch typov operačných bodov na mape, ich presúvanie, mazanie a zmena typu,
- **kontrola trasy**: body v stene alebo príliš blízko steny sa nedajú vložiť, úsek trasy cez stenu sa vyznačí a misia sa nedá spustiť,
- **autonómne vykonanie misie** so zastavením pred prekážkou na trase a s automatickým pokračovaním, keď je cesta voľná,
- **operačné úlohy**: v bode **Operation 1** sa robot otočí o 360° a zobrazí obrázok, v bode **Operation 2** čaká na potvrdenie operátora,
- **vyhľadávanie lopty** v obraze kamery, jej vykreslenie na mape a automatické uloženie fotografie,
- **alarmy**: bezpečnostný STOP, strata spojenia, prekážka na trase, stav batérie, robot mimo mapy misie, robot mimo trasy,
- **automatický záznam** každej misie a jeho **prehrávanie** s mapou, robotom, LiDAR-om a kamerou,
- **dva farebné režimy** (modrý a ružový).


## 3. Prehľad obrazoviek

Aplikácia má jedno okno s tromi obrazovkami. V každom okamihu je viditeľná iba jedna z nich.

| Obrazovka | Účel |
| --- | --- |
| **Výber mapy** | načítanie mapy prostredia (zobrazí sa po spustení) |
| **Operátorská obrazovka** | pripojenie k robotu, plánovanie a vykonávanie misie, alarmy |
| **Záznamy** (Recordings) | výber a prehrávanie nahratých misií |

Prechody medzi obrazovkami:

```
              výber mapy                         RECORDINGS
 Výber mapy ─────────────►  Operátorská   ─────────────────►  Záznamy
     ▲                       obrazovka    ◄─────────────────
     │                          │              ← Back
     └──── Change map ──────────┘
       (iba pred pripojením)
```

- Mapu je možné zmeniť iba **pred pripojením** k robotu, pretože pri pripojení sa mapa odovzdá lokalizačnému systému. Po pripojení tlačidlo **Change map** zmizne.
- Do záznamov sa nedá prejsť počas misie ani počas pohybu robota.
- Zatvorenie okna zastaví robot a ukončí aplikáciu. Ak práve beží misia, aplikácia sa najprv opýta *„A mission is running. Stop the robot and quit?“*.


## 4. Výber mapy

<img src="assets/manual2/okno_vyber_mapy.png" alt="Obrazovka výberu mapy" width="640">

| Č. | Prvok | Popis |
| --- | --- | --- |
| 1 | **NO MAP LOADED** | informácia, že ešte nie je načítaná žiadna mapa |
| 2 | **📁 SELECT MAP…** | otvorí dialóg na výber súboru s mapou (`*.txt`), štandardne v priečinku `maps/` |
| 3 | **Bundled maps** | tlačidlá pre mapy z priečinka `maps/` vedľa aplikácie, jedno kliknutie mapu načíta |
| 4 | **PINK / BLUE** | prepne farebný režim (pozri [kapitolu 13](#13-farebné-režimy-a-veľkosť-okna)) |

- Mapa je mriežka obsadenosti.
- Ak súbor nie je platná mapa, pod tlačidlami sa zobrazí červené hlásenie *„Cannot use this file as a map: …“* s dôvodom.
- Po načítaní sa otvorí operátorská obrazovka a okno sa prispôsobí tvaru mapy.
- Pri opätovnom načítaní **tej istej** mapy zostanú naplánované body zachované. Pri načítaní inej mapy sa body vymažú.


## 5. Operátorská obrazovka

Operátorská obrazovka má tri časti: **horný panel**, **ľavý stĺpec** a **veľký pohľad** (mapa alebo kamera).

<img src="assets/manual2/okno_operator.png" alt="Operátorská obrazovka počas plánovania" width="640">

| Č. | Prvok | Popis |
| --- | --- | --- |
| 1 | **POINTS** | nástroje na tvorbu trasy: **Transit**, **Operation 1**, **Operation 2**, **Move**, **Remove** (pozri [kapitolu 7](#7-plánovanie-misie)) |
| 2 | **ROBOT** | nástroj **Set pose** na zadanie polohy robota lokalizácii (pozri [6.2](#62-lokalizácia-a-nástroj-set-pose)) |
| 3 | **ROUTE FILE** | **Save**, **Load**, **Clear** – uloženie, načítanie a vymazanie trasy |
| 4 | **Stav pripojenia** | pole s IP adresou a tlačidlom **Connect**, po pripojení iba krátky stav |
| 5 | **Batéria** | symbol batérie s percentami (pozri [5.3](#53-indikátor-batérie)) |
| 6 | **Malý pohľad** | obraz z kamery (alebo mapa, ak sú pohľady prehodené) |
| 7 | **📷 Camera view / 🗺 Map view** | prehodí veľký a malý pohľad |
| 8 | **PINK / BLUE** | prepne farebný režim |
| 9 | **RECORDINGS** | otvorí obrazovku záznamov (pozri [kapitolu 12](#12-záznam-a-prehrávanie-misie)) |
| 10 | **Karta MISSION** | stav misie, priebeh, stav hľadania lopty, tlačidlá misie (pozri [kapitolu 8](#8-vykonávanie-misie)) |
| 11 | **STOP** | bezpečnostné zastavenie robota (pozri [kapitolu 10](#10-bezpečnosť-stop-nárazník-automatické-zastavenie)) |
| 12 | **Mapa** | mapa prostredia s robotom, trasou, LiDAR-om a nájdenou loptou |

Skupiny **POINTS**, **ROBOT**, **ROUTE FILE** a karta **MISSION** sa zobrazia až **po pripojení** k robotu. Pred pripojením je v ľavom stĺpci namiesto karty misie tlačidlo **Change map**:

<img src="assets/manual2/okno_operator_nepripojene.png" alt="Operátorská obrazovka pred pripojením" width="640">


### 5.1 Mapa

| Prvok na mape | Vzhľad |
| --- | --- |
| **Stena** | tmavé bunky |
| **Zakázaná zóna** | svetlo zafarbený pás okolo stien vo farbe režimu (modrý alebo ružový): sem sa nedá vložiť bod, pretože robot by sa nezmestil |
| **Mriežka** | čiary s krokom 1 m |
| **Robot** | kruh vo veľkosti robota s čiarou v smere jazdy |
| **Body LiDAR-u** | zelené bodky (v oboch farebných režimoch) |
| **Prejdená dráha** | sivá bodkovaná čiara za robotom (kreslí sa iba pri lokalizovanom robote) |
| **Trasa** | plné čiary vo farbe režimu od robota cez všetky body misie |
| **Kolízia trasy** | červený prerušovaný úsek s blikajúcim červeným krúžkom „!“ |
| **Neznáma prekážka** | blikajúci výstražný trojuholník pri prekážke, ktorá nie je v mape (iba mimo misie, do 1,5 m od robota) |
| **Nájdená lopta** | plný červený kruh v skutočnej veľkosti lopty |

### 5.2 Prehodenie pohľadov

Tlačidlo **📷 Camera view** zobrazí obraz z kamery vo veľkom pohľade a mapu presunie do malého pohľadu v ľavom stĺpci. Text tlačidla sa zmení na **🗺 Map view**, ktorým sa pohľady vrátia späť. Alarmy, hlásenia a výsledok misie sa vždy zobrazujú nad veľkým pohľadom.

<img src="assets/manual2/okno_operator_kamera.png" alt="Operátorská obrazovka s kamerou vo veľkom pohľade" width="640">

- Kým z kamery neprišiel žiadny obraz, pohľad zobrazuje *„No camera signal“*.
- Keď detektor vidí loptu, v obraze kamery je okolo nej červená elipsa s nápisom **BALL**.

### 5.3 Indikátor batérie

Indikátor je v pravom hornom rohu. Zobrazuje stav batérie robota v percentách.

| Farba | Význam |
| --- | --- |
| zelená | viac ako 25 % |
| oranžová | 25 % a menej – zobrazí sa aj varovanie *„Battery low“* |
| červená | 10 % a menej – zobrazí sa aj alarm *„Battery critical“* |
| sivá, text `--` | stav batérie nie je známy (robot nie je pripojený alebo stav batérie neposiela, napr. simulátor) |

Ak sa robot nabíja, za percentami je symbol **⚡**.


## 6. Pripojenie k robotu a lokalizácia

### 6.1 Pripojenie

Pole pripojenia je v hornom paneli vľavo od batérie.

| Stav poľa | Význam |
| --- | --- |
| **ROBOT NOT CONNECTED** (veľké oranžové pole s IP adresou a tlačidlom **Connect**) | aplikácia nie je pripojená |
| **Connecting to [IP]…** (oranžové) | čaká sa na prvé dáta z robota |
| **Connected [IP]** (zelený text) | spojenie je v poriadku |
| **CONNECTION LOST** (veľké oranžové pole) | z robota viac ako 1 s neprišli dáta |

- Zadajte IP adresu v tvare `a.b.c.d` (napr. `192.168.1.14`, pre simulátor na tom istom počítači `127.0.0.1`) a stlačte **Connect**. Neplatná adresa sa odmietne hlásením *„"…" is not a valid IP address.“*
- Aplikácia si naposledy použitú IP adresu zapamätá.
- Spojenie trvá až do zatvorenia aplikácie, tlačidlo na odpojenie nie je. Na pripojenie k inému robotu alebo na zmenu mapy reštartujte aplikáciu.

### 6.2 Lokalizácia a nástroj Set pose

Poloha robota na mape pochádza z lokalizačného systému AMCL, ktorý sa medzi jeho odhadmi dopĺňa odometriou. Aplikácia priebežne porovnáva body LiDAR-u s mapou:

- robot je **lokalizovaný**, keď aspoň 85 % bodov LiDAR-u leží na stenách mapy (približne 1,5 s v kuse),
- lokalizácia sa považuje za **stratenú**, keď podiel klesne pod 70 % (približne 3 s v kuse); zobrazí sa varovanie *„Robot out of mission map – LiDAR matches the map only by N %. …“*.

Na nasledujúcej snímke je robot hneď po pripojení umiestnený na mape nesprávne: zelené body LiDAR-u nesedia so stenami mapy a nad mapou svieti varovanie.

<img src="assets/manual2/robot_mimo_mapy.png" alt="Robot nie je lokalizovaný v mape" width="640">

Misiu je možné spustiť alebo obnoviť iba pri lokalizovanom robote. Ak sa robot po pripojení nelokalizuje sám (zelené body LiDAR-u nesedia so stenami mapy), zadajte jeho polohu ručne:

1. V skupine **ROBOT** stlačte **Set pose**.
2. Stlačte tlačidlo myši na mieste, kde robot v skutočnosti stojí.
3. So stlačeným tlačidlom ťahajte v smere, ktorým je robot natočený, a tlačidlo pustite. Počas ťahania sa kreslí kruh robota a čiara smeru.
4. Zobrazí sa hlásenie *„Pose sent to AMCL.“* a nástroj sa sám vypne.

- Ak myš len kliknete bez ťahania, smer robota bude doprava (v smere osi x mapy).
- Polohu nie je možné zadať do steny ani tesne k nej (*„The robot cannot stand there: …“*) a pred pripojením (*„Connect to the robot first, then set its pose.“*).
- **Set pose** je dostupný aj počas misie, ak sa robot cestou stratí.


## 7. Plánovanie misie

Misia je postupnosť **1 až n** bodov. Robot ide od svojej aktuálnej polohy postupne cez všetky body v poradí, v akom sú očíslované.

### 7.1 Typy bodov

| Tlačidlo | Symbol na mape | Čo robot v bode urobí |
| --- | --- | --- |
| **Transit** | prázdny krúžok s číslom | prejde ním bez zastavenia (prejazdový bod) |
| **Operation 1** | plný krúžok s bielym číslom | zastaví, **otočí sa o 360°** a v strede mapy zobrazí obrázok; potom pokračuje |
| **Operation 2** | plný štvorček s bielym číslom | zastaví a **čaká**, kým operátor stlačí **▶ Continue** |

Ikony na tlačidlách nástrojov vyzerajú rovnako ako symboly bodov na mape. Posledný bod misie je vždy cieľom, v ktorom robot zastaví.

### 7.2 Práca s nástrojmi

Nástroj zapnete kliknutím na jeho tlačidlo (tlačidlo zostane zvýraznené). Opätovným kliknutím na zapnutý nástroj ho vypnete. Naraz je zapnutý najviac jeden nástroj.

**Pridanie bodu (Transit, Operation 1, Operation 2)**

- Kliknite do mapy. Bod sa pridá **na koniec** trasy.
- Ak kliknete priamo **na existujúci úsek trasy**, bod sa **vloží do tohto úseku** medzi dva susedné body a ďalšie body sa prečíslujú.
- Pod kurzorom sa kreslí kruh vo veľkosti robota: **zelený**, ak sa tam robot zmestí, **červený**, ak by bod bol odmietnutý.

**Zmena typu bodu**

- S nástrojom **Operation 1** alebo **Operation 2** kliknite na existujúci bod iného typu. Bod zmení typ (pred kliknutím ho zvýrazní zelený krúžok). Zobrazí sa napr. *„Point 3 changed from Transit to Operation 1.“*

**Presun bodu (Move)**

- Stlačte myš na bode a ťahajte ho na nové miesto. Počas ťahania prerušovaný kruh ukazuje, či je nové miesto bezpečné (zelený) alebo nie (červený).

**Odstránenie bodu (Remove)**

- Kliknite na bod. Ostatné body sa prečíslujú.

### 7.3 Kontrola bodov a trasy

Bod sa **odmietne**, ak je:

- mimo mapy (*„outside the map“*),
- v stene (*„the cell is occupied by a wall“*),
- bližšie ako **23 cm** od steny, t. j. v zakázanej zóne (*„too close to a wall (N cm free, the robot needs 23 cm)“*).

Odmietnuté miesto sa na chvíľu označí červeným **✕** a zobrazí sa červené hlásenie s dôvodom.

Každý úsek trasy (od robota k bodu 1, z bodu 1 k bodu 2, …) sa kontroluje na kolíziu so stenami. Úsek, ktorý ide cez stenu alebo príliš blízko nej:

- sa nakreslí **červenou prerušovanou** čiarou s blikajúcim červeným **„!“** v mieste kolízie,
- vyvolá alarm *„Route blocked at point N – move or remove it“*,
- **zablokuje** spustenie misie aj pridávanie ďalších bodov, kým bod nepresuniete alebo neodstránite.

Úsek od robota k prvému bodu sa kontroluje iba pri lokalizovanom robote.

<img src="assets/manual2/trasa_kolizia.png" alt="Trasa s kolíziou" width="640">

### 7.4 Uloženie, načítanie a vymazanie trasy

| Tlačidlo | Funkcia |
| --- | --- |
| **Save** | uloží trasu do súboru `*.json` (štandardne `missions/mission.json`); súradnice sú v milimetroch v súradniciach mapy a súbor obsahuje aj názov mapy |
| **Load** | načíta trasu zo súboru; ak bola trasa vytvorená pre inú mapu, zobrazí sa upozornenie *„Warning: it was made for map …“*, a ak niektorý úsek koliduje, upozorní na to |
| **Clear** | po potvrdení (*„Remove all N points?“*) vymaže všetky body |

Počas bežiacej misie sa trasa nedá upravovať: nástroje bodov a tlačidlá **Save**, **Load** a **Clear** sú neaktívne.


## 8. Vykonávanie misie

### 8.1 Karta MISSION

<img src="assets/manual2/karta_misie.png" alt="Karta MISSION počas misie" width="220">

| Prvok | Popis |
| --- | --- |
| **Stav** | pred misiou počet naplánovaných bodov (*„N points planned“*), počas misie aktuálny stav a pod ním zostávajúca dĺžka trasy a rýchlosť (*„Remaining 3.2 m • 250 mm/s“*) |
| **Priebeh** | pruh s textom *„point i / n“* – ku ktorému bodu robot práve ide |
| **Lopta** | *„Ball: not found“*, počas misie *„Searching for the ball…“*, po nájdení zelené *„BALL FOUND“* so súradnicami |
| **Tlačidlo misie** | jedno tlačidlo, ktorého text hovorí, čo urobí (pozri nižšie) |
| **■ Abort** | ukončí misiu, robot zastaví; aktívne iba počas misie |

Tlačidlo misie mení svoju funkciu podľa stavu:

| Text tlačidla | Kedy sa zobrazí | Čo urobí |
| --- | --- | --- |
| **▶ Start mission** | misia nebeží | spustí misiu |
| **❚❚ Pause** | robot ide po trase | pozastaví misiu, robot zastaví |
| **▶ Resume** | misia je pozastavená | pokračuje v misii |
| **▶ Continue** | robot čaká v bode **Operation 2** | robot pokračuje k ďalšiemu bodu |

### 8.2 Spustenie misie

Misia sa spustí iba vtedy, ak:

- trasa obsahuje aspoň jeden bod,
- robot je pripojený a prichádzajú z neho dáta,
- nie je aktívny bezpečnostný STOP,
- robot je lokalizovaný,
- žiadny úsek trasy nekoliduje so stenou.

Ak niektorá podmienka nie je splnená, zobrazí sa červené hlásenie *„Mission not started: …“* s dôvodom. Pri spustení sa vymaže prejdená dráha z predchádzajúcej misie a automaticky sa začne nahrávanie (pozri [kapitolu 12](#12-záznam-a-prehrávanie-misie)).

### 8.3 Priebeh misie

- Aktuálny cieľový bod má na mape navyše krúžok okolo seba. Už prejdené body a úseky sú vyblednuté.
- Robot sa k bodu najprv natočí na mieste, potom ide k nemu. Jazdí najviac **30 cm/s**, rozbieha sa plynulo a pred bodom spomalí.
- Prejazdovým bodom robot prejde, keď je od neho bližšie ako 15 cm. V operačných bodoch a v poslednom bode zastaví s presnosťou približne 9 cm.
- Ak sa robot počas jazdy vzdiali od plánovanej trasy o viac ako 60 cm, zobrazí sa varovanie *„Robot is N m off the planned route“*.

### 8.4 Operačné body

**Operation 1 – otočenie**

1. Robot v bode zastaví.
2. Otáča sa na mieste o celých 360° (proti smeru hodinových ručičiek).
3. Počas otáčania sa v strede mapy zobrazí obrázok v ráme vo farbe režimu, ktorý zakrýva polovicu mapy. Mapa pod ním zostáva viditeľná.
4. Po dokončení otočky obrázok zmizne a robot pokračuje k ďalšiemu bodu.

<img src="assets/manual2/operacia_otocenie.png" alt="Operácia v bode Operation 1" width="640">

**Operation 2 – čakanie na operátora**

1. Robot v bode zastaví.
2. Zobrazí sa hlásenie *„Robot waits at point N – press ▶ Continue to drive on.“* a tlačidlo misie sa zmení na **▶ Continue**.
3. Po stlačení **▶ Continue** robot pokračuje k ďalšiemu bodu.

<img src="assets/manual2/operacia_cakanie.png" alt="Robot čaká v bode Operation 2" width="640">

### 8.5 Prekážka na trase

Robot počas misie sleduje LiDAR-om pás pred sebou (široký ako robot).

- Ak je prekážka bližšie ako 1 m, robot **spomalí**.
- Ak je prekážka bližšie ako **45 cm** a nachádza sa pred cieľovým bodom, robot **zastaví** a stav misie sa zmení na *„Obstacle on route - waiting“*. Zobrazí sa červený alarm *„Obstacle on the route – robot stopped, it continues when the way is free“*.
- Keď je cesta **1,5 s** voľná, robot sám pokračuje.
- Otáčanie na mieste je dovolené vždy, takže robot otočený k stene sa môže natočiť späť k cieľu.

Ak prekážka nezmizne (napr. trvalo zatarasená chodba), misiu prerušte tlačidlom **■ Abort**, upravte trasu a misiu spustite znova.

### 8.6 Pozastavenie a automatické pozastavenie

- **❚❚ Pause** zastaví robot a misia čaká. Pokračujete tlačidlom **▶ Resume**.
- Misia sa **pozastaví automaticky**, ak sa stratí spojenie, ak sa aktivuje bezpečnostný STOP alebo ak sa robot prestane lokalizovať. Zobrazí sa hlásenie *„Mission paused: …“* s dôvodom.
- **▶ Resume** funguje iba vtedy, keď je príčina odstránená. Inak sa zobrazí *„Cannot resume: …“* (napr. *„release the safety stop first“* alebo *„the robot is not localized – use Set pose“*).

### 8.7 Ukončenie misie a výsledok

Misia sa končí:

- **dokončením** – robot prešiel všetky body; zobrazí sa *„Mission completed.“*. Body dokončenej misie sa z mapy vymažú,
- **prerušením** – tlačidlom **■ Abort**; zobrazí sa *„Mission aborted: stopped by the operator“*. Body zostanú na mape, takže misiu môžete upraviť a spustiť znova.

**Misia je úspešná, ak sa počas nej našla lopta.** Výsledok sa zobrazí cez celý veľký pohľad na 6 s (kliknutím ho zavriete skôr):

| Výsledok | Zobrazenie |
| --- | --- |
| **úspech** | padajúce konfety a zelený rámik **MISSION SUCCESSFUL** so súradnicami lopty |
| **neúspech** | stmavená obrazovka s veľkým červeným nápisom **MISSION FAILED** a dôvodom (napr. *„All points visited, the ball was not found.“*) |

<img src="assets/manual2/vysledok_uspech.png" alt="Úspešná misia" width="640">

<img src="assets/manual2/vysledok_neuspech.png" alt="Neúspešná misia" width="640">

Po skončení misie sa uloží záznam (*„Recording saved: [názov]“*) a stav lopty v karte misie zostane zobrazený až do ďalšej misie.


## 9. Vyhľadávanie objektu (lopty)

Počas misie aplikácia v obraze kamery automaticky hľadá loptu (v laboratóriu červenú, v simulátore zelenú).

- **Rámček v obraze kamery**: keď detektor vidí loptu, v obraze kamery je okolo nej červená elipsa s nápisom **BALL**. Rámček sa zobrazuje kedykoľvek, aj mimo misie.
- **Potvrdenie nálezu**: loptu na mapu aplikácia umiestni iba **počas misie** a iba pri **lokalizovanom** robote. Lopta sa považuje za nájdenú po troch po sebe idúcich zhodných pozorovaniach. Lopta ďalej ako 4 m alebo mimo mapy sa ignoruje.
- **Poloha lopty**: smer sa určí z polohy lopty v obraze, vzdialenosť z LiDAR-u (alebo z veľkosti lopty v obraze, ak je lopta pod rovinou LiDAR-u). Ďalšie pozorovania polohu spresňujú.

Po nájdení lopty:

1. na mape sa lopta nakreslí ako **plný červený kruh**,
2. v karte misie sa zobrazí zelené **BALL FOUND** so súradnicami `x` a `y` v metroch,
3. do priečinka `photos/` sa uloží fotografia z kamery s vyznačenou loptou, súradnicami a časom; zobrazí sa *„Ball found – shown on the map, photo saved: photos/ball_….jpg“*,
4. misia pokračuje ďalej po trase, a na jej konci sa vyhodnotí ako úspešná.

<img src="assets/manual2/lopta_najdena.png" alt="Nájdená lopta na mape a v karte misie" width="640">


## 10. Bezpečnosť: STOP, nárazník, automatické zastavenie

### 10.1 Tlačidlo STOP

Tlačidlo **STOP** je vždy v ľavom dolnom rohu operátorskej obrazovky.

- **STOP** (červené) alebo klávesa **medzerník** / **Esc** okamžite zastaví robot. Bežiaca misia sa pozastaví.
- Tlačidlo sa zmení na biele s červeným okrajom a textom **RELEASE STOP**. Nad mapou svieti červený alarm *„SAFETY STOP: [dôvod] – press RELEASE STOP when safe“*.

<img src="assets/manual2/stop_aktivny.png" alt="Aktívny bezpečnostný STOP" width="640">

- Stlačením **RELEASE STOP** jazdu znova povolíte. Pred uvoľnením sa uistite, že okolie robota je voľné. Ak bola misia pozastavená, pokračujte tlačidlom **▶ Resume**.
- Klávesy **medzerník** a **Esc** STOP iba aktivujú, uvoľniť ho je možné len tlačidlom. Tlačidlá aplikácie nikdy nepreberajú fokus klávesnice, takže medzerník nemôže omylom stlačiť napr. **▶ Start mission**.

### 10.2 Nárazník

Ak robot narazí (stlačí sa nárazník), automaticky sa aktivuje STOP s dôvodom *„bumper pressed“*. Kým je nárazník stlačený, STOP sa nedá uvoľniť (*„The bumper is still pressed - free the robot first.“*).

### 10.3 Automatické zastavenie

Robot zastaví aj bez zásahu operátora, keď:

- z robota viac ako 1 s neprichádzajú dáta (strata spojenia),
- viac ako 1 s neprišiel sken LiDAR-u – robot vtedy nevie, či je pred ním prekážka,
- sa robot prestane lokalizovať (misia sa pozastaví),
- je na trase prekážka (pozri [8.5](#85-prekážka-na-trase)),
- robot 0,5 s nedostal nový príkaz rýchlosti (ochrana na strane robota).


## 11. Alarmy a hlásenia

### 11.1 Pás alarmov

Alarmy sa zobrazujú v páse nad horným okrajom veľkého pohľadu. Ak je aktívnych viac alarmov, každý je na samostatnom riadku, zoradené od najzávažnejšieho. Farba pásu zodpovedá najzávažnejšiemu z nich:

- **červená** – nebezpečenstvo, robot stojí alebo nemôže pokračovať,
- **oranžová** – varovanie,
- **farba režimu** (modrá alebo ružová) – informácia, čaká sa na operátora.

| Hlásenie | Úroveň | Význam |
| --- | --- | --- |
| SAFETY STOP: [dôvod] – press RELEASE STOP when safe | červená | aktívny bezpečnostný STOP (dôvod: *operator*, *operator (keyboard)*, *bumper pressed*) |
| Connection lost – no robot data for N s | červená | z robota prestali prichádzať dáta |
| No data from the robot – check the IP address and that the robot is on | červená | po pripojení neprišli ani prvé dáta (po 3 s) |
| No LiDAR data – the robot does not drive towards anything until the scan stream returns | červená | z LiDAR-u viac ako 1 s neprišiel sken |
| Obstacle on the route – robot stopped, it continues when the way is free | červená | prekážka na trase misie |
| Battery critical (N %) | červená | batéria má 10 % a menej |
| Route blocked at point N – move or remove it | červená | úsek trasy k bodu N koliduje so stenou |
| Battery low (N %) | oranžová | batéria má 25 % a menej |
| Robot out of mission map – LiDAR matches the map only by N %. Map changed or robot lost: use Set pose | oranžová | LiDAR nesedí s mapou: robot je stratený alebo sa prostredie zmenilo |
| Robot is N m off the planned route | oranžová | robot je od plánovanej trasy ďalej ako 60 cm |
| Unmapped obstacle near the robot | informácia | pri robote je prekážka, ktorá nie je v mape (mimo misie) |
| Mission paused – press ▶ Resume to continue | informácia | misia je pozastavená |
| Robot waits at point N – press ▶ Continue to drive on | informácia | robot čaká v bode **Operation 2** |

### 11.2 Krátke hlásenia

Krátke hlásenia sa zobrazujú dole v strede veľkého pohľadu a samy zmiznú (bežné po 3 s, červené chybové po 5 s). Potvrdzujú akcie operátora alebo vysvetľujú, prečo sa akcia nevykonala. Najčastejšie:

| Hlásenie | Význam |
| --- | --- |
| Transit / Operation 1 / Operation 2 point N added. | bod bol pridaný |
| Point rejected: [dôvod]. | bod sa nedá vložiť (stena, mimo mapy, príliš blízko steny) |
| Fix the blocked route first: move or remove point N. | kým trasa koliduje, ďalší bod sa nedá pridať |
| The route to point N crosses a wall (red mark). Move or remove the point. | nový bod vytvoril kolidujúci úsek |
| The route cannot be edited while a mission is running. | počas misie sa trasa nedá meniť |
| Mission not started: [dôvod]. | misia sa nespustila (pozri [8.2](#82-spustenie-misie)) |
| Mission paused: [dôvod]. | misia sa automaticky pozastavila |
| Cannot resume: [dôvod]. / Cannot continue: [dôvod]. | misia nemôže pokračovať, kým sa príčina neodstráni |
| Pose sent to AMCL. | poloha robota bola odoslaná lokalizácii |
| Ball found – shown on the map, photo saved: photos/… | lopta bola nájdená |
| Mission completed. / Mission aborted: … | misia skončila |
| Recording saved: [názov] | záznam misie bol uložený |
| Stop the robot / mission before opening recordings. | záznamy sa nedajú otvoriť počas misie alebo jazdy |
| Safety stop released. | STOP bol uvoľnený |


## 12. Záznam a prehrávanie misie

### 12.1 Nahrávanie

Každá misia sa nahráva **automaticky** od spustenia po jej koniec, nie je potrebné nič zapínať. Záznam obsahuje na spoločnej časovej osi:

- odometriu a stav batérie,
- odhady polohy z AMCL a výslednú polohu robota v súradniciach mapy,
- skeny LiDAR-u,
- snímky z kamery (3 snímky za sekundu) a výsledky detektora lopty,
- polohu nájdenej lopty a udalosti misie (spustenie, dosiahnutie bodov, prekážky, STOP, …),
- naplánovanú trasu a názov mapy.

Záznam sa uloží do priečinka `recordings/<dátum_čas>/` vedľa aplikácie.

### 12.2 Obrazovka záznamov

Obrazovku otvoríte tlačidlom **RECORDINGS** v ľavom stĺpci. Tlačidlo je počas misie neaktívne. Po otvorení sa automaticky načíta najnovší záznam.

<img src="assets/manual2/okno_zaznamy.png" alt="Obrazovka záznamov" width="640">

| Č. | Prvok | Popis |
| --- | --- | --- |
| 1 | **← Back** | návrat na operátorskú obrazovku |
| 2 | **Titulok** | názov záznamu, mapa a dĺžka záznamu (*„2026-12-04_22-00-17 • map: simulator.txt • 01:13“*) |
| 3 | **📷 Camera view / 🗺 Map view** | prehodí mapu a kameru medzi veľkým a malým pohľadom |
| 4 | **Malý pohľad** | snímka z kamery v danom čase s rámčekom **BALL**, ak detektor videl loptu |
| 5 | **Zoznam RECORDINGS** | záznamy od najnovšieho; zelená ikona ✓ = úspešná misia, červená ✕ = neúspešná |
| 6 | **📁 Open folder…** | otvorí záznam z iného priečinka |
| 7 | **Stav prehrávania** | **Time** (čas v zázname), **Battery** (stav batérie), **Ball** (*„not found“* alebo čas nálezu a súradnice) |
| 8 | **Mapa** | trasa misie, robot, LiDAR, prejdená dráha a nájdená lopta |
| 9 | **Časová os** | posuvník a čas *„mm:ss / mm:ss“* |
| 10 | **Ovládanie** | **◀◀ 5 s**, **▶ Play** / **❚❚ Pause**, **5 s ▶▶** a rýchlosť **Speed** |

### 12.3 Ovládanie prehrávania

- **▶ Play** spustí prehrávanie, **❚❚ Pause** ho pozastaví. Na konci záznamu sa prehrávanie zastaví; ďalšie **▶ Play** začne od začiatku.
- **◀◀ 5 s** a **5 s ▶▶** posunú prehrávanie o 5 s dozadu alebo dopredu.
- Posuvníkom časovej osi skočíte na ľubovoľný okamih.
- **Speed** nastaví rýchlosť prehrávania: 0,25×, 0,5×, 1×, 2× alebo 4×.

### 12.4 Čo sa na mape zobrazuje

| Prvok | Vzhľad |
| --- | --- |
| **Robot** (výsledná poloha) | plný kruh s čiarou smeru |
| **Odhad AMCL** | prerušovaný kruh – ukazuje, kam robot umiestnil lokalizačný systém |
| **Body LiDAR-u** | zelené bodky v danom čase |
| **Prejdená dráha** | sivá bodkovaná čiara až po aktuálny čas |
| **Body misie** | naplánovaná trasa so symbolmi bodov |
| **Lopta** | plný červený kruh (pri úspešnej misii počas celého prehrávania) |

Mapa sa hľadá najprv na pôvodnom mieste a potom v priečinku `maps/` podľa názvu. Ak sa nenájde, titulok zobrazí *„map: not found“*.


## 13. Farebné režimy a veľkosť okna

Tlačidlo **PINK / BLUE** je na obrazovke výberu mapy (vľavo dole) a v ľavom stĺpci operátorskej obrazovky. Prepína medzi **modrým** a **ružovým** farebným režimom. Zmení sa farba pozadia, tlačidiel, trasy, bodov misie a zakázanej zóny okolo stien. Farby so stálym významom zostávajú v oboch režimoch rovnaké.

Aplikácia sa vždy spúšťa v modrom režime.

| Modrý režim | Ružový režim |
| --- | --- |
| ![Operátorská obrazovka – modrý režim](assets/manual2/okno_operator_modry_rezim.png) | ![Operátorská obrazovka – ružový režim](assets/manual2/okno_operator_ruzovy_rezim.png) |

**Veľkosť okna:** okno sa dá zväčšovať a zmenšovať (najmenšia šírka je 1000 px). Mapa si zachováva pomer strán. Po načítaní mapy sa okno samo prispôsobí jej tvaru, aby pod mapou nezostávalo prázdne miesto.


## 14. Súbory, ktoré aplikácia vytvára

Všetky priečinky sú vedľa súboru `demoRMR.exe`:

| Priečinok | Obsah |
| --- | --- |
| `maps/` | mapy prostredia (`*.txt`), ponúkané na obrazovke výberu mapy |
| `missions/` | uložené trasy (`*.json`) |
| `recordings/<dátum_čas>/` | záznamy misií: `meta.json` (mapa a trasa), `data.csv` (dáta senzorov), `frames/*.jpg` (snímky kamery) |
| `photos/` | fotografie nájdenej lopty `ball_<dátum>_<čas>.jpg` |
| `logs/` | diagnostické záznamy riadenia `mission_<dátum>_<čas>.csv` |


## 15. Riešenie problémov

**Po pripojení svieti „No data from the robot“**

- Overte, že robot (alebo simulátor) je zapnutý a že IP adresa je správna.
- Overte, že počítač a robot sú v rovnakej sieti.
- Ak bola adresa nesprávna, reštartujte aplikáciu a zadajte správnu. Počas jedného behu sa adresa nedá zmeniť.

**Chcem zmeniť mapu alebo sa pripojiť na iný robot**

- Ukončite a znova spustite aplikáciu. Po pripojení sa mapa ani adresa nedajú zmeniť.

**Misia sa nedá spustiť**

- Prečítajte si dôvod v hlásení *„Mission not started: …“*.
- Najčastejšie robot nie je lokalizovaný: použite **Set pose** (pozri [6.2](#62-lokalizácia-a-nástroj-set-pose)).
- Ak je niektorý úsek trasy červený, presuňte alebo odstráňte bod, ku ktorému vedie.
- Ak je aktívny STOP, stlačte **RELEASE STOP**.

**Bod sa nedá vložiť**

- Bod je v stene alebo v zafarbenej zóne pri stene. Vyberte miesto, kde je kruh pod kurzorom zelený.
- Ak niektorý úsek trasy koliduje, ďalší bod sa nedá pridať, kým kolíziu neodstránite.

**Robot na mape nesedí so skutočnosťou, svieti „Robot out of mission map“**

- Zelené body LiDAR-u nesedia so stenami mapy. Zadajte polohu robota nástrojom **Set pose**.
- Ak sa prostredie zmenilo (napr. presunutý nábytok), lokalizácia môže byť nespoľahlivá; misiu dozorujte zvlášť pozorne.

**Robot stojí uprostred misie**

- Pozrite sa na pás alarmov: prekážka na trase (robot pokračuje sám, keď je cesta 1,5 s voľná), chýbajúce dáta LiDAR-u, STOP alebo strata spojenia.
- Ak je tlačidlo misie **▶ Continue**, robot čaká v bode **Operation 2** na vaše potvrdenie.
- Ak je tlačidlo misie **▶ Resume**, misia je pozastavená; po odstránení príčiny ju obnovte.

**STOP sa nedá uvoľniť**

- Nárazník robota je stále stlačený. Uvoľnite robot od prekážky a skúste znova.

**Lopta sa nenašla, hoci bola v zábere kamery**

- Loptu na mapu aplikácia zapisuje iba počas misie a pri lokalizovanom robote.
- Lopta musí byť bližšie ako 4 m a musí byť viditeľná vo viacerých snímkach po sebe. Naplánujte trasu tak, aby kamera mala na miesta, kde môže lopta byť, dostatočne blízky výhľad, napr. pomocou bodov **Operation 1** (otočka o 360°).

**Tlačidlo RECORDINGS nereaguje**

- Počas misie alebo pohybu robota sa záznamy nedajú otvoriť. Ukončite misiu a počkajte, kým robot zastaví.

**V zázname chýba mapa („map: not found“)**

- Skopírujte súbor mapy s rovnakým názvom do priečinka `maps/` vedľa aplikácie.

**Nezobrazuje sa obraz z kamery („No camera signal“)**

- Overte v prehliadači, že stream `http://<IP robota>:8000/stream.mjpg` funguje.
- Ak stream funguje, ale v aplikácii sa obraz neobjaví, reštartujte aplikáciu a pripojte sa znova.
