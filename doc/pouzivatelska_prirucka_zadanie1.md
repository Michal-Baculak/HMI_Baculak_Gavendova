# Zadanie 1 – používateľská príručka

Táto príručka popisuje, ako pomocou aplikácie ovládať mobilný robot Kobuki s LiDAR-om a kamerou. Robot sa riadi gestami rúk. Aplikácia zobrazuje okolie robota, obraz z kamery doplnený o varovania pred prekážkami a predikovanú stopu jazdy. Počas jazdy asistenčný systém zabraňuje kolíziám.


## Obsah

1. [Štart](#1-štart)
2. [Čo aplikácia robí](#2-čo-aplikácia-robí)
3. [Prehľad okien](#3-prehľad-okien)
4. [Okno pripojenia](#4-okno-pripojenia)
5. [Hlavné okno (LiDAR)](#5-hlavné-okno-lidar)
6. [Okno kamery](#6-okno-kamery)
7. [Riadenie gestami](#7-riadenie-gestami)
8. [Bezpečnosť: STOP/START, asistovaná jazda](#8-bezpečnosť-stopstart-asistovaná-jazda)
9. [Farebné režimy a veľkosť okna](#9-farebné-režimy-a-veľkosť-okna)
10. [Prehľad stavových hlásení](#10-prehľad-stavových-hlásení)
11. [Riešenie problémov](#11-riešenie-problémov)


## 1. Štart

1. Zapnite robot a overte, že je s počítačom v rovnakej sieti.
2. Na počítači spustite program na snímanie skeletu (okno **„Body + hands“**) a postavte sa pred webkameru tak, aby kamera videla obe vaše ruky.
3. Spustite aplikáciu `demoRMR.exe`.
4. V okne **Connect to robot** zadajte IP adresu robota a stlačte **Connect**. Pri práci so simulátorom stlačte **Use simulator (127.0.0.1)** a potom **Connect**.
5. Počkajte, kým sa v ľavom hornom rohu objaví zelený stav **● Connected: [IP]** a na ploche sa vykreslí okolie robota.
6. Ovládajte robot gestami (pozri [kapitolu 7](#7-riadenie-gestami)):
    - **pravá ruka** v päsť, posun **hore/dole** znamená jazdu **dopredu/dozadu**,
    - **ľavá ruka** v päsť, posun **vľavo/vpravo** znamená **otáčanie**,
    - **otvorená dlaň** zastaví danú zložku pohybu.
7. V núdzi stlačte veľké červené tlačidlo **STOP**. Jazdu znova povolíte tlačidlom **START** a potvrdením v dialógu.
8. Prácu ukončíte tlačidlom **Disconnect** alebo zatvorením hlavného okna. Robot pritom zastaví.


## 2. Čo aplikácia robí

Aplikácia je rozhranie medzi operátorom a robotom. Spracúva štyri zdroje dát:

| Zdroj | Na čo slúži |
| --- | --- |
| **Robot Kobuki** (odometria) | poloha a rýchlosť robota, prijímanie príkazov rýchlosti |
| **LiDAR** (360° diaľkomer) | mapa okolia, detekcia prekážok, parkovací asistent |
| **Kamera robota** | živý obraz pred robotom s vyznačenými prekážkami a stopou jazdy |
| **Program na snímanie skeletu** (webkamera operátora) | poloha a stav rúk operátora, ktoré sa prevádzajú na príkazy rýchlosti |

Hlavné funkcie:

- **riadenie robota gestami** oboch rúk (bez klávesnice a myši),
- **asistovaná jazda**: lokálny plánovač upraví požadovaný pohyb tak, aby sa robot vyhol prekážkam, a keď bezpečný pohyb neexistuje, robot zastaví (dá sa vypnúť tlačidlom **Steering assist**),
- **plynulé rozbiehanie a brzdenie** po rampe,
- **zobrazenie okolia z LiDAR-u** s mapou nepriechodných oblastí,
- **fúzia LiDAR-u a kamery**: výstražné symboly pre blízke prekážky v obraze kamery, kruhový indikátor prekážok mimo zorného poľa a parkovací asistent,
- **predikovaná stopa jazdy** zobrazená v obraze kamery,
- **bezpečnostný STOP** a automatické zastavenie pri strate komunikácie,
- **dva farebné režimy** (modrý a ružový).


## 3. Prehľad okien

Aplikácia má tri okná. V každom okamihu je viditeľné iba jedno z nich.

| Okno | Titulok | Účel |
| --- | --- | --- |
| **Pripojenie** | Robot HMI – Connection | zadanie IP adresy a pripojenie k robotu |
| **Hlavné okno** | Robot HMI – Main screen | pohľad zhora na okolie robota (LiDAR), hlavné ovládanie |
| **Okno kamery** | Robot HMI – Camera | obraz z kamery s varovaniami, parkovací asistent, stopa jazdy |

Prechody medzi oknami:

```
            Connect                      Camera
 Pripojenie ─────────►  Hlavné okno  ─────────────►  Okno kamery
     ▲                   (LiDAR)     ◄─────────────      │
     │                      │        LiDAR / zavretie    │
     └──── Disconnect ──────┴────────── Disconnect ──────┘
```

- Pri prepínaní medzi hlavným oknom a oknom kamery sa zachováva veľkosť a poloha okna.
- Zavretie okna kamery krížikom vás vráti do hlavného okna.
- Zavretie hlavného okna zastaví robot a ukončí aplikáciu.


## 4. Okno pripojenia

<img src="assets/manual/okno_pripojenie.png" alt="Okno pripojenia" width="640">

| Č. | Prvok | Popis |
| --- | --- | --- |
| 1 | **Polia IP adresy** | štyri polia pre časti IPv4 adresy (0 – 255) |
| 2 | **Kontrola formátu** | priebežne hlási, či je adresa úplná |
| 3 | **Stavový panel** | aktuálny stav pripojenia (informácia, varovanie alebo chyba) |
| 4 | **Connect** | pripojí sa k robotu na zadanej adrese |
| 5 | **Use simulator (127.0.0.1)** | vyplní adresu simulátora na tom istom počítači |
| 6 | **Pink / Blue mode** | prepne farebný režim (pozri [kapitolu 9](#9-farebné-režimy-a-veľkosť-okna)) |

### Zadávanie adresy

- Do polí sa dajú písať iba číslice. Hodnota každého poľa musí byť v rozsahu 0 – 255.
- Po zadaní troch číslic, alebo dvoch číslic, ktoré už nemôžu pokračovať (napr. `26`), sa kurzor sám presunie do ďalšieho poľa.
- Klávesy **bodka**, **čiarka** alebo **medzera** presunú kurzor do ďalšieho poľa.
- **Backspace** v prázdnom poli vráti kurzor do predchádzajúceho poľa.
- **Enter** v ľubovoľnom poli má rovnaký účinok ako tlačidlo **Connect**.
- Tlačidlo **Connect** je aktívne, až keď sú vyplnené všetky štyri polia.

### Pripojenie a odpojenie

Po stlačení **Connect** sa okno pripojenia skryje a otvorí sa hlavné okno.

Po odpojení (tlačidlo **Disconnect**) sa vrátite do tohto okna. Stavový panel zobrazí oranžové hlásenie *„Disconnected from [IP]“*:

<img src="assets/manual/okno_pripojenie_odpojene.png" alt="Okno pripojenia po odpojení" width="640">

Počas jedného behu aplikácie sa dá pripájať iba na **jednu IP adresu**. Opätovné pripojenie na tú istú adresu funguje. Pri pokuse o pripojenie na inú adresu sa zobrazí hlásenie *„Restart the application to connect to a different robot address.“*, a aplikáciu treba reštartovať.


## 5. Hlavné okno (LiDAR)

Hlavné okno ukazuje okolie robota zhora a obsahuje hlavné ovládacie prvky. 

<img src="assets/manual/okno_hlavne.png" alt="Hlavné okno" width="640">

| Č. | Prvok | Popis |
| --- | --- | --- |
| 1 | **Stavový riadok** | stav spojenia a IP adresa; farba zodpovedá stavu (zelená = v poriadku, oranžová = čakanie/STOP, červená = chyba) |
| 2 | **STOP / START** | bezpečnostné zastavenie robota, prípadne opätovné povolenie jazdy (pozri [kapitolu 8](#8-bezpečnosť-stopstart-asistovaná-jazda)) |
| 3 | **Camera** | prepne do okna kamery |
| 4 | **Pink / Blue mode** | prepne farebný režim |
| 5 | **Disconnect** | zastaví robot, odpojí sa a vráti do okna pripojenia |
| 6 | **Plocha LiDAR-u** | mapa okolia: body vo farbe režimu (modré alebo ružové) sú merania LiDAR-u, červené bunky sú oblasti nepriechodné pre robot, sivé bunky sú zatiaľ nepreskúmané oblasti |
| 7 | **Sledovaný sektor** | výsek ±30° pred robotom s polomerom 60 cm; ak je v ňom prekážka bližšie ako 60 cm, vyplní sa **oranžovo**, ak je bližšie ako 30 cm, vyplní sa **červeno** (na snímke je prázdny, pred robotom nie je prekážka) |
| 8 | **Symbol robota** | kruh s čiarou, ktorá ukazuje smer jazdy (nahor) |
| 9 | **Zvislý pruh** | požadovaná **lineárna** rýchlosť z pravej ruky (+ dopredu, − dozadu) |
| 10 | **Vodorovný pruh** | požadovaná **uhlová** rýchlosť z ľavej ruky (◀ vľavo, ▶ vpravo) |
| 11 | **Steering assist ON / OFF** | zapne alebo vypne asistovanú jazdu (pozri [8.2](#82-asistovaná-jazda)); tlačidlo je nad tlačidlom STOP a je aktívne iba počas pripojenia |


### Hlavné okno pri aktívnom STOP-e

Po stlačení **STOP** sa tlačidlo zmení na zelené **▶ START** a stavový riadok zobrazí *„Stopped – press START“*. Pruhy gest sú prázdne, pretože gestá sú zablokované.

<img src="assets/manual/okno_hlavne_stop.png" alt="Hlavné okno pri aktívnom STOP-e" width="640">

### Hlavné okno pri strate komunikácie

Ak z robota prestanú prichádzať dáta, aplikácia automaticky aktivuje STOP. Stavový riadok sa zmení na červené *„○ No data: [IP]“*, nad plochou sa zobrazí *„⚠ DATA OUTDATED – communication lost“* a posledné známe dáta vyblednú. Tlačidlo **START** je neaktívne (sivé, s prerušovaným okrajom), kým sa komunikácia neobnoví.


<img src="assets/manual/okno_hlavne_strata_spojenia.png" alt="Hlavné okno pri strate komunikácie" width="640">


## 6. Okno kamery

Okno kamery zobrazuje obraz z kamery robota cez celú plochu. Do obrazu sú vkreslené informácie z LiDAR-u a z riadenia. Do tohto okna sa prepnete tlačidlom **Camera** v hlavnom okne.

<img src="assets/manual/okno_kamera.png" alt="Okno kamery" width="640">

| Č. | Prvok | Popis |
| --- | --- | --- |
| 1 | **Náhľad LiDAR-u** | malá mapa okolia zhora |
| 2 | **Parkovací asistent** | 8 sektorov okolo robota, každý s tromi pásmi, ktoré signalizujú vzdialenosť prekážky |
| 3 | **Kruhový indikátor** | blízka prekážka **mimo zorného poľa kamery** (na snímke stena vpravo a za robotom) |
| 4 | **Indikátor gest** | stav rúk a požadované rýchlosti |
| 5 | **Tlačidlá** | **Steering assist ON/OFF**, **STOP/START**, **LiDAR** (návrat do hlavného okna), **Pink / Blue mode**, **Disconnect** |

Ďalšie prvky sa zobrazia iba v určitých situáciách, preto na snímke nie sú:

- **výstražný trojuholník „!“** – blízka prekážka **v zornom poli kamery** (pozri [6.3](#63-výstražné-trojuholníky-a-kruhový-indikátor)),
- **stopa jazdy** – predikovaná dráha robota počas jazdy (pozri [6.4](#64-stopa-jazdy)).

### 6.1 Náhľad LiDAR-u

Náhľad je bez textových popisov, aby čo najmenej zakrýval obraz kamery.

- Body vo farbe režimu (modré alebo ružové) sú merania LiDAR-u. Robot je v strede so smerom jazdy nahor.
- Náhľad zobrazuje okolie do vzdialenosti 3 m na každú stranu, mriežka má krok 1 m.
- **Prerušovaná čiara vo farbe režimu** je trajektória, ktorú požadujete gestami.
- **Zelená plná čiara** je trajektória, ktorú zvolil asistenčný systém. Pri vypnutom asistente (**Steering assist OFF**) sa nezobrazuje.
- Ak sú dáta LiDAR-u staršie ako 0,5 s, body vyblednú. Kým nepríde prvý sken, náhľad je prázdny.

### 6.2 Parkovací asistent

![Parkovací asistent](assets/manual/parkovaci_asistent.png)

Okolie robota je rozdelené na **8 sektorov po 45°**. Horný sektor je vpredu. Pre každý sektor sa rozsvieti toľko pásov, ako blízko je najbližšia prekážka v danom smere:

| Rozsvietené pásy | Farba | Vzdialenosť prekážky |
| --- | --- | --- |
| 0 | – (sivé) | viac ako 1,5 m |
| 1 | zelená | menej ako 1,5 m |
| 2 | oranžová | menej ako 0,9 m |
| 3 | červená | menej ako 0,45 m |

Keď prekážka zmizne, indikácia ešte asi 0,7 s zostane svietiť, aby displej neblikal.

### 6.3 Výstražné trojuholníky a kruhový indikátor

Aplikácia rozdelí okolie robota na sektory po 10° a v každom hľadá najbližšiu prekážku:

- **Prekážka v zornom poli kamery** (približne ±32° pred robotom) sa zobrazí ako **výstražný trojuholník „!“** vo vodorovnej polohe zodpovedajúcej smeru prekážky v obraze.
- **Prekážka mimo zorného poľa** (bočné strany a zadná časť) sa zobrazí ako **farebný úsek na bielom kruhu** v strede obrazu. Poloha úseku zodpovedá smeru prekážky: hore je vpredu, vpravo je vpravo od robota, dole je za robotom.
- Farba určuje vzdialenosť: **oranžová** znamená menej ako 60 cm, **červená** menej ako 30 cm. Prekážky ďalej ako 60 cm sa v okne kamery nezvýrazňujú.
- Body bližšie ako 13 cm od LiDAR-u sa ignorujú, pretože ide o odrazy od konštrukcie robota.

### 6.4 Stopa jazdy

Prerušované čiary vo farbe robota (modré alebo ružové podľa režimu) ukazujú **dráhu, ktorou robot pôjde**. Počas asistovanej jazdy ide o trajektóriu zvolenú asistentom, pri vypnutom asistente o trajektóriu, ktorú požadujete gestami. Stopa je schematická a slúži na orientáciu, nejde o presne kalibrovaný priemet.

- Stopa sa skryje, keď je aktívny STOP, keď robot stojí (nulový príkaz) alebo keď je plán či poloha robota zastaraná.
- Pri **cúvaní** sa stopa nekreslí, pretože dráha je za kamerou. Namiesto nej sa zobrazí text *„Reverse: path behind camera“*.
- Pri **otáčaní na mieste** sa zobrazí *„Turning left in place“* alebo *„Turning right in place“*.

### 6.5 Stav kamery

- Ak ešte neprišiel žiadny obraz, v strede je text *„No camera image yet“*.
- Ak obraz neprišiel viac ako 2 s, posledný snímok sa stmaví a zobrazí sa *„⚠ Camera signal lost – showing last frame“*:

<img src="assets/manual/okno_kamera_strata_spojenia.png" alt="Okno kamery pri strate komunikácie" width="640">


## 7. Riadenie gestami

Robot sa riadi **polohou a stavom oboch rúk**. Ruky sníma webkamera operátora a program na snímanie skeletu, ktorý posiela polohy kĺbov do aplikácie.

### 7.1 Základné pravidlá

| Pravidlo | Význam |
| --- | --- |
| **Obe ruky musia byť v zábere** | ak kamera nevidí niektorú ruku, robot nedostane žiadny príkaz a zastaví |
| **Otvorená dlaň = STOP v danej osi** | rýchlosť ovládaná touto rukou je nulová |
| **Päsť = ovládanie** | zovretím päste sa uloží **referenčný bod**. Rýchlosť sa nastavuje posunom ruky od tohto bodu |
| **Pravá ruka = lineárna rýchlosť** | posun **nahor** znamená jazdu **dopredu**, posun **nadol** jazdu **dozadu** |
| **Ľavá ruka = uhlová rýchlosť** | posun **vpravo** znamená otáčanie **v smere** hodinových ručičiek, posun **vľavo** **proti smeru** hodinových ručičiek |
| **Nezávislé osi** | obe zložky sa dajú ovládať súčasne a nezávisle od seba |

- **Plná rýchlosť** sa dosiahne posunom päste približne o **10 % šírky alebo výšky obrazu** webkamery od referenčného bodu.
- Odozva je **exponenciálna**: malé posuny okolo referenčného bodu dávajú veľmi jemné, pomalé pohyby a rýchlosť prudko narastá až pri väčších posunoch. Vďaka tomu sa dá robot presne manévrovať.
- Po otvorení dlane robot **dobrzdí plynulo** po rampe. Nejde o okamžité zastavenie. V núdzi použite tlačidlo **STOP**.
- Ak dáta zo skeletu neprišli dlhšie ako 0,25 s, príkaz sa vynuluje.
- Gestá fungujú iba vtedy, keď je **spojenie v poriadku** a **nie je aktívny STOP**.

### 7.2 Postup krok za krokom


**1. STOP – obe dlane otvorené.** Pri tomto geste je rýchlosť robota nulová. Od tohto gesta sa vždy začína.

![Obe dlane otvorené – STOP](assets/image-1.png)

**2. Lineárna rýchlosť – pravá ruka.** Zovrite pravú dlaň v päsť. Táto poloha je referenčný bod (nulová rýchlosť).

![Pravá ruka v päsť – referenčný bod](assets/image-2.png)

Posunom päste **nahor** nastavíte jazdu dopredu, posunom **nadol** jazdu dozadu. Čím väčší posun, tým vyššia rýchlosť. Otvorením pravej dlane lineárnu rýchlosť vynulujete.

![Vertikálny posun pravej päste](assets/image-3.png)

**3. Uhlová rýchlosť – ľavá ruka.** Zovrite ľavú dlaň v päsť, čím nastavíte referenčný bod pre otáčanie.

![Ľavá ruka v päsť – referenčný bod](assets/image-4.png)

Vodorovným posunom päste nastavíte otáčanie: **vpravo** v smere hodinových ručičiek, **vľavo** proti smeru hodinových ručičiek. Otvorením ľavej dlane otáčanie vynulujete.

![Horizontálny posun ľavej päste](assets/image-5.png)

**4. Kombinovaný pohyb.** Ak sú obe ruky zovreté, robot ide po oblúku: súčasne sa pohybuje dopredu alebo dozadu a otáča sa.

![Obe ruky ovládajú pohyb súčasne](assets/image-6.png)

### 7.3 Indikátor gest

Indikátor gest je v pravom dolnom rohu okna kamery. Rovnaké dva pruhy sa zobrazujú aj okolo symbolu robota v hlavnom okne.

- **Zvislý pruh** ukazuje lineárnu rýchlosť (pravá ruka): **+** hore, **−** dole.
- **Vodorovný pruh** ukazuje uhlovú rýchlosť (ľavá ruka): **◀** a **▶**.
- **Kruh** v strede sa vyfarbí farbou robota, keď aspoň jedna ruka aktívne riadi.

![Indikátor gest v stave A (ruky nevidno)](assets/manual/indikator_gest.png)

| Stav | Vzhľad | Význam |
| --- | --- | --- |
| **A** | pruhy s prerušovaným okrajom, bez bodu | ruky nie sú v zábere alebo program na snímanie skeletu nebeží; robot nereaguje na gestá |
| **B** | plné pruhy, prerušovaný krúžok v strede pruhu | obe ruky sú rozpoznané, dlane sú otvorené a rýchlosť je nulová |
| **C** | vyplnený bod mimo stredu, vyfarbený kruh | päsť je zovretá a poloha bodu ukazuje požadovanú rýchlosť |


### 7.4 Tipy

- Pred zovretím päste držte ruku v pohodlnej polohe, pretože referenčný bod je tam, kde päsť zovriete.
- Ak chcete zmeniť referenčný bod, otvorte dlaň, presuňte ruku a znova ju zovrite.
- Robte zreteľné gestá: úplne otvorená dlaň s roztiahnutými prstami a pevne zovretá päsť.
- Pri strate prehľadu jednoducho **otvorte obe dlane**, robot plynulo zastaví.


## 8. Bezpečnosť: STOP/START, asistovaná jazda

### 8.1 Tlačidlo STOP / START

Tlačidlo **STOP** je v hlavnom okne aj v okne kamery, vždy na rovnakom mieste: veľké tlačidlo vľavo, medzi tlačidlom **Steering assist** a ostatnými tlačidlami.

- **STOP** (červené) okamžite vynuluje príkaz rýchlosti a zablokuje gestá. Robot zostane zastavený, kým ho výslovne neuvoľníte.
- **▶ START** (zelené) zobrazí potvrdzovací dialóg (obrázok nižšie). Pred stlačením **Start** sa uistite, že okolie robota je voľné. Predvolené tlačidlo je **Cancel**, takže omylom stlačený Enter jazdu nepovolí.
- START je možné potvrdiť iba vtedy, keď **komunikácia s robotom funguje**. Pri stave *„No data“* je tlačidlo v hlavnom okne neaktívne a ani v okne kamery nemá účinok.

![Potvrdenie uvoľnenia STOP-u](assets/manual/dialog_start.png)

### 8.2 Asistovaná jazda

Vo vnútri aplikácie beží **lokálny plánovač (MPPI)**, ktorý:

1. zostavuje lokálnu mapu prekážok z LiDAR-u (pozri [kapitolu 5](#5-hlavné-okno-lidar)),
2. v každom kroku hľadá **bezkolíznu trajektóriu čo najbližšiu k vašej požiadavke**,
3. pošle robotu prvý príkaz z tejto trajektórie a pred odoslaním ho ešte raz skontroluje na kolíziu.

V praxi to znamená:

- pri jazde k prekážke robot **sám spomalí, obíde ju alebo zastaví**,
- ak plánovač nenájde bezpečný pohyb, alebo sú dáta zo senzorov zastarané (odometria staršia ako 0,15 s, LiDAR starší ako 0,5 s), **robot zastaví**,
- rozdiel medzi požiadavkou a zvoleným pohybom vidíte v náhľade LiDAR-u v okne kamery: prerušovaná čiara vo farbe režimu je požiadavka, zelená plná čiara je zvolená trajektória,
- robot sa **rozbieha a brzdí plynulo** (obmedzené zrýchlenie), takže na prudké gesto nereaguje okamžite,
- ak je robot už príliš blízko prekážky, môže sa pohybovať iba **veľmi pomaly** (najviac 5 cm/s a 0,3 rad/s) a iba smerom, ktorým sa k prekážke viac nepriblíži.

**Zapnutie a vypnutie asistenta**

Asistovanú jazdu zapína a vypína tlačidlo **Steering assist**, ktoré je v hlavnom okne aj v okne kamery.

- **Steering assist ON** (zelené tlačidlo): asistent je zapnutý. Takto sa aplikácia spúšťa.
- **Steering assist OFF**: robot vykoná presne to, čo zadávate gestami, iba s plynulým rozbehom a brzdením. **Prekážkam sa sám nevyhne a pred nimi nezastaví.**

Tlačidlo STOP a automatické zastavenie pri strate komunikácie fungujú aj pri vypnutom asistentovi.



### 8.3 Odpojenie a ukončenie

- **Disconnect** zastaví robot, vymaže zobrazené dáta a vráti sa do okna pripojenia.
- Zatvorenie hlavného okna robot zastaví a ukončí aplikáciu.


## 9. Farebné režimy a veľkosť okna

Tlačidlo **Pink / Blue mode** je vo všetkých troch oknách a prepína medzi **modrým** a **ružovým** farebným režimom. Zmení sa farba tlačidiel, rámov, symbolu robota, stopy jazdy a indikátora gest. Výstražné farby (zelená, oranžová, červená) zostávajú v oboch režimoch rovnaké, aby mali vždy rovnaký význam. Zvolený režim si aplikácia zapamätá aj po reštarte.

| Modrý režim | Ružový režim |
| --- | --- |
| ![Hlavné okno – modrý režim](assets/manual/okno_hlavne.png) | ![Hlavné okno – ružový režim](assets/manual/okno_hlavne_ruzovy_rezim.png) |

<img src="assets/manual/okno_kamera_ruzovy_rezim.png" alt="Okno kamery v ružovom režime" width="640">

**Veľkosť okna:** okná sa dajú ľubovoľne zväčšovať a zmenšovať. Rozhranie tak zostane použiteľné aj na menšej obrazovke.


## 10. Prehľad stavových hlásení

### Stavový riadok (hlavné okno)

| Hlásenie |  Význam |
| --- | --- | 
| ○ Disconnected | nie ste pripojení |
| ● Connecting: [IP] |  čaká sa na prvé dáta (najviac 5 s) |
| ● Connected: [IP] |  všetko v poriadku, jazda je povolená |
| ● Connected: [IP] \| Stopped – press START | je aktívny bezpečnostný STOP |
| ○ No data: [IP] | z robota neprichádzajú dáta, STOP bol aktivovaný automaticky |

### Plocha LiDAR-u (hlavné okno)

| Hlásenie | Význam |
| --- | --- |
| Not connected | aplikácia nie je pripojená |
| Waiting for deskewed lidar / pose coverage... | čaká sa na prvý spracovaný sken LiDAR-u spolu s odometriou |
| ⚠ Deskewed lidar data outdated | posledný sken je starší ako 0,5 s |
| ⚠ DATA OUTDATED – communication lost | komunikácia s robotom bola prerušená |

### Okno kamery

| Hlásenie | Význam |
| --- | --- |
| No camera image yet | z kamery ešte neprišiel obraz |
| ⚠ Camera signal lost – showing last frame | obraz neprišiel viac ako 2 s |
| Reverse: path behind camera | robot cúva, stopa jazdy je za kamerou |
| Turning left / right in place | robot sa otáča na mieste |

### Okno pripojenia

| Hlásenie | Význam |
| --- | --- |
| ✔ Address format is valid. | adresa je úplná |
| ⚠ Incomplete address – fill in all four parts (0-255). | niektoré pole je prázdne |
| ✖ ERROR: incomplete IP address. | pokus o pripojenie s neúplnou adresou |
| ● Connecting to [IP] ... | prebieha pripájanie |
| ⚠ Disconnected from [IP]. | boli ste odpojení |
| Restart the application to connect to a different robot address. | na inú adresu sa dá pripojiť až po reštarte aplikácie |


## 11. Riešenie problémov

**Stav „No data“ hneď po pripojení**

- Overte, že robot (alebo simulátor) je zapnutý a že IP adresa je správna.
- Overte, že počítač a robot sú v rovnakej sieti.
- Stlačte **Disconnect** a pripojte sa znova. Ak chcete zmeniť IP adresu, reštartujte aplikáciu.

**Chcem sa pripojiť na iný robot**

- Ukončite a znova spustite aplikáciu. Počas jedného behu sa nedá zmeniť cieľová adresa.

**Nezobrazuje sa obraz z kamery**

- Overte v prehliadači, že stream `http://<IP robota>:8000/stream.mjpg` funguje.
- Aplikácia otvára stream iba raz, pri prvom pripojení. Ak kamera v tom čase nebežala, reštartujte aplikáciu.

**Robot nereaguje na gestá**

1. Skontrolujte, či nie je aktívny **STOP**. Ak je, stlačte **START** a potvrďte.
2. Skontrolujte stav spojenia, musí byť zelené *„Connected“*.
3. Pozrite sa na indikátor gest:
    - stav **A** (prerušované okraje) znamená, že program na snímanie skeletu nebeží alebo kamera nevidí obe ruky,
    - stav **B** (otvorené dlane) znamená, že treba zovrieť päsť a posunúť ju od referenčného bodu.
4. Ak indikátor ukazuje požiadavku, ale robot stojí, asistent pravdepodobne nenašiel bezpečnú trajektóriu (prekážka je príliš blízko). Skúste cúvnuť alebo sa otočiť smerom od prekážky. Ak je robot priamo pri prekážke, pohne sa iba veľmi pomaly.

**Robot sa zastavuje alebo spomaľuje pri prekážkach**

- Ide o funkciu asistovanej jazdy. Robot nedovolí pohyb, ktorý by viedol ku kolízii.

**Robot sa nevyhýba prekážkam**

- Pravdepodobne je asistovaná jazda vypnutá (*„Steering assist OFF“*). Zapnite ju tlačidlom **Steering assist**.

**Robot reaguje oneskorene**

- Rozbiehanie a brzdenie je zámerne plynulé. Pri slabom sieťovom spojení sa dáta môžu oneskoriť; asistent vtedy pre istotu zastaví.

**Mapa LiDAR-u je vyblednutá**

- Dáta sú staršie ako 0,5 s. Skontrolujte LiDAR a sieťové spojenie.

**Okno sa po prepnutí nachádza inde**

- Okná si pri prepínaní odovzdávajú polohu a veľkosť. Ak je okno mimo obrazovky, maximalizujte ho na paneli úloh.

