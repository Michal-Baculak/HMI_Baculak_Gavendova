# 1. Užívateľské okno
## Pripojenie na robot
Prvá obrazovka slúži na zadanie IP adresy od užívateľa, až po zadaní adresy dochádza k prepnutiu na hlavnú obrazovku.
<img width="*" height="*" alt="image" src="doc/assets/hmi_connect_window.png" />

## Hlavná obrazovka
<img width="*" height="*" alt="image" src="doc/assets/hmi_main_window.png" />

Legenda:

1. Štart/Stop
2. Prepnutie na pohľad kamery
3. Prepnutie farebnej schémy
4. Tlačidlo na odpojenie od siete
5. Plocha na zobrazenie skenu z LiDAR-u

# 2. Fúzia lidar - kamera
## Obrazovka kamery a parkovacieho asistenta
V obraze kamery bude signalizovaný akčný zásah vo forme predikovanej stopy jazdy. Prekážky, ktoré sú v zornom poli budú blikať zvolenou farbou a vzdialenosť odľahlých prekážok bude indikovaná saturáciou odtieňov šedej. Prekážky, ktoré nie sú v zornom poli budú indikované pomyselným kruhom, ktorého časti prislúchajúce prekážke v okolí robota budú vyfarbené. Taktiež sa v pravom hornom rohu nachádza sken z LiDARu s indikáciou akčného zásahu. 

<img width="*" height="*" alt="kamera" src="doc/assets/hmi_camera_window.png" />

Legenda:

1. LiDAR-ové dáta (parkovací asistent)
2. Zobrazovacia plocha pre dáta z kamery
3. Svetelná indikácia blízkosti prekážky v zornom poli
4. Indikácia blízkosti prekážky mimo zorného poľa (poloha prekážky indikovaná polohou indikátora na znázornenom kruhu)
5. Signalizácia akčného zásahu (stopy jazdy)
# 3. Prirodzená forma riadenia 

## Základné pravidlá ovládania

Pre ovládanie je potrebná detegovateľnosť oboch rúk kamerou. Pravá ruka ovláda lineárnu rýchlosť, ľavá angulárnu rýchlosť.

Dlaň značí STOP v danej osi pohybu, pre pohyb je potrebné gesto päste. Prechodom z otvorenej dlane do zovretej päste sa ukladá pozícia ruky a jej horizontálnym/vertikálnym posunom voči tomuto bodu sa nastavuje amplitúda rýchlosti.

Otvorením ruky sa robot v danej osi zastaví. Pravá ruka indikuje lineárnu rýchlosť vertikálnym pohybom voči počiatku, ľavá ruka indikuje uhlovú rýchlosť horizontálnym pohybom voči počiatku.

Ak počas pohybu jedna alebo obe ruky opustia záber kamery, dôjde k zastaveniu pohybu.

## Rozhranie
<img width="1056" height="409" alt="rychlosti" src="https://github.com/user-attachments/assets/9a8d9ac4-20ac-413b-858c-0219c80747a2" />

## Ukážka príkazov ovládania rýchlosti

### 1. STOP

Začíname z pozície s otvorenými oboma dlaňami. Pri tomto geste je rýchlosť robota vynulovaná.

![alt text](doc/assets/image-1.png)

### 2. Ovládanie lineárnej rýchlosti

Zovrieme otvorenú pravú dlaň v päsť - táto poloha slúži ako referenčný bod.

![alt text](doc/assets/image-2.png).

Vertikálnym pohybom ruky okolo referenčného bodu nastavujeme veľkosť lineárnej rýchlosti - pohybom nahor nastavujeme kladnú rýchlosť, nadol zápornú.

![alt text](doc/assets/image-3.png)

Opätovným otvorením pravej päste vynulujeme lineárnu rýchlosť.

### 3. Ovládanie uhlovej rýchlosti

Začíname zovretím ľavej dlane v päsť. Rovnako ako pri ovládaní lineárnej zložky pohybu týmto dôjde k nastaveniu referenčného bodu, okolo ktorého pohybom rukou nastavujeme veľkosť angulárnej rýchlosti.

![alt text](doc/assets/image-4.png)

Následne okolo referenčného bodu horizontálnym vychýlením nastavujeme veľkosť angulárnej rýchlosti.

![alt text](doc/assets/image-5.png)

Vychýlením vpravo nastavujeme točenie v smere hodinových ručičiek, vľavo zas rotáciu v protismere hodinových ručičiek.

Uvoľnením päste vynulujeme angulárnu rýchlosť. Lineárnu a angulárnu rýchlosť možno ovládať nezávisle, pokiaľ sú obe ruky viditeľné na kamere.

![alt text](doc/assets/image-6.png)

# 4. Všeobecné požiadavky na implementáciu 
+ Rozhranie sa bude skladať z dvoch okien, a to: pripojenie + hlavná obrazovka a obrazovka kamery
+ Bude možné meniť dva farebné režimy z hlavnej obrazovky (farebná škála celého rozhrania je v štádiu riešenia, rovnako ako aj tvary jednotlivých tlačidiel)
+ Robot sa bude rozbiehať aj brzdiť po rampe a akčný zásah bude signalizovaný v obrazovke kamery
+ Na riadenie je nutná detekcia oboch rúk, v opačnom prípade robot stojí
