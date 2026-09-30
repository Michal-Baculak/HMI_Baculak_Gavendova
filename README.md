# 1. Užívateľské okno
## Pripojenie na robot
Prvá obrazovka slúži na zadanie IP adresy od užívateľa, až po zadaní adresy dochádza k prepnutiu na hlavnú obrazovku.

## Hlavná obrazovka

# 2. Fúzia lidar - kamera
## Obrazovka kamery a parkovacieho asistenta

# 3. Prirodzená forma riadenia 

## Základné pravidlá ovládania:
Rozlišujeme dva režimy pohybu:
1. režim priameho ovládania rýchlosti
2. režim ovládania príkazmi

Pre režim priameho ovládania rýchlosti je potrebná detegovateľnosť oboch rúk kamerou. Pravá ruka ovláda lineárnu rýchlosť, ľavá angulárnu rýchlosť. Dlaň značí STOP v danej osi pohybu, pre pohyb je potrebné gesto päste. Prechodom z otvorenej dlane do zovretej päste sa ukladá pozícia ruky a jej horizontálnym/vertikálnym posunom voči tomuto bodu sa nastavuje amplitúda rýchlosti. Otvorením ruky sa robot v danej osi zastaví. Pravá ruka indikuje lineárnu rýchlosť vertikálnym pohybom voči počiatku, ľavá ruka indikuje uhlovú rýchlosť horizontálnym pohybom voči počiatku. Ak počas pohybu jedna alebo obe ruky opustia záber kamery, dôjde k zastaveniu pohybu. 

Režim ovládania príkazmi (vpred/vzad/...) je aktívny v prípade, že je detegovaná iba jedna ruka. V základnej polohe s otvorenou dlaňou prikazujeme zastavenie. Pre spustenie gesta zovrieme ruku v päsť, čím sa uloží počiatočná poloha dlane a následný príkaz závisí od pohybu päste po aktivačný prah - ak pohneme v smere doprava, vysielame povel pre otáčanie vpravo, ak v smere hore, je to povel dopredu a tak podobne. Pre pokračovanie pohybu je potrebné, aby päsť ostala viditeľná a zovretá. Ak počas pohybu dôjde k zmene počtu videteľných rúk, dôjde k zastaveniu pohybu.

## Ukážka príkazov
### Režim priameho ovládania rýchlosti
1. STOP

Začíname z pozície s otvorenými oboma dlaňami. Pri tomto geste je rýchlosť robota vynulovaná.
![alt text](doc/assets/image-1.png)

2. Ovládanie lineárnej rýchlosti

Zovrieme otvorenú pravú dlaň v päsť - táto poloha slúži ako referenčný bod.
![alt text](doc/assets/image-2.png).
Vertikálnym pohybom ruky okolo referenčného bodu nastavujeme veľkosť lineárnej rýchlosti - pohybom nahor nastavujeme kladnú rýchlosť, nadol zápornú.
![alt text](doc/assets/image-3.png)
Opätovným otvorením pravej päste vynulujeme lineárnu rýchlosť.

3. ovládanie uhlovej rýchlosti

Začíname zovretím ľavej dlane v päsť. Rovnako ako pri ovládaní lineárnej zložky pohybu týmto dôjde k nastaveniu referenčného bodu, okolo ktorého pohybom rukou nastavujeme veľkosť angulárnej rýchlosti.

![alt text](doc/assets/image-4.png)

Následne okolo referenčného bodu horizontálnym vychýlením nastavujeme veľkosť angulárnej rýchlosti. 
![alt text](doc/assets/image-5.png)
Vychýlením vpravo nastavujeme točenie v smere hodinových ručičiek, vľavo zas rotáciu v protismere hodinových ručičiek. 

Uvoľnením päste vynulujeme angulárnu rýchlosť. Lineárnu a angulárnu rýchlosť možno ovládať nezávisle, pokiaľ sú obe ruky viditeľné na kamere. 
![alt text](doc/assets/image-6.png)

### Ovládanie príkazmi

Pre ovládanie príkazmi musí byť na kamere viditeľná iba jedna ruka. Opäť začíname z polohy s otvorenou dlaňou, ktorá vždy vynuluje rýchlosť robota.

![alt text](doc/assets/image-7.png)

Pre vyslanie príkazu najprv zovrieme dlaň v päsť, čím sa stanoví počiatočná poloha dlane v geste. 

![alt text](doc/assets/image-8.png)

Pohybom na jednu zo štyroch strán vyšleme jeden z príslušných príkazov - pohyb vpred/vzad alebo rotácia v smere/protismere hod. ručičiek.

![alt text](doc/assets/image-9.png)
(Pohyb zovretou päsťou nahor - gesto pre pohyb vpred)

![alt text](doc/assets/image-10.png)
(Pohyb zovretou päsťou vľavo - gesto pre rotáciu v protismere hodinových ručičiek)

![alt text](doc/assets/image-11.png)
(crip killer)

![alt text](doc/assets/image-12.png)
(FU2)

![alt text](doc/assets/image-13.png)
(Emergency stop)

![alt text](doc/assets/image-14.png)
(Priateľ na telefóne)
