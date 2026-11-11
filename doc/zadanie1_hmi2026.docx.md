### **Základné informácie**

Cieľom predmetu je naučiť sa **základy návrhu užívateľského rozhrania** pre riadenie mobilného robota. Počas práce na projekte sa stretnete s priamym riadením robota s využitím prirodzenej interakcie (vo forme gest) ako aj s tvorbou semi-autonómneho riadenia. Úlohy budete programovať na počítači, ktorý sa bude pripájať na diaľku k mikropočítaču Raspberry Pi, ktoré je umiestnené na každom robote. Raspberry Pi preposiela údaje z robota ,kamery a laserového diaľkomeru (v ďalšom texte sa môže objaviť označenie lidar, alebo len skrátene laser.) pomocou protokolu UDP (kamera je vo forme streamu cez protokol TCP). 

Na počítačoch v laboratóriu (alebo na požiadanie ak budete robiť na vlastnom notebooku) sa nachádza demo program, ktorý má v sebe urobenú základnú komunikáciu ako s robotom tak aj s lidarom a kamerou. Demo program je spravený vo vývojovom prostredí QT a jazyku C++. Ak vám tento jazyk/prostredie nevyhovuje, môžete robiť v čomkoľvek inom, ale komunikáciu a parsovanie dát si musíte spraviť samy. Váš výstup sa **nemusí podobať na demo** program (a určite by sa tak nemal správať. Je úmyselne robený tak, aby nespĺňal požiadavky na dobré HMI). 

Na cvičeniach budete mať za úlohu vypracovať **dva projekty** pozostávajúcich z čiastkových úloh. Tvorba metód HMI nemá presne stanovený výsledok, preto zadania nemajú presne stanovené ako má výsledok vyzerať, počas prednášok a cvičení sa dozviete základné obmedzenia a nároky na HMI. Zadania sú simuláciou konceptu zákazník-dodávateľ (čítaj nižšie „**Customer-Supplier Project Simulation**“). Preto bude musieť každý tím analyzovať každé zadanie a pristupovať k nemu ako k požiadavke zákazníka a následne vypracovať návrh riešenia a presnú špecifikáciu toho čo dodá. Následne táto špecifikácia prejde schvaľovaním a pre každý tím bude záväzná a podľa nej bude tím hodnotený.

Celkovo  je možné na cvičeniach získať **40 bodov** za úlohy. Body budú pridelené na základe **predvedenia fungovania riadenia/rozhrania a odovzdanej dokumentácie**. Dokumentácia musí obsahovať užívateľskú príručku (informácie o tom, ako program spustiť, čo robia jednotlivé gombíky/ aké príkazy váš program podporuje) a popis fungovania jednotlivých algoritmov (slovne, pseudo kód, vývojový diagram). Bonusová súťaž (max 5b) na poslednej prednáške prebehne vzájomné hodnotenie HMI 2\. úlohy.

Z oboch zadaní je možné získať bonusové body (max. 5 bodov) za mimoriadne kvalitné riešenie. Body je možné získať za:

1. Dizajn grafického rozhrania, ktorý bude kvalitou vynikať oproti ostatným riešeniam.  
2. Prehľadný zdrojový kód, modulárny, dodržané princípy objektovo-orientovaného programovania, jednotný coding style.  
3. Nadštandardne splnené úlohy (napr. vytvorené ďalšie využiteľné gestá, ktoré nie sú zahrnuté v požiadavkách zadania).

### **Customer–Supplier Project Simulation**

### **Projekty v rámci predmetu budú realizované formou Customer–Supplier Project Simulation, teda simulácie reálneho projektu medzi zákazníkom a dodávateľskou (vývojovou) firmou. Cieľom tejto simulácie je okrem technických a odborných znalostí rozvíjať aj schopnosť pracovať so zákazníckym zadaním, analyzovať požiadavky, komunikovať so zákazníkom a navrhovať riešenie, ktoré zodpovedá jeho potrebám.**

V rámci simulácie vystupuje **vyučujúci v úlohe zákazníka (objednávateľa)** a študenti vystupujú ako **dodávateľská/vývojová firma**. Zadanie projektu predstavuje požiadavku zákazníka na vývoj konkrétneho riešenia. Úlohou dodávateľskej firmy je túto požiadavku analyzovať, identifikovať potrebné funkčné a technické požiadavky, navrhnúť vhodné riešenie a následne ho implementovať a predviesť zákazníkovi.

Rovnako ako v reálnom zákazkovom vývoji **nemusia byť všetky požiadavky jednoznačne definované priamo v zadaní**. Dodávateľ je zodpovedný za to, aby si nejasnosti a chýbajúce informácie včas overil u zákazníka, kládol vhodné otázky a priebežne si overoval, či navrhované riešenie zodpovedá jeho očakávaniam. Samotné zadanie preto predstavuje východiskovú požiadavku zákazníka, nie nevyhnutne úplnú technickú špecifikáciu výsledného riešenia.

Počas projektu môže zákazník požiadavky **spresňovať, dopĺňať alebo meniť**, podobne ako pri reálnom vývoji na objednávku. Dodávateľ musí byť schopný na tieto zmeny reagovať, posúdiť ich vplyv na navrhované riešenie a podľa potreby upraviť svoj návrh. Komunikácia medzi zákazníkom a dodávateľom je preto prirodzenou súčasťou projektu.

Simulácia tak predstavuje zjednodušený model reálneho zákazkového projektu:

**požiadavka zákazníka → analýza požiadaviek → komunikácia a spresnenie zadania → špecifikácia riešenia → implementácia → testovanie → predvedenie a odovzdanie zákazníkovi**

### **Zadanie 1\. Tele-riadenie robota (20 bodov)**

Úlohou tele-riadenia robota je **navrhnúť také rozhranie**, kedy je operátor schopný efektívne riadiť robot bezkolízne. Na tento účel je robot vybavený viacerými senzormi a akčnými členmi. Na splnenie tejto úlohy je nutné **použiť laserový diaľkomer, kameru, detektor končatín**. Robot je nutné riadiť cez príkazy na rýchlosť kolies (prípadne polomer kružnice). Úloha je rozdelená do troch pod úloh.

#### ***1\. Užívateľské okno (5b)***

Predstavuje základné zobrazenie informácií užívateľovi. Má byť prehľadné a intuitívne. Musí obsahovať bezpečnostné prvky ako softvérový “safety stop”, zobrazovanie chybových stavov a varovaní.

1. Pripojenie na robot \- IP adresa robota musí byť nastaviteľná z GUI ako vstup od užívateľa. Za behu programu po pripojení sa nemá dať zmeniť, až po prípadnom odpojení sa od robota.  
2. Rozloženie tlačidiel musí byť vhodne ovládateľné aj na dotykovej obrazovke (prednášky č. 2).  
3. Vytvorte prepínanie dvoch odlišných dizajnov (napr. svetlý a tmavý dizajn). Pre dizajn grafického rozhrania použite vlastný *Stylesheet*. Navrhnite vhodné farebné rozloženie, ako inšpiráciu môžete použiť napr. [https\://paletton.com/](https://paletton.com/)  
4. Farby, veľkosť, tvar, signalizácia tlačidiel a varovaní musia spĺňať základné požiadavky podľa prednášky č. 2\.

#### ***2\. Fúzia lidar \- kamera (10b)***

Cieľom úlohy je zjednodušenie a sprehľadnenie informácie z týchto dvoch senzorov. 

1. Vytvorte obrazovku kamery a farebne alebo textovo vyznačte objekty, ktoré sa nachádzajú v blízkosti robota.  
2. Vytvorte obrazovku parkovacieho asistenta \- vizualizujte dáta z lidaru a upozornite užívateľa na objekty v blízkosti robota, ktoré nie sú viditeľné kamerou (pri cúvaní, otáčaní sa).

3. Vytvorte vernú vizualizáciu akčného zásahu (predikcia dráhy v priestore)

#### ***3\. Prirodzená forma riadenia (5b)***

Cieľom úlohy je použiť detektor kostry a využiť túto informáciu na riadenie robota. Vytvorte tieto základné gestá:

1.  Priame riadenie \- rukou naznačujte zmenu rýchlosti   
2. Vyvolania príkazov \- vpred, vzad, vľavo, vpravo, zastav

Body budú strhávané okrem iného aj takto:

1. Hodnotenie HMI bude pomocou kritérií kladených na prvky metódou vyvažovania HMI  
2. HMI bude zároveň hodnotené cez testovanie efektivity – na základe merania času splnenia úlohy

**Termíny pre Zadanie 1:**

- **3\. cvičenie – návrh špecifikácie**  
- **4\. cvičenie – schválená špecifikácia**  
- **8\. cvičenie – HMI pripravené na odovzdanie**