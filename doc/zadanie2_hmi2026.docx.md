### **Úloha 2 Supervízne riadenie (celkovo 20b)**

Supervízne riadenie je vhodné v prípadoch, keď robot funguje autonómne a úlohou operátora je pre robot plánovať misiu, prípadne analyzovať, ako sa robot počas vykonávania tejto misie správa. Predpokladom pre splnenie úlohy je, že robot je schopný jazdiť na zadané body a v prípade **prekážky na trase zastaví**. Misia pozostáva z *n* prejazdových a operačných bodov, ktoré volí operátor. Cieľom prvej časti bude vytvoriť rozhranie na tvorbu misie. Druhá časť je zameraná na ***Schopnosť záznamu a prehrávanie priebehu misie*** a v tretia časť je zameraná na autonómnu činnosť počas behu misie- ***Vyhľadávanie objektu počas priebehu misie.*** 

Zadania sú simuláciou konceptu zákazník-dodávateľ (viď dokument k zadaniu 1: „**Customer-Supplier Project Simulation**“). Preto bude musieť každý tím analyzovať každé zadanie a pristupovať k nemu ako k požiadavke zákazníka a následne vypracovať návrh riešenia a presnú špecifikáciu toho čo dodá. Následne táto špecifikácia prejde schvaľovaním a pre každý tím bude záväzná a podľa nej bude tím hodnotený.

#### ***1\. Užívateľské okno (8b)***

Predstavuje základné zobrazenie informácií užívateľovi. Má byť prehľadné a intuitívne. Musí obsahovať bezpečnostné prvky ako safety stop, zobrazovanie chybových stavov a varovaní. V tomto okne má operátor možnosť zadávať robotu misiu na známej mape. 

1. Zachovajte nároky na užívateľské okno z úlohy č. 1\.  
2. Editor plánovania misie   
   1. Načítanie súboru s mapou a zobrazenie v užívateľskom okne.  
   2. Aktuálna poloha robota musí byť vyznačená na mape.  
   3. Možnosť zadať body operácie (1 až n) a vyznačenie trasy od aktuálnej polohy robota cez všetky body operácie. Trasa môže byť nájdená algoritmom alebo spojená priamo, avšak ak je v kolízií, musí byť kolízia vyznačená a nemôže sa dať vykonať.   
   4. Pridávanie a modifikovanie prejazdových bodov. Ošetrite vloženie bodu do kolízie (napr. do steny).  
   5. V operačnom bode, robot musí vykonať nejakú úlohu   
3. Zobrazovanie alarmov   
   1. stav batérie  
   2. prekážka v misií  
   3. Robot je mimo misie (napr. detekcia zmeny mapy)

      

#### ***2\. Schopnosť záznamu a prehrávanie priebehu misie (6b)***

Cieľom úlohy je navrhnúť systém ukladania priebehu vykonanej misie. Zároveň je nutné navrhnúť spôsob ako si môže operátor tento priebeh pozrieť a ovládať sledovanie tohto záznamu.

Dôležité časti:

* nahrávanie musí obsahovať údaje z odometrie a lokalizačného systému (AMCL), polohy robota vzhľadom na počiatočný súradnicový systém, lidaru a kamery synchronizovaný v čase.  
* počas prehrávania sa dáta a robot musí zobrazovať v užívateľskom okne.

#### ***3\. Vyhľadávanie objektu počas priebehu misie (6b)***

Cieľom úlohy je navrhnúť systém, ktorý bude počas misie hľadať stanovený objekt a v prípade jeho nájdenia, má operátora upozorniť, kde sa daný objekt nachádza.

Dôležité časti:

* Detekcia objektu v obraze kamery a automatické uloženie fotografie  
* Vykreslenie objektu v mape užívateľského okna.

4\. **Bonus (2b)** \- Po skončení misie zaparkovať robot do dokovacej stanice

**Termíny pre Zadanie 2:**

- **7\. cvičenie – návrh špecifikácie**  
- **8\. cvičenie – schválená špecifikácia**  
- **12\. cvičenie – HMI pripravené na odovzdanie**

## 