# Úkoly a nápady (zatím neimplementováno)

## Úkoly pro další vydání (Cardputer)

Schváleno uživatelem 2026-12-31. Rozsah se upřesní podle logů z první procházky
s 5 GHz přijímačem 1.1.0. Firmware XIAO ESP32-C5 se kvůli nim nemění.

- [ ] **Návrat z hledání sousedů.** Po skončení hledání (N) nechat výsledek 5 s
  na obrazovce a pak se sám vrátit na Drive/Static. Platí i pro „nikdo
  neodpověděl“ a „neodesláno“. Důvod: za jízdy nemá být nutné mačkat Esc.
  Esc dál vrací hned, nové hledání (N) odpočet zruší. Vracet se jen ze stránky
  Neighbors, ne z jiné, kam uživatel mezitím přešel.
- [ ] **Ochrana proti dvojitému stisku.** Čip klávesnice TCA8418 filtruje zákmity
  jen 50 µs a `KeyEventMapper` je nefiltruje vůbec. Doplnit filtr zákmitů 20 až
  30 ms pro všechny klávesy a po startu nebo zastavení záznamu ignorovat další
  přepnutí asi 500 ms. Zatím nebyl pozorován žádný chybný stisk, jde o prevenci.
- [ ] **Šum LoRa pásma do hlavního logu.** Dnes je jen v `/diag` (`rssi_min`,
  `rssi_max`), který se na mapu nenahrává. Přidat krátký řádek asi jednou za 10 s
  s polohou, frekvencí a úrovní šumu, jen když LoRa poslouchá. Na mapě odliší slabý
  opakovač od zarušeného místa (nápad N15 v `docs/map_backlog.md` mapperu). Stávající
  pole neměnit; název a podobu nového řádku předem dohodnout s mapovým vláknem.
  Zvýšený šum může pocházet i z Cardputeru, viz reset přijímače níže.

**Rozhodnuto nedělat:** jména opakovačů se v Cardputeru nepárují s klíči ani se na
ně nevysílají dotazy. Klíče a jména z advertů spojuje až mapa. Cílem je sběr.

## Automatický reset LoRa přijímače při zvýšeném šumu

**Stav:** jen nápad, 2026-12-24. Ve firmwaru nic z toho není.

**Co bylo vidět v `/diag/*.csv` (pochůzka, relace `3c3bbee3`):**

- Normální úroveň kanálu je kolem -112 dBm. Od 39. do 71. minuty stála kolem
  -103 dBm, i když se zařízení posunulo o více než 700 m, a nepřišel žádný paket.
- Úroveň spadla zpět ve stejném 10s řádku, ve kterém přišel první paket.
  Po každém paketu se příjem spouští znovu (`armRadioReceive()`).
- Krátké skoky o podobné velikosti (10 až 40 s, často asi po 5 minutách) jsou
  i ve statických relacích. Pakety při nich chodily dál.

**Domněnka, ne důkaz:** přijímač SX1262 zůstal na nižší citlivosti (AGC).
Jiné vysvětlení je rušení ze samotného Cardputeru nebo z věci nesené s ním.
Tichý úsek se zvýšeným šumem proto nebrat jako potvrzené místo bez pokrytí.

**Možné řešení:**

- Sledovat medián `rssi` za 15 s. Když je aspoň o 5 dB nad nejnižší úrovní
  relace, nebo 5 minut nepřijde žádný paket, přijímač resetovat.
- RadioLib 7.8.1 má `SX126x::resetAGC()` (warm sleep, kalibrace, kalibrace
  obrazu pro danou frekvenci). Rádio nechá ve standby, potom zavolat
  `armRadioReceive()`. MeshCore dělá totéž v `sx126xResetAGC()`.
- Když reset nepomůže, jde o rušení: další pokusy prodlužovat (1 až 10 minut).
- Nepřerušit rozpracovaný paket (kontrola IRQ jako v `serviceRadioHop()`).
- Počet resetů a důvod zapsat do `diag`, aby šlo ověřit, jestli pomáhají.

**Ruční zkouška předem:** při dlouhém tichu sběr zastavit a znovu spustit
mezerníkem a v `diag` porovnat `rssi_min` před tím a potom.
