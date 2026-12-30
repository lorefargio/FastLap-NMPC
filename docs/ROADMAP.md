# Roadmap `mpcc-v2`

Obiettivo: un MPCC trasferibile sulla **vettura reale**, con PACSim come banco di prova. Contesto: [REVIEW_2026-12.md](REVIEW_2026-12.md).

## Piano di intervento

Lavoro su un branch `mpcc-v2` di `min_laptime_mpc`, un commit per fase.

### Fase 0 – Setup e baseline
- `docs/REVIEW_2026-12.md` con questa review e i dati.
- `AGENTS.md` corretto e accorciato, versionato, più un `CLAUDE.md` che lo importa. Nuove regole di esecuzione; via i fatti smentiti.
- Skill in un'unica posizione, `Min_laptime_MPC/.claude/skills/`.
- `scripts/dev.sh` con `codegen | build | test | sim <pista> <giri> | battery`: unico punto d'accesso al container e unico comando da autorizzare in `.claude/settings.json`.
- Dockerfile con acados a versione fissa (template attuale 0.5.1) e `t_renderer` corretto per ARM.
- Benchmark corretto: ogni controller legge il report dalla propria cartella, stessa pista, conclusioni calcolate e non scritte a mano. Un report mancante è un errore.
- Baseline: 3 ripetizioni sulle 10 piste con centerline densa.

### Fase 1 – Core testabile
- Estrarre da `controlLoop()` (~400 righe) una classe `MpcController` senza ROS; il nodo resta un adattatore.
- Simulatore closed-loop offline che riusa `pacsim/src/VehicleModel/VehicleModelBicycle.cpp`, con ritardi 50/20 ms e controllo coni.
- gtest per spline, proiezione, larghezze, governor e mappa coppia.

### Fase 2 – Correzione dei bug
1. Spline, chiusura pista (distanza e direzione degli estremi), indice negativo.
2. Iscrizione ai landmark sempre attiva; larghezze calcolate **perpendicolarmente** sui segmenti tra coni, non come distanza dal cono più vicino, e senza il minimo di 0,9 m che nasconde le strettoie.
3. Mappa coppia fisica: `F = m·a + drag + attrito`, `T = F·r/rapporto`, 60/40 invariato, parametri in YAML.
4. Stato sterzo integrato su `control_dt`; stato iniziale propagato in avanti con i comandi già inviati.
5. Sicurezza: frenata controllata in emergenza, watchdog su TF e velocità, reset del solver, uscita se l'inizializzazione fallisce.
6. Timer sul clock ROS.

Corridoio e mappa coppia cambiano il comportamento: li valido separatamente e poi ritaro.

### Fase 3 – MPCC
- **Costo**: termine lineare di progresso su `s` (convesso) più regolarizzazione. La velocità di riferimento sparisce.
- **Curvatura e larghezze in funzione di `s`**: sviluppo al primo ordine per stadio attorno alla soluzione precedente traslata, passato come parametri.
- **Modello**: accelerazione come stato con ritardo del primo ordine; ritardi puri gestiti dalla propagazione della fase 2.
- **Vincoli su tutti gli stadi, 0 e N compresi**: ellisse di attrito con carico aerodinamico e limiti distinti per trazione e frenata; ingombro del veicolo con `e_psi` al posto del margine fisso.
- **Governor ridotto** a vincolo morbido sulla velocità terminale, così l'auto può sempre frenare oltre l'orizzonte. Via le euristiche per i tornanti (κ > 0,38).
- Pesi e limiti in `mpc_params.yaml`; geometria veicolo definita una sola volta.
- Il grip longitudinale resta limitato anche se PACSim non lo limita.

### Roadmap (fuori da questo intervento)
Modello dinamico con gomme identificate, stima online del grip, giro 1 con percezione reale, raceline offline come warm start. Servono dati della vettura: massa, curva coppia, pneumatici, log.

## Verifica

| Fase | Criterio |
|---|---|
| 0 | Tempi storici riprodotti entro ±0,1 s; coni su FSG23 riprodotti |
| 1 | Test verdi; il nodo rifattorizzato dà gli stessi tempi della baseline; simulatore offline entro il 3% da PACSim |
| 2 | Accelerazione reale/comandata tra 0,9 e 1,1; **0 coni** su FSE23, FSG21, FSI24, FSG23; l'auto si ferma con TF interrotta |
| 3 | 0 coni sulle 10 piste per 3 ripetizioni; tempo non peggiore della fase 2; p99 del ciclo < 5 ms e nessuno oltre 10 ms |
| 3, robustezza (offline) | 0 coni con grip −15%, massa ±10%, ritardi +20 ms, rumore di stato |

- Metro di giudizio: il report ufficiale PACSim, mai i soli log del controller.
- FSE22, FSG19, FSO20, FSS22 V1 e V2 restano fuori dalla taratura e servono solo da controllo.
- Se un criterio non passa, lo riporto con i dati prima di procedere.

## Catena completa: percezione → SLAM → planner → MPC

Secondo intervento (dicembre 2026): l'MPC non riceve più pista, posa e velocità esatte. Il planner (`../cone_track_planner`) costruisce la pista dai coni visti, lo SLAM stima posa e velocità. Interfacce e passi verso l'auto: [VEHICLE.md](VEHICLE.md).

Giro 1 / giro 2 [s], PACSim, 2 giri. SLAM: media di 3 ripetizioni. **0 coni in tutte le 50 run.**

| Pista | Dati esatti | Percezione simulata, posa esatta | Catena con SLAM |
|---|---|---|---|
| FSE23 | 19,71 / 19,43 | 22,13 / 19,33 | 38,51 / 19,58 |
| FSG21 | 16,76 / 16,29 | 18,89 / 16,27 | 41,62 / 16,60 |
| FSI24 | 26,37 / 25,48 | 31,45 / 25,47 | 71,26 / 26,50 |
| FSG23 | 25,11 / 24,48 | 28,00 / 24,42 | 58,92 / 25,48 |
| FSCZ24 | 21,89 / 21,49 | 25,24 / 21,46 | 50,86 / 21,85 |
| FSE22 (controllo) | 14,75 / 14,53 | 16,12 / 14,49 | 25,96 / 14,88 |
| FSG19 (controllo) | 20,72 / 20,06 | 24,21 / 20,04 | 56,98 / 20,47 |
| FSO20 (controllo) | 28,82 / 27,93 | 33,29 / 27,93 | 72,37 / 28,67 |
| FSS22_V1 (controllo) | 17,70 / 17,32 | 23,91 / 17,32 | 38,86 / 17,43 |
| FSS22_V2 (controllo) | 11,76 / 11,48 | 12,73 / 11,48 | 21,07 / 11,64 |

- **Giro 2:** con lo SLAM costa il 2,3% rispetto ai dati esatti.
- **Giro 1:** è molto più lento perché qui si usano solo coni entro 15 m.
- **Fuori pista:** 1 segnalazione di PACSim su 50 run (FSS22_V1), falso positivo: l'auto era a 2,3 m dai coni di entrambi i lati.

### Due SLAM diversi, coni fino a 25 m

La catena funziona con due SLAM, un EKF e una graph SLAM, scelti con `--chain`: planner e MPC sono gli stessi. Sono codice privato e non fanno parte di questa repo. PACSim, 10 piste x 3, 2 giri: **30 run chiuse su 30 e 0 coni in ogni riga.**

| | Somma giri 1 | Somma giri 2 |
|---|---|---|
| Dati esatti | 206,0 s | 200,9 s |
| Catena completa, coni fino a 15 m | 383,3 s | 202,8 s |
| Catena completa, coni fino a 25 m | 250,8 s | 201,5 s |

Le due righe della catena sono con la graph SLAM. I 25 m valgono se il LiDAR vero vede così lontano.

### Guasti

Catena con SLAM, 5 piste di taratura, `scripts/dev.sh faults`. **Nessuna uscita di pista in 55 run.** Prove ripetute dopo le ultime correzioni al planner: vedi [sotto](#il-planner-perdeva-lauto).

| Guasto | Giri completati | Coni | Negli altri casi |
|---|---|---|---|
| Percezione assente 0,5 s ogni 15 s | 5/5 | 0 | |
| Percezione assente 2 s ogni 15 s | 20/20 | 1 | |
| Coni falsi | 5/5 | 0 | |
| Salto di posa di 0,5 m | 5/5 | 0 | |
| Errore temporaneo di posa | 5/5 | 0 | |
| SLAM fermo | 0/5 | 0 | arresto, come voluto |
| Un cono mancante in curva | 4/5 | 0 | arresto a fine pista nota |
| Due coni mancanti in curva | 3/5 | 0 | arresto a fine pista nota |

Difetti trovati da queste prove e corretti:
- **Arresto a sterzo fermo.** Perdendo lo stato in velocità l'auto usciva. Ora frena seguendo la pista con la posa prevista: offline gli arresti che toccano coni passano da 42 a 18 su 80.
- **Scorciatoie del planner.** Univa due tratti vicini, scavalcando più coni mancanti o usando coni di destra come coni di sinistra. Ora un buco oltre 9 m chiude la pista nota, e un cono di colore certo non cambia lato (poi diventato un costo: [Quanto serve il colore dei coni](#quanto-serve-il-colore-dei-coni)).
- **Velocità piena senza vedere coni.** Con la percezione assente per 2 s prendeva un cono in 3 run su 15. Ora dopo 0,5 s la velocità ammessa scende di 6 m/s al secondo; quelle interruzioni costano 2-5 s al giro 2.
- **Auto che non ripartiva.** Da ferma l'MPC ricordava l'ultima frenata e rimandava sempre la partenza.

### Criteri

| Criterio | Esito |
|---|---|
| Fase 1: giro chiuso ovunque | Sì, 40 run offline su 40 |
| Fase 1: bordi mai scambiati | **No**, alla lettera: durante il giro 1 un cono (due in 2 run) finisce per un momento sul lato sbagliato, quasi sempre in fondo alla pista nota. A meno di 15 m dall'auto in 6 run su 40, nessuna con coni toccati |
| Fase 1: centerline entro 0,20 m | **No**: 90% dei punti entro 0,13-0,34 m secondo la pista. Nessun effetto sulla guida: la centerline è solo l'asse di coordinate |
| Fase 2: 0 coni, 10 piste x 3 | Sì; sulla versione finale ripetuta una volta per pista |
| Fase 3: 0 coni sulle 10 piste | Sì, 30 run su 30 |
| Fase 4: nessuna uscita, arresto a fine pista nota | Sì |
| Ciclo MPC p99 < 5 ms, planner < 20 ms | Sì: 4,6 ms e 8,6 ms, ma con altri programmi su 9 dei 12 core. In quelle run 7 cicli hanno superato i 10 ms. A Mac scarico, prima delle ultime correzioni: 1,8 ms |

### Limiti noti

- **Coni mancanti di fila.** Offline, 20 run per caso: con uno completa 16 volte, con due 5, con tre 2; altrimenti si ferma. Con tre, in una run (FSI24) tocca due coni.
- **Deriva senza coni.** Con la percezione assente per 2 s, una run su FSCZ24 è uscita prendendo 8 coni: posa sbagliata di 1 m e 3°, a 18 m/s, mentre si chiudeva il giro. Non si è ripetuta nelle 20 successive. Il rallentamento la riduce, non la elimina. Con una deriva d'angolo di 1,5 °/s, più severa di PACSim, 23 run offline su 60 toccano coni (36 senza rallentamento). Passo successivo: tenere l'auto al centro mentre non vede.
- **Percezione ottimista.** PACSim usa un rumore di 2 cm e un seme fisso. Offline, con il doppio di rilevazioni mancate, rumore triplo, coni falsi, senza colori o con grip -15%: 50 run su 50 senza coni.

**Prossimi passi**: watchdog esterno, dati della vettura per identificare modello e grip. In ordine in [VEHICLE.md](VEHICLE.md).

## Il planner perdeva l'auto

Nella validazione degli attuatori una run su 30 (FSS22_V1, giro 1) si era fermata: la nuova pista finiva 17 m dietro l'auto. Una prima correzione non bastava: 4 run su 18 su quella pista si fermavano ancora, sempre senza coni. Le run ora possono registrare ciò che il planner riceve (`run_sim.py --trace-planner`) e si rigiocano senza ROS con `replay_planner` (README di `cone_track_planner`).

| Causa | Correzione |
|---|---|
| Un cono del cronometraggio, senza colore, scambiato alcune volte di fila per uno di destra: "certo", tagliava la strada | Il colore conta solo se almeno metà degli avvistamenti concorda |
| Un cono visto 3 volte usciva dalla mappa dopo pochi mancati avvistamenti, anche se accanto all'auto | Un cono accettato si perde solo dopo 10 mancati avvistamenti, oltre l'80% del totale; quelli già superati restano nella pista |
| Veniva pubblicata una pista che finiva dietro l'auto, o portava altrove | Viene rifiutata: resta quella di prima e l'auto si ferma alla sua fine, sterzando |
| A giro chiuso ogni cono sparito toglieva un pezzo di pista, se il giro non si ricomponeva (mai visto in PACSim) | I coni spariti restano dove erano |

| Prova | Prima | Ora |
|---|---|---|
| PACSim, FSS22_V1, giro 1 completato | 14/18 (prima correzione) | 18/18 |
| PACSim, 10 piste x 3, catena con SLAM e attuatori | 28/30, 0 coni | 30/30, 0 coni |
| Percezione assente 2 s, 5 piste x 4 | - | 20/20, 1 cono, 0 uscite |
| Altri guasti della catena, 35 run | - | 1 cono (errore di posa, FSG23), 0 uscite; 3 arresti per coni mancanti, 5 per SLAM fermo |
| Rigioco di 10 piste x 20, rumore 2 cm e 1% dei coni mancanti a ogni aggiornamento: auto senza pista | FSO20: 20/20 | 0/200 |
| Offline, 12 condizioni x 40 run | - | 0 coni |

Offline, quando i coni mancano davvero, l'auto si ferma ancora: con uno completa 29 run su 40, con due di fila 13. Ciclo MPC, una simulazione alla volta: p99 1,9 ms, massimo 6,5 ms, nessun ciclo oltre 10 ms. Il simulatore offline ora scambia anche il colore dei coni del cronometraggio, come PACSim.

## Quanto serve il colore dei coni

Non è deciso se l'auto vera avrà il colore dei coni, quindi il planner è stato provato in tre casi: colore come in PACSim, assente, spesso sbagliato (20% di scambi casuali più 3% di coni sempre sbagliati: ipotesi, non misure). **Il colore non serve, purché quello sbagliato non sia vincolante.** Tabelle complete e limiti nel README di `cone_track_planner`.

PACSim, catena completa, coni fino a 25 m, 10 piste x 3. Run chiuse / coni toccati:

| Colore | Prima | Ora | Somma giri 1 / 2 ora |
|---|---|---|---|
| Come in PACSim | 35 su 35 / 0 | 30 su 30 / 0 | 251,0 / 201,6 s |
| Assente | 28 su 30 / 6 | 30 su 30 / 0 | 250,3 / 201,8 s |
| Spesso sbagliato | 16 su 30 / 44 | 29 su 30 / 1 | 252,6 / 201,6 s |

Una run senza colore (FSE22) era `HOST_OVERLOAD`: conta la ripetizione, anch'essa a 0 coni. L'unica fallita è su FSS22_V1.

| Causa | Correzione |
|---|---|
| Senza colore il giro si chiudeva tra due tratti vicini: 138 m invece di 237 su FSE23 | Il giro non si chiude se lascia fuori almeno 10 m di pista già riconosciuta |
| Un giro chiuso sbagliato poteva sostituire quello giusto | Una nuova versione che perde più di 3 coni ancora in mappa viene rifiutata |
| Un cono di colore sempre sbagliato sbarrava la strada: era vietato metterlo sull'altro lato | Il colore certo costa (`w_sure`), non vieta |

- **Guasti** (`dev.sh faults`, 40 run): come prima delle correzioni. 1 cono con due coni mancanti, nessuna uscita.
- **Compromesso:** con il colore e due coni mancanti, una run offline su 100 (FSE23) ora tocca 2 coni prima di fermarsi; prima si fermava senza toccarli.
- **Strumenti:** `dev.sh colours` (offline), `--fault no_colour bad_colour` (PACSim).

## Livello attuatori: motori posteriori e freno idraulico

Terzo intervento (dicembre 2026). L'MPC invia la forza pianificata e `../min_laptime_actuators` la divide, 60/40 sul totale. **Ritardi, limiti e brake balance (75%) sono ipotesi**: il risultato utile non è il tempo, ma quanto il freno può essere diverso dal previsto.

### PACSim, 10 piste

| | Senza attuatori | Con attuatori |
|---|---|---|
| Dati esatti, somma dei giri 2 | 198,4 s, 0 coni | 198,6 s, 0 coni |
| Catena con SLAM, 3 ripetizioni | 203,1 s, 0 coni, 30/30 | 202,8 s, 0 coni, **29/30**; con il planner corretto 203,5 s, 0 coni, 30/30 |
| Quota anteriore minima, oltre 200 N | - | 0,589 |
| Ciclo MPC p99 / ripartitore, massimo | - | 1,7 ms / 0,02 ms |

Una versione precedente del ripartitore aveva completato 30 run su 30.

### Quanto può essere diverso il freno (offline, 10 piste, somma dei giri 2)

| Caso | Tempo [s] | Coni |
|---|---|---|
| Come previsto (40 ms + 60 ms) | 198,5 | 0 |
| Ritardo in più, imprevisto: 80 / 120 / 160 / 200 ms | 198,5 / 198,7 / 199,0 / 199,6 | 0 |
| Forza -20%, visibile dalla pressione | 198,6 | 0 |
| Forza -20%, non visibile (pastiglie) | 200,3 | 0 |
| Forza -20%, ritardo +40 ms, risposta +60 ms | 198,8 | 0 |
| Senza rigenerazione | 198,7 | 0 |
| Grip -15%, ritardo +40 ms, pastiglie -20% | 205,5 | 2 |

Un freno molto lento ma noto (250 ms + 100 ms) costa 0,3 s sulle 10 piste; se l'MPC non lo conosce, 7 s. **Requisito per chi progetta il freno: ritardo noto e ripetibile, prima che breve.**

Con grip -15%, massa +10%, ritardo e rumore insieme, 60 run: 18 coni con attuatori ideali, 30 con il freno, 51 se l'MPC non ne conosce il ritardo.

### Guasti (PACSim, 5 piste, dati esatti e catena con SLAM)

| Guasto | Esito | Coni in 10 run | Uscite |
|---|---|---|---|
| Rigenerazione assente | 10 su 10 completano | 0 | 0 |
| Forza del freno -20% / +20% | 20 su 20 completano | 0 | 0 |
| Freno a metà | arresto | 0 | 0 |
| Freno assente | arresto con i soli motori: 44-51 m da 21 m/s, 8-9 m da 6,5 m/s | 5 | 0 |
| MPC morto in curva | arresto a sterzo fermo: 6-9 m da 7-11 m/s | 0 | 0 |
| MPC morto in rettilineo | arresto a sterzo fermo: 13-46 m da 12-25 m/s | 9 | 5 |

- **Senza freno idraulico gli spazi sono ottimistici.** Le gomme posteriori dovrebbero avere aderenza 1,2-1,6, e PACSim non simula il bloccaggio.
- **Il ripartitore non sostituisce l'EBS.** A sterzo fermo, da velocità alta, l'auto esce.

### Difetti trovati da queste prove e corretti

- **Freno a metà non riconosciuto:** l'auto continuava a correre e prendeva fino a 5 coni. Ora si confronta l'impulso misurato con quello chiesto, che un ritardo non altera.
- **Freno debole:** la forza mancante ora viene chiesta in più, fino al 30%.
- **Posteriore più carico durante il rilascio:** la quota anteriore scendeva a 0,56 per 45 ms.

### Limiti noti

- **Il 60/40 da rivedere.** In frenata l'aderenza richiesta (99%, baricentro a 0,28 m ipotizzato) arriva a 1,11 dietro e 1,09 davanti. Dettagli in [VEHICLE.md](VEHICLE.md).

## Aderenza dell'asse posteriore

Dicembre 2026. In frenata il posteriore si scarica: con aderenza ridotta l'MPC mandava l'auto in testacoda, perché la sua ellisse guarda l'auto intera. Due aggiunte, utili solo insieme ([THEORY.md](THEORY.md), sezioni 1 e 3):

- **Ellisse dell'asse posteriore** con trasferimento di carico: `cg_height`, `aero_front`, `mu_rear_lat`, `mu_rear_lon`.
- **Imbardata in eccesso misurata**, portata nella previsione: `yaw_excess_filter`, `yaw_excess_hold`. Senza, il modello non sa che il posteriore scivola e non vede il limite superato.

**PACSim con trasferimento di carico** (ricostruito da noi, con una vettura diversa, 10 piste x 3, run chiuse / coni / somma dei giri 2):

| | Aderenza nominale | Aderenza -15% |
|---|---|---|
| Prima | 30/30 / 0 / 200,5 s | 12/30 / 58 / - |
| Dopo | 30/30 / 0 / 207,6 s | **30/30 / 0** / 208,9 s |

**Quanto conta ogni pezzo** (offline, stessa vettura, 10 piste con e senza rumore, aderenza -15%): prima 7/20 e 48 coni; solo l'ellisse 7/20 e 45; tutte e due 20/20 e 0. Solo l'imbardata in eccesso, sulle 5 piste di taratura: 10/10 e 5 coni.

**Vettura di default, PACSim:** 0 coni su 10 piste, somma dei giri 2 da 198,4 a 200,9 s; 0 coni su 5 piste con lo SLAM. Ciclo, una simulazione alla volta: p99 1,3 ms, massimo 7,5 ms.

### Limiti noti
- **Aderenza -20%:** offline si chiudono 7 piste su 10, a -25% 4 su 10. L'aderenza va comunque misurata.
- **Aderenza -15% con massa +10% o ritardi +20 ms:** offline 10/10 run chiuse, ma con 3 e 2 coni.
- **PACSim non limita le gomme in senso longitudinale.** Con aderenza -15% il posteriore chiederebbe fino al 10% più di quanto c'è (p99): sull'auto vera parte del margine potrebbe mancare.
- `cg_height` è un'ipotesi (0,28 m di default; 0,21 m nella vettura di prova). `terminal_decel` e `emergency_decel` non guardano ancora l'asse posteriore.
- Provato e scartato: l'accelerazione d'imbardata nella forza del posteriore. Il solver la sfrutta sterzando di scatto e i testacoda aumentano.

## Risultati delle fasi 0-3

Giro 2 [s] / coni, PACSim, 2 giri. Fasi 2 e 3: 3 ripetizioni, uguali entro 0,03 s.

| Pista | Baseline `45d01b5` | Fase 2 | Fase 3 (MPCC) |
|---|---|---|---|
| FSE23 | 20,93 / 0 | 20,07 / 0 | 19,42 / 0 |
| FSG21 | 17,47 / 1 | 16,44 / 0 | 16,28 / 0 |
| FSI24 | 29,06 / 0 | 27,76 / 0 | 25,47 / 0 |
| FSG23 | 26,75 / 7-8 | 25,58 / 0 | 24,47 / 0 |
| FSCZ24 | 22,10 / 3 | 21,65 / 0 | 21,49 / 0 |
| FSE22 (controllo) | 15,84 / 0 | 14,96 / 0 | 14,54 / 0 |
| FSG19 (controllo) | 21,75 / 0 | 20,71 / 0 | 20,04 / 0 |
| FSO20 (controllo) | 29,25 / 2-3 | 28,36 / 0 | 27,93 / 0 |
| FSS22_V1 (controllo) | 18,93 / 0 | 18,50 / 0 | 17,32 / 0 |
| FSS22_V2 (controllo) | 12,18 / 0 | 11,69 / 0 | 11,48 / 0 |

### Fase 3

**Latenza**, una simulazione alla volta su FSE23 e FSG23: p99 2,5 ms, massimo 7,9 ms.

**Robustezza** (offline, somma dei giri 2 / coni sulle 10 piste):

| Scenario | Fase 2 | Fase 3 |
|---|---|---|
| nominale | 205,8 / 0 | 198,4 / 0 |
| grip -15% | 214,6 / 15 | 203,3 / 0 |
| massa +10% | 207,5 / 0 | 202,7 / 0 |
| massa -10% | 204,2 / 0 | 196,7 / 0 |
| ritardi +20 ms | 207,4 / 0 | 198,6 / 0 |
| rumore di stato | 206,3 / 0 | 199,1 / 0 |
| tutto insieme (fuori criterio) | 220,4 / 21 | 209,5 / 3 |

**Sensibilità** (offline, nominale 198,4 s, sempre 0 coni): `max_jerk` 9 invece di 25: 199,2. `mu_brake` 0,6: 199,2. `max_accel` 6: 198,1. `mu_lat` 1,1: 195,0. Il tempo dipende quasi solo dal grip laterale ammesso.

**Differenze rispetto al piano**
- L'accelerazione è uno stato comandato dal jerk, non un ritardo del primo ordine: un solo limite copre la salita di coppia e di freno.
- Allo stadio 0 non ci sono vincoli: lo stato iniziale è misurato, non c'è nulla da decidere.
- Il corridoio è eroso sulla distanza tra due stadi: un cono isolato che sporge (FSG23, s = 251 m) cadeva tra uno e l'altro.
- L'orizzonte passa da 30 a 40 stadi (2 s).
- `max_jerk` è 25 in entrambi i versi; prima la salita di coppia era limitata a 9.

**Corretto anche**: su pista aperta la distanza d'arresto ignorava il tempo di salita della frenata e l'auto superava la fine di circa 2 m.


### Fase 2

**Quanto conta ogni correzione** (offline, 10 piste, somma dei giri 2 e coni): tutto attivo 205,8 s / 0; senza corridoio dai coni 206,0 / 4 (203,9 / 6 con il margine vecchio); senza scorrimento e ritardo d'imbardata nel modello 225,3 / 74. Portare `max_accel` a 6 vale 1,2 s in totale, a 7,9 (il valore reale di prima) 1,8 s.

**Robustezza della fase 2** (offline, coni sulle 10 piste): massa ±10% 0, ritardi +20 ms 0, rumore di stato 0, grip -15% **15**.

**Differenza rispetto al piano**: scorrimento posteriore, sottosterzo e ritardo d'imbardata erano previsti fuori ambito, con il modello dinamico. Senza di essi, tolto l'errore di scala sullo sterzo, l'auto oscillava con qualunque peso (17 coni nel caso migliore), quindi sono entrati nella fase 2 come tre parametri identificabili.
