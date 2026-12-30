# Verso la vettura reale

Cosa serve all'MPC per girare sull'auto, da dove arriva ogni dato e in che ordine provarlo. Risultati in simulazione: [ROADMAP.md](ROADMAP.md).

## Che traiettoria riceve l'MPC

Nessuna traiettoria da inseguire: né linea di gara né profilo di velocità. Riceve **la pista come la si conosce finora**, e linea e velocità le sceglie l'ottimizzatore.

```
LiDAR/camere ─ coni ─┬─► SLAM ─ coni in mappa, posa, velocità ────────────┐
IMU ─────────────────┘                                                    ├─► planner ─ pista ─► MPC ─ sterzo, coppie
                     └──────────── colore dei coni ───────────────────────┘        posa, velocità ──┘
```

| Messaggio | Topic | Contenuto | Chi lo produce |
|---|---|---|---|
| `min_laptime_msgs/TrackEstimate` | `/planner/track` | centerline (solo asse di coordinate), coni di sinistra e destra ordinati, giro aperto o chiuso | `cone_track_planner` |
| `std_msgs/Header` | `/planner/cones_seen` | ora dell'ultima scansione con almeno due coni già noti; se smette, l'auto rallenta fino a fermarsi | `cone_track_planner` |
| `nav_msgs/Odometry` | `/ekf/odometry` o `/pose_estimate`, 200 Hz | posa in `map`; `vx`, `vy`, velocità d'imbardata **nel telaio dell'auto** | SLAM |
| `min_laptime_msgs/DriveCommand` | `/mpc/drive_command`, 100 Hz | forza voluta adesso e nei prossimi 0,3 s abbondanti, velocità | MPC |
| `min_laptime_msgs/ActuatorCommand` | `/actuators/command`, 100 Hz | coppia di ciascun motore posteriore, forza del freno idraulico | `min_laptime_actuators` |
| `min_laptime_msgs/ActuatorState` | `/actuators/state` | forza del freno misurata dalla pressione, rigenerazione disponibile | auto |
| `visualization_msgs/MarkerArray` | `/ekf/map_cones`, 10 Hz, o `/cones_estimate`, 20 Hz | coni in mappa, indice stabile, senza colore | SLAM |

Regole da rispettare:
- Posa, velocità e coni devono venire **dalla stessa stima**. Conta l'errore rispetto ai coni, non quello sulla mappa: in simulazione la posa deriva di oltre 2 m senza conseguenze, perché i coni derivano con lei.
- `header.stamp` è l'istante della misura, non quello di pubblicazione. L'MPC compensa il ritardo. Se lo stato è più vecchio di `state_timeout` (0,1 s) frena seguendo la pista con la posa prevista dal modello; oltre `state_lost_timeout` (0,5 s) l'arresto è definitivo.
- Il riferimento è il baricentro, x avanti, y a sinistra.

Nel giro 1 la pista cresce sotto le ruote. A ogni aggiornamento la soluzione precedente viene riproiettata sul nuovo asse, quindi il comando non fa scatti. La velocità è sempre tale da fermarsi entro l'ultimo cono noto. Finché il giro non è chiuso si usa solo una parte del grip (`exploration_grip`, `exploration_speed`).

## Cosa manca, in ordine

1. **Attuatori.** Il livello che divide la forza tra motori posteriori e freno idraulico c'è (`../min_laptime_actuators`), ma **tutti i suoi valori sono ipotesi**. Mancano le misure qui sotto e il collegamento ai messaggi dell'auto: `motor_torque` agli inverter, `brake_force` convertita in pressione, e il ritorno della pressione misurata.
2. **Sicurezza.** Se il processo dell'MPC muore, il ripartitore frena, ma a sterzo fermo: in simulazione, da un rettilineo veloce, esce 5 volte su 10. Se muore anche lui, nessuno frena. Serve un watchdog esterno collegato all'EBS, più stati AS, via libera e fine missione. Serve anche una stima di riserva da IMU e ruote: se lo SLAM si ferma ad alta velocità, la sola previsione del modello non basta sempre a restare in pista.
3. **Nodi senza PACSim.** I nodi usano ancora `pacsim/msg` per rilevazioni, sterzo e coppie. Vanno sostituiti con i messaggi dell'auto; i nuclei (`MpcController`, `TrackPlanner`) non dipendono né da ROS né da PACSim.
4. **Computer di bordo.** Ricompilare acados per la sua CPU e misurare il p99 con SLAM e percezione attivi.
5. **Identificazione.** Log con un pilota (IMU, sterzo, ruote, coppie, pressione freni), poi `scripts/identify_model.py`: ritardi, rapporto di sterzo, sottosterzo, ritardo d'imbardata, coppia → accelerazione. Il grip (`mu_lat`, `mu_drive`, `mu_brake`, `mu_rear_lat`, `mu_rear_lon`) si misura, non si copia dalla simulazione.

## Misure per gli attuatori

| Misura | Parametro | Perché conta |
|---|---|---|
| Comando → pressione: ritardo, salita, rilascio | `brake_delay`, `brake_lag` | L'MPC anticipa il freno di quel tempo. Non serve che sia piccolo, serve che sia **noto** |
| Pressione → forza per asse | conversione di `brake_force` | Un errore del 20% è tollerato. Quello che si vede dalla pressione viene compensato; l'attrito delle pastiglie no |
| Pressione minima a cui le pastiglie toccano | `brake_min_force` | Sotto, l'auto rilascia soltanto |
| Brake balance: valore e campo di regolazione | `brake_balance` | A 60% la rigenerazione deve essere zero; a 75% è il 20% della frenata |
| Altezza del baricentro, carico sui due assi | - | Dice se il 60/40 è giusto: vedi sotto. È anche `cg_height`, da cui dipende il limite del posteriore |
| Limiti di rigenerazione di inverter e batteria | `max_regen_torque`, `max_regen_power` | Quello che i motori non prendono va al freno, e il bilanciamento si sposta in avanti |
| Regolamento: rigenerazione a bassa velocità, potenza, impianto autonomo | `min_regen_speed`, `max_drive_power` | Da verificare sul testo della gara |

**Da rivedere con questi dati: il 60/40.** Con il baricentro a 0,25-0,30 m (ipotesi), in una frenata al limite `mu_brake` a bassa velocità il posteriore richiede aderenza 0,91-0,99 e l'anteriore 0,65-0,67. Si bloccherebbero prima le ruote dietro, e l'auto tenderebbe a girarsi. PACSim non lo mostra: le sue gomme non hanno limite longitudinale. `run_sim.py --actuators` stampa l'aderenza richiesta per asse.

## Prove in pista

Si passa al gradino dopo solo se quello prima è pulito.

| Prova | Limiti | Cosa si verifica |
|---|---|---|
| Auto sollevata | - | Segni e scale di sterzo, coppia, freno; ritardo del freno; arresto togliendo la posa, poi il processo dell'MPC, poi la pressione |
| Rettilineo | 3 m/s | Frenata a fine pista nota, ritardi, watchdog |
| Skidpad | `mu_lat` 0,5 | Sterzo contro curvatura, errore di predizione, errore rispetto ai coni |
| Giro | `mu_lat` 0,5, 8 m/s | Catena completa, chiusura del giro |
| Giri successivi | +0,1 di `mu_lat` per volta | `friction_util_pct`, `error_pred_*`, `slack_*` nella telemetria |

## Quale SLAM

Planner e MPC non dipendono da uno SLAM in particolare: basta che pubblichi posa, velocità e coni come nella tabella in alto. In simulazione la catena gira con due, scelti da `scripts/chains.py`. Prima dell'auto vanno misurati tempo per scansione e memoria sul computer di bordo.
