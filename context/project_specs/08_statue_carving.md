# Project #8 — Carving a statue with a robot arm

| | |
|---|---|
| **Goal** | Scolpire una statua da un blocco fatto di piccoli cubi, come una stampante 3D che rimuove materiale invece di aggiungerlo. La prima statua è un **pedone degli scacchi** |
| **Setup** | Panda con scalpello sull'end-effector. Il blocco sta su un tavolo rotante. Tutto simulato in Python con Robotics Toolbox e Swift (carving calcolato offline e poi riprodotto) |
| **Task** | Dal modello 3D della statua, il braccio rimuove ogni cubo che non ne fa parte |

### Per ogni lato del blocco
1. Il tavolo ruota su quel lato e si ferma (**PID sull'angolo del tavolo**). Il braccio taglia solo a tavolo fermo
2. IK per raggiungere il lato, poi **resolved-rate control in closed loop** sposta lo scalpello da cubo a cubo, con un **posture task nel null space**
3. Ogni cubo è memorizzato nel frame del blocco. Con il tavolo ad angolo $\varphi$ è nel mondo in
   $$p_W = T_T^W \, R_z(\varphi) \, p_B$$
4. Alla fine, sovrapporre il modello originale al risultato per confrontarli

## Compare two strategies
- Resolved-rate control **open-loop vs closed-loop**, con rumore sui giunti

## Analysis
- Cubi della statua rimossi per errore (open vs closed loop)
- Con e senza posture task
- Guadagni PID del tavolo
- Dimensione dei cubi vs dettaglio della statua
- Parti non raggiungibili dallo scalpello

## Possible extensions
- Altre statue
- Ordine di rimozione dall'esterno verso l'interno
- Collision avoidance con blocco e tavolo
- **Plan B:** se il carving richiede troppo tempo, lo stesso setup disegna la silhouette del modello
