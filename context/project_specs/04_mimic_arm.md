# Project #4 — Mimic the motion of another robot arm

| | |
|---|---|
| **Goal** | Un braccio follower replica in tempo reale il moto dell'end-effector di un braccio leader con **struttura cinematica diversa** |
| **Setup** | Panda come leader, lungo una traiettoria predefinita. Un altro robot come follower (es. UR5) |
| **Task** | Acquisire le posizioni dei giunti del leader $\mathbf{q}_L(t)$, calcolare la posizione dell'end-effector $\mathbf{p}_L(t) = k_L(\mathbf{q}_L(t))$ e la sua velocità, esprimerle nel frame base del follower e controllare il follower (solo posizione) |

## Compare two strategies
- IK a ogni step, poi controllo P nello spazio dei giunti
- Resolved-rate motion control, con e senza feedforward della velocità del leader

## Analysis
- Errore di tracking dell'end-effector
- Traiettorie dei giunti
- Comportamento vicino a singolarità e limiti di giunto
- Tempo di calcolo

## Possible extensions
- Imitazione dell'orientamento
- Moto scalato
- Obstacle avoidance
- Ritardo e rumore nelle misure del leader
- Inversa smorzata (damped) vicino alle singolarità
