# Project #1 — Soldering with a robot arm

| | |
|---|---|
| **Goal** | Saldare i pad di un PCB mantenendo il tool verticale |
| **Setup** | Panda con saldatore (simulato) sull'end-effector. $N$ pad in posizioni note $p_i$ su un tavolo |
| **Task** | Per ogni pad: avvicinarsi dall'alto ($p_i + h\,z$), scendere, attendere il tempo di saldatura $T_s$, risalire. Tool sempre rivolto verso il basso |

## Compare two strategies
- **Joint space:** IK per i punti di approach e pad, poi interpolazione nei giunti o controllore P
- **Cartesian space:** resolved-rate motion control con posa completa (Jacobiano 6×7), approach e retract rettilinei

## Analysis
- Errore di posizione sui pad
- Deviazione dalla linea verticale
- Tempo di esecuzione
- Velocità dei giunti

## Possible extensions
- Ottimizzare l'ordine dei pad
- Scheda inclinata o in movimento
- Profili di velocità smooth
- Task secondari (gomito, limiti di giunto, singolarità)
