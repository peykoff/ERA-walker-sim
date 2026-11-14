# Project #2 — Garbage sorting with a robot arm

| | |
|---|---|
| **Goal** | Smistare almeno 4 cubi colorati nei bidoni in base al colore |
| **Setup** | Panda. Cubi in posizioni casuali (posizione e colore noti), 2 o 3 bidoni in posizioni fisse |
| **Task** | Per ogni oggetto $i$, calcolare $p_{\text{pick},i}$ e $p_{\text{place},i}$ dal colore. Approach e retract **dall'alto** ($p + h \cdot z$) per non urtare altri oggetti; configurazioni ottenute con IK |

## Compare two strategies
- **Joint space:** traiettorie interpolate nei giunti tra configurazioni consecutive
- **Cartesian space:** resolved-rate motion control attraverso gli stessi via point

## Analysis
- Traiettorie nei giunti e cartesiane
- Smoothness del percorso
- Tempo di esecuzione
- Accuratezza dello smistamento

## Possible extensions
- Ordine di picking (nearest-first vs dato)
- Ostacoli sul tavolo
- Orientamento della presa
- Oggetti in movimento
