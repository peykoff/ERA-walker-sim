# Project #3 — Line following with a unicycle

| | |
|---|---|
| **Goal** | Seguire un percorso **curvo** predefinito (es. cerchio o sinusoide) |
| **Setup** | Uniciclo simulato a velocità costante $v = v_0$, che parte fuori dal percorso |
| **Task** | Calcolare la distanza con segno $e_d$ e l'errore di heading $e_\theta$ rispetto al punto più vicino del percorso, e controllare $\omega$ |

## Compare two strategies
- **Feedback only:** $\omega = k_d e_d + k_\theta e_\theta$
- **Feedback + curvature feedforward:** $\omega = v_0 \kappa + \text{feedback terms}$ ($\kappa$ = curvatura del percorso)

## Analysis
- Errori nel tempo
- Traiettorie
- Errore a regime sulla curva
- Effetto dei guadagni e della velocità

## Possible extensions
- Angoli stretti
- Sensore di linea rumoroso
- Velocità adattata alla curvatura
- Più percorsi
