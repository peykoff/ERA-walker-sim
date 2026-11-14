# Project #9 — Vision-guided search with a differential-drive robot

| | |
|---|---|
| **Goal** | Esplorare un'arena alla ricerca di target usando una sola camera (niente sensori di profondità), restando entro i confini |
| **Setup** | Robot differential-drive a due ruote simulato (modello uniciclo) con supporto passivo e camera monoculare simulata. Arena delimitata (es. tavolo con bordo o bordo disegnato) con alcuni target |

## Task
- Rilevare il bordo dell'arena nell'immagine con filtri di **edge detection** e mantenere il robot all'interno
- Coprire l'arena con uno sweep deterministico (**lawnmower pattern**)
- Rilevare i target con un detector leggero (es. **color thresholding**) e segnalarli (es. con un beep)

## Compare two strategies
- **Open loop:** seguire i waypoint dello sweep usando solo le velocità comandate
- **Closed loop:** correggere heading e distanza dal bordo con la camera

## Analysis
- Copertura nel tempo
- Violazioni del bordo
- Detection dei target (trovati, mancati, falsi allarmi)
- Effetto di rumore, cambi di illuminazione e slittamento delle ruote

## Possible extensions
- Sostituire il detector con una piccola rete neurale
- Variare illuminazione e texture
- **Sim-to-real:** deploy della stessa pipeline su ESP32-S3 con camera e speaker, confronto tra risultati reali e simulati (opzionale, in base all'hardware disponibile)
