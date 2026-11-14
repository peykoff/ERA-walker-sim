# Project #6 — Mobile manipulation

| | |
|---|---|
| **Goal** | Raggiungere target oltre il workspace del braccio |
| **Setup** | Panda montato sulla base uniciclo simulata (la posa della base dà il frame base del braccio). $N$ target $p_i$ distribuiti su un'area ampia |
| **Task** | Per ogni target: portare la base a una posa di arresto vicina (controllore uniciclo visto in classe), poi raggiungere il target col braccio tramite resolved-rate motion control |

## Compare two strategies (scelta della posa di arresto)
- Offset fisso dal target
- Posa che **massimizza la manipolabilità** del braccio sul target

## Analysis
- Manipolabilità lungo il percorso
- Margine dai limiti di giunto
- Traiettoria della base
- Tempo di esecuzione
- Errore dell'end-effector

## Possible extensions
- Controllo coordinato braccio + base (un unico resolved-rate controller con Jacobiano esteso)
- Compensazione del moto della base
- Obstacle avoidance per la base
- Target in movimento
