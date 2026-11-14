# Project #5 — Picking objects from a conveyor belt with a robot arm

| | |
|---|---|
| **Goal** | Prendere un oggetto in movimento su un nastro trasportatore e metterlo in un bidone |
| **Setup** | Panda. Nastro a velocità costante. Posizione dell'oggetto nota (camera o encoder del nastro). Task solo di posizione, Jacobiano 3×7 |
| **Task** | Portarsi sopra l'oggetto e inseguirlo. Scendere e "afferrare" quando l'errore di tracking è sotto una soglia. Sollevarlo e posarlo nel bidone. **La baseline usa un solo oggetto** |

## Compare two strategies
- Due strategie per inseguire l'oggetto in movimento (da definire)

## Analysis
Per diverse velocità del nastro e diversi guadagni:
- Errore di tracking nel tempo
- Velocità dei giunti
- Tasso di successo della presa
- Tempo di esecuzione

## Possible extensions
- Più oggetti che arrivano in tempi diversi
- Stima della velocità del nastro da misure rumorose
- Task secondari (singolarità, gomito)
- Nastro a velocità variabile
