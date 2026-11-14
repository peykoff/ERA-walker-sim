# Project #7 — Wall following with a unicycle

| | |
|---|---|
| **Goal** | Seguire un muro a distanza costante usando solo misure di range |
| **Setup** | Uniciclo simulato con sensore simulato tramite ray casting contro i segmenti del muro, con rumore gaussiano. Il robot non sa dove sia il muro |
| **Task** | Stimare distanza e orientamento rispetto al muro. Velocità costante $v$, controllare $\omega$ per mantenere $d = d_{\text{ref}}$ |

## Compare two strategies
- **Distance only:** legge P sull'errore di distanza, usando un solo raggio laterale
- **Distance + heading:** usa anche l'orientamento del muro stimato da due raggi

## Analysis
- Errore di distanza nel tempo
- Traiettoria del robot
- Effetto dei guadagni, del rumore del sensore e della velocità

## Possible extensions
- Corridoi e angoli (interni ed esterni)
- Ostacoli
- Interruzioni nel muro
- Velocità adattata allo spazio libero davanti
