# ERA Walker

Install with `python -m pip install -r requirements.txt`.

```powershell
python main.py
python main.py --headless
python routing.py --random
python routing.py --manual mission.json
```

Both routing modes save the walker and cargo maps to `results/routing.png`.
Save the example below as `mission.json` in the project directory for manual mode.
`cargo` holds two or three `[start, goal]` pairs. Each point is `[s, angle]` in meters and degrees.
`start` sets the two starting sockets. You can also supply `sockets` and `pads` as coordinate lists.
Cargo starts and goals are added to the pads automatically.

```json
{
  "start": [[3, -90], [3, 0]],
  "cargo": [
    [[5.5, -45], [3.5, -45]],
    [[-3, 45], [0.5, -45]],
    [[-2.5, -45], [-6, -45]]
  ]
}
```
