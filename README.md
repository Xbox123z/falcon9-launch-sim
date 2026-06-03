# SpaceX Falcon 9 Block 5 - Physics Launch Simulation

Interactive 3D Falcon 9 rocket launch simulation with real physics, built with Three.js.

![Falcon 9](falcon9.png)

## Features

- **Full physics engine**: gravity (decreasing with altitude), thrust (sea-level/vacuum), atmospheric drag, mass reduction from fuel consumption
- **Countdown sequence**: T-10 → Engine Ignition → Liftoff
- **Stage separation**: MECO at ~162s, Stage 2 ignition
- **Fairing separation**: at ~120km altitude
- **MAX-Q indicator**: visual warning at max dynamic pressure
- **Real-time HUD**: altitude, velocity, acceleration, Mach number, fuel %, thrust, mass
- **Exhaust effects**: dynamic engine glow, smoke particles, launch trail
- **Atmosphere transition**: sky color fades from blue to black as altitude increases
- **3D Earth**: procedurally generated with atmosphere glow
- **Starfield**: 3000 stars background
- **Orbit controls**: drag to rotate, scroll to zoom

## Physics Parameters

| Parameter | Value |
|-----------|-------|
| Lift-off mass | 549,054 kg |
| Stage 1 propellant | 411,000 kg |
| Stage 1 thrust (SL) | 7,607 kN |
| Stage 1 thrust (vac) | 8,227 kN |
| Stage 1 burn time | ~162 s |
| Stage 2 thrust (vac) | 934 kN |
| Stage 2 burn time | ~397 s |
| Payload fairing | 13.1 m ogive |

## Files

- `falcon9.html` - Main simulation (open in browser)
- `falcon9.obj` - 3D mesh (11,376 vertices, 3,792 triangles)
- `falcon9.mtl` - Material definitions
- `falcon9.png` - Static render
- `falcon9_model.py` - Python script that generated the OBJ

## Run

```bash
# Just open in any modern browser
open falcon9.html

# Or regenerate the OBJ model
python falcon9_model.py
```

## Tech Stack

- [Three.js](https://threejs.org/) (CDN, no build step)
- Python + NumPy + Matplotlib (model generation only)

## License

MIT
