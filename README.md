# Ornithopter-1

Low-cost autonomous fixed-wing aircraft that maps a field, delivers a 100 g payload and maximises endurance.
Start with the design report: [docs/PDR.md](docs/PDR.md).

| Folder | Contents |
|---|---|
| `config/aircraft.yaml` | Every design parameter. Change numbers here only |
| `systems/` | Requirements, architecture, interfaces, risks, verification matrix |
| `analysis/` | Aerodynamics, propulsion, structure, mission, trade study, Monte Carlo |
| `cad/` | Parametric parts; STEP for SolidWorks, STL for printing |
| `autopilot/` | ArduPilot parameters and mission generator |
| `results/sitl/` | ArduPilot-in-the-loop results. Rerun in Git Bash with `sh autopilot/run_sitl.sh` (about 5 min) |
| `procedures/` | Build guide, ground tests, flight test cards |
| `sim/` | 6-DOF flight simulation and wind robustness runs |
| `results/` | Generated numbers. Do not edit |
| `data/` | Published propeller wind-tunnel data |
| `docs/` | Design report, order plan, parts list, figures |
| `tests/` | Traceability, requirement, hand-calculation and simulation checks |

## Re-run after changing a parameter

The Python 3.12 environment is in `%USERPROFILE%\.venvs\ornithopter`. Run in this order from PowerShell:

```powershell
& "$HOME\.venvs\ornithopter\Scripts\python.exe" analysis\run_all.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" analysis\layout.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" sim\sixdof.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" analysis\loads.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" sim\robustness.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" sim\gust_margin.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" cad\build_parts.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" cad\assemble.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" autopilot\generate.py
& "$HOME\.venvs\ornithopter\Scripts\python.exe" -m pytest -q tests
```

## With real data

- **Bench measurements:** fill in `data/measurements.csv`, then run `analysis\measurements.py`.
- **Flight logs:** run `analysis\flight_log.py LOG.BIN`.

When you measure something (mass, thrust, CG), replace the assumption in `aircraft.yaml` and re-run.
