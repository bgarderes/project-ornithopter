# Bench setup: no printer needed

**Propeller off for every step except 9.** Charge and store the battery on a fireproof surface, and never leave it charging unattended.

| # | Step | Done when |
|---|---|---|
| 1 | Weigh every part and write it in `data/measurements.csv` | All `_g` rows filled |
| 2 | Charge: chemistry **LiIon**, 4 cells, 2 A, balance mode. It stops at 4.1 V per cell, 16.4 V in total. Leave the charger's terminal voltage setting alone | Record mAh in `charge_mah` |
| 3 | Set the servo voltage jumper on the flight controller to 6 V **before** connecting a servo. Check it with a multimeter | 5.8–6.2 V |
| 4 | Install ArduPilot **Plane** for `SpeedyBeeF405WING` (it covers the MINI) by following [ArduPilot's page](https://ardupilot.org/plane/docs/common-speedybeef405wing.html). The board arrives with different firmware | Mission Planner connects over USB |
| 5 | Load `autopilot/ornithopter.param`, restart, then compare the two files in Mission Planner | No differences |
| 6 | Bind the receiver on UART1 and set up the switches: channel 5 modes, 7 return, 8 manual. **Fix channel 6 at 1000 with nothing assigned to it** | Every switch shows the right mode |
| 7 | Connect the GPS and compass; calibrate accelerometer, compass and radio | Position within 5 m outdoors |
| 8 | Connect the servos. Run ground tests G7–G10 and G12b | All pass |
| 9 | Thrust test, below | Values in `data/measurements.csv` |

Then run:

```powershell
& "$HOME\.venvs\ornithopter\Scripts\python.exe" analysis\measurements.py
```

It marks each value `ok`, `CHECK` (more than 15% from prediction) or `STOP` (outside a limit), and names the setting to change.

## Thrust test

Do this outdoors with a second person. A 10 inch propeller at 10,000 rpm can cause severe injury.

1. Bolt the motor to a rigid arm that pushes on a kitchen scale. Clamp the base; do not hold it.
2. Everyone stands **behind** the propeller line, at least 3 m away, wearing eye protection.
3. Use a fully charged battery. Read thrust, voltage and current from the flight controller at 1.2, 1.6 and 6 N.
4. Full throttle for **10 seconds at most**. The motor makes about 100 W of heat there and warms by nearly 3 °C per second.
5. Stop if current passes 30 A, or if anything vibrates or smells.
6. Disconnect the battery before touching the propeller.
