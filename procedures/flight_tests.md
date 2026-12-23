# Flight test cards

**Every flight:** instructor or experienced pilot present, spotter, wind ≤4 m/s, below 400 ft, in sight, no one under the flight path. Say "Manual" aloud and switch the moment anything looks wrong. One new thing per flight.

| # | Flight | Pass to continue |
|---|---|---|
| F0 | Your training: ≥10 h simulator, then instructor sign-off on take-off, landing and stall recovery | Signed off |
| F1 | Maiden, **flown by the experienced pilot**, Manual, no payload, forward CG | Trims hands-off; lands intact |
| F1b | Launch practice, with F1's pilot: a helper throws a dummy of the same weight, level and into wind | 6 m/s or faster (6 m in 1 s on phone video) |
| F2 | Stall at 80 m, wings level, then in a gentle turn | Stall ≤9 m/s; no sharp wing drop |
| F3 | FBWA, then AUTOTUNE roll and pitch | Smooth; Manual override shown in the air |
| F4 | Once the airspeed sensor is bought: calibration circles, then `ARSPD_USE` = 1 | Agrees with GPS average within 1 m/s |
| F5 | RTL and Loiter; transmitter-off failsafe at 60 m | Returns by itself |
| F6 | Move CG back in 5 mm steps toward 287 mm | Still pitch-stable at each step |
| F7 | Auto survey at 60 m, no payload | Lane error <5 m; full photo set (R1) |
| F8 | Payload carried, not released | Handling unchanged |
| F9 | Four drops into wind on a marked, empty zone | 3 of 4 within 10 m (R2) |
| F10 | Combined survey and drop | R4 |
| F11 | Endurance loiter to the 25% battery return | ≥45 min (R3) |

**No Remote ID module is fitted: fly only inside an FAA-recognized identification area,** and stay inside its boundary for the whole flight. Set `FENCE_RADIUS` so that the fence plus 50 m stays inside.

**Before each launch:** site and boundary confirmed; weight and CG; control directions; failsafe; fence on; home position correct; mission regenerated for today's wind; battery ≥16.2 V; zone clear; release pin **out** only for F9 and F10.

**GPS loss gives no automatic return.** In simulation ArduPilot kept flying the mission on dead reckoning. Take manual control at once.

**Site size:** the fence triggers at 400 m but the aircraft coasts to about 450 m before turning back. Keep 450 m clear in every direction.

**Abort and land:** any control reversal, unexpected mode change, GPS loss, battery below 13.2 V, person or aircraft entering the area.

**Launch:** into at least 2 m/s of wind if possible, **never downwind**. Throttle to 85% first, then a firm, level throw at 6 m/s or faster; still-air throws below that hit the ground in the model. The thrower holds the fuselage behind the wing's leading edge, arm clear of the propeller. In still air use a running start.

**Landing:** throttle off, wings level, onto grass. Aim for a sink rate below 1 m/s; 2 m/s is the design limit and 3 m/s would probably break the wing. Remove the payload first when you can.

**After each flight:** save the log and run `analysis/flight_log.py` on it, which compares power and speed with prediction. Without an airspeed sensor, do this on nearly calm days only. Then explain any difference above 15% before flying again.
