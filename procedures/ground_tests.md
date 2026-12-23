# Ground tests

Record each result in `systems/verification.csv`. Any failure stops the flight programme. Propeller off unless stated.

| # | Test | Pass | Requirement |
|---|---|---|---|
| G1 | Weigh the aircraft with payload | ≤2.00 kg | R3.1 |
| G2 | Balance with payload in and out | CG moves ≤4 mm | R2.2, R7 |
| G3 | Bend a spare 600 mm spar to the 6 g root moment (14 N·m) | No crack | R6.1 |
| G4 | Joiner sample to its ultimate moment (see `results/summary.json`) | No yield or tube split | R6 |
| G5 | Wing sandbag test: invert, support at the fuselage, load to 4 g for 30 s | No damage; returns to shape | R6 |
| G5b | **Wing twist test:** clamp the wing centre. Fix a light 0.5 m bar along the chord at one wingtip and hang 100 g from its end (0.49 N·m). Measure the twist between centre and tip. Repeat on the other side | **≤3.5° each side** (stiffness ≥8 N·m²). Otherwise do not fly: flutter could start near 20 m/s | R6.2 |
| G5c | Aileron and tail hinges: hold the servo still and wiggle the trailing edge | Less than 1 mm of play | R6.2 |
| G6 | Thrust stand, prop on, aircraft restrained, everyone behind the prop line | ≤10 s at full throttle; ≥12 N static; ≤30 A on a full battery (predicted 21 N, 29.8 A); log power at 1.2, 1.6 and 6 N | R3.2 |
| G7 | Control directions in Manual **and** FBWA: roll the aircraft right by hand | Right aileron goes down, left goes up | R5 |
| G8 | Switch from every mode to Manual, 10 times each | ≤0.5 s, every time | R5.1 |
| G9 | Turn the transmitter off | Circle, then RTL within 5 s | R5.2 |
| G10 | Raise `BATT_LOW_VOLT` above present voltage | RTL reported | R5.3 |
| G11 | Fence: done in simulation. On the ground, confirm it reports enabled when armed | Fence active | R5.4 |
| G12 | Command release while disarmed and with the safety pin fitted, 20 times | Payload stays | R5.5 |
| G12b | Transmitter channel 6 fixed at 1000 with no switch or stick on it | Release servo locks at power-on | R5.5 |
| G13 | 20 releases filmed at 120 fps or more | Variation ≤0.2 s | R2.1 |
| G14 | Camera: 100 frames at 1 s timed; photograph a wall with a tape measure to get the real field of view; stitch a set shot from a height | ≤1.2 s; stitches | R1.1, R1.2 |
| G15 | Range check at reduced power, per transmitter manual | No dropouts | R5 |

**G12 matters most for safety.** The release channel moves only by mission command. Simulation confirmed that ArduPilot moves the release **even when disarmed**, so the physical pin stays in until the final pre-launch check.
