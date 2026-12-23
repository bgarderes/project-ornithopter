# Ornithopter-1: preliminary design report

22 December 2026. **Everything here is prediction. Nothing has been built, measured or flown.**

## Result

The design meets every requirement that can be checked by analysis. Predicted endurance is 101 min against a 45 min requirement, at 1.71 kg. Parts cost about $665 at listed prices, before tax and shipping, which leaves $35 for both. That will probably not be enough; see [order_plan.md](order_plan.md).

![Dimensioned layout](figures/layout.png)

| | Prediction | Requirement |
|---|---|---|
| Takeoff mass with payload | 1.71 kg | 2.00 kg maximum (target 1.80) |
| Endurance to 20% battery | 101 min median; 81–125 min for 90% of cases | 45 min (goal 60) |
| Stall speed | 7.6 m/s | 9 m/s maximum |
| Image resolution at 60 m | 4.7 cm per pixel | 5 cm |
| Drop accuracy from 30 m | 90% within 10 m; 95% chance of 3 in 4 | 3 of 4 within 10 m |
| Spar stress at 6 g | 151 MPa against 600 assumed | No failure |
| Static margin | 12.5% | 10–15% |
| Cost | $665 + tax and shipping | $700 |

## Design

| Item | Value |
|---|---|
| Wing | 2.0 m span, 0.20 m chord, SD7037, 3° incidence; 0.6 m flat centre, outer panels at 8° dihedral |
| Tail | Horizontal 470 × 120 mm at +1.5°; fin 250 mm high × 150 mm |
| Spar | 12/10 mm carbon tube at 30% chord |
| CG | 287 mm behind the nose; battery centre at 181 mm |
| Loiter / survey speed | 10.3 m/s at 27 W / 15 m/s at 46 W + 5 W avionics |

## Real components

The design now uses real parts. Published sizes, prices and alternates are in [parts_list.csv](parts_list.csv); prices and stock were read on 22 December 2026 and will change.

| Finding | Design change |
|---|---|
| Wind-tunnel data exists for the exact folding propellers ([UIUC](https://m-selig.ae.illinois.edu/props/volume-3/propDB-volume-3.html)) | Replaces the guessed curve; loiter efficiency 53% instead of 43% |
| An 11 inch propeller draws 37 A on a full battery; the motor allows 30 A | **Changed to 10 × 6 inch**: 29.8 A at worst, with slightly better endurance |
| Real electronics are lighter than allowed for | 110 g less mass; the battery moves back 9 mm |
| The camera in budget has 8 megapixels behind a fisheye lens | Survey height 80 → 60 m, still 8 lanes; only the middle 77° of each image is used. This passes the 5 cm limit narrowly |
| The motor sits ahead of the nose, and some servos were placed too far back in the model | Positions corrected |
| The aileron servo gives 2.0 kg-cm at 6 V but only 1.6 at 4.8 V | Servo supply must be set to 6 V |
| The airspeed sensor costs $50, not $35 | Deferred until after the first flights |

**Not published by the makers:** motor hole pattern, servo tab holes, flight controller holes, and the propeller hub weight. The mounts have slots or use foam tape to allow for this. The camera's field of view is taken from the later HERO5 Session and must be measured.

**No Remote ID module** (decided 22 December 2026, saves $43). The aircraft may therefore fly **only inside an FAA-recognized identification area (FRIA)**, for the whole flight. Its space and 16 g stay reserved in the design so one can be added later. If money gets tight, the larger flight controller is $36 cheaper when it returns to stock.

**Charger: Hitec RDX1 Mini** ($60). It plugs into the wall, handles 2–4 cells and has a Li-ion mode in its [manual](https://media.zenobuilder.com/upload/gatcxyxclp/RDX1-Mini-Manual-Web-48795484.pdf). That mode stops at 4.1 V per cell, not the 4.2 V behind the pack's rated capacity. The design now assumes 90% of rated energy (58.3 Wh), which cut predicted endurance from 112 to 101 min. The 90% is an estimate: measure it on the first charge.

## What the analysis changed

- **Span 1.8 → 2.0 m.** Adds 6 min and lowers stall speed. 2.2 m adds 5 min more but is harder to build and handle.
- **Wing moved 105 mm forward.** The first layout was far too nose-heavy (about 34% static margin).
- **Dihedral 6° → 8°.** Bank angle now takes about 18 s to double if uncorrected, instead of 6 s. This matters for a new pilot.
- **Battery moved clear of the payload bay,** after the drawing showed them overlapping.

![Power and endurance](figures/power_endurance.png)
![Trade study and drop accuracy](figures/trade_drop.png)

## Flight simulation

A 6-DOF simulation flew climb, 8-lane survey, descent, drop and return in eight wind conditions up to 6.4 m/s. All eight finished with 100% coverage, drops within 9.3 m and lane error of 1.1 m or less (95th percentile). The longest used 7.3 Wh of 58.

![Simulated mission](figures/sim_mission.png)

- In 12 more runs with random gusts at 4–5 m/s wind, airspeed never fell below 8.8 m/s, 15% above stall. In one earlier 6.4 m/s run, a gust took it below stall for half a second. The mission generator refuses wind above 6 m/s. **Wind limit for early flights: 4 m/s.**
- Crosswind drops missed by about 6 m (9 m in the strongest wind); drops along the wind missed by about 1 m. **Fly the drop run into the wind.**

## How far to trust this

| Assumption | Why it matters | Settled by |
|---|---|---|
| Propeller curve was measured alone in a wind tunnel, without a fuselage behind it; the maker's motor table is not self-consistent | Drives endurance and climb | Thrust stand, week 8 |
| Drag is computed ×1.25 for printed roughness; lift-to-drag of 14.7 may be optimistic | Largest endurance driver | Glide and power flights |
| Neutral point: methods differ by up to 7% of chord | Real static margin could be nearer 5% | Maiden with CG 10 mm further forward, then CG tests |
| Printed foam-PLA density of 0.62 g/cm³ and 0.6 mm skins | Airframe is 847 g; redesign trigger is 850 g | Weighed coupon, week 3 |
| Carbon tube strength of 600 MPa | Large margin, but quality varies | Bend test, then 4 g wing test |

With every pessimistic value at once (mass +10%, drag +30%, propulsion −20%, battery −10%, avionics +40%) endurance is 52 min. It covers steady calm-air loiter plus one climb; gusts, turns and the survey will reduce it.

The simulation and sizing agree on power within 0.1%, but they share the same aerodynamic data, so that checks the code and not the aerodynamics. The simulation uses my simplified guidance, not ArduPilot.

The aluminium joiner at the dihedral break carries its ultimate load at 65 MPa against 240 MPa yield. Bending the tube may weaken it, so a sample is tested first.

## Wing twist, launch, landing and motor heat

[loads.py](../analysis/loads.py) covers these with simplified models. The flutter method reproduces a published benchmark wing within 8%; the stiffness values fed into it are assumptions.

| Topic | Result | Action |
|---|---|---|
| Wing flutter | Starts at 45 m/s with expected stiffness, but at only **20 m/s with pessimistic stiffness**, which is the top flight speed | **New ground test G5b.** Each half wing must reach 8 N·m² (30 m/s flutter speed) before any flight |
| Hand launch | In still air the throw must reach 6 m/s. A 0.7 s delay in throttle needs 8 m/s. A 3 m/s headwind makes 4 m/s enough | Throttle first, throw into wind, practise with a dummy |
| Belly landing | The battery put 16 MPa on its shelf at 2 m/s sink, twice the assumed strength | **Fixed:** two webs and 5 mm foam bring it to 5 MPa |
| Belly landing | The lens cover and belly had no protection | **Fixed:** six replaceable skids |
| Wing in a landing | Spar reaches 326 MPa at 2 m/s sink, and passes 600 MPa between 2.5 and 3 m/s | Aim for under 1 m/s |
| Motor heat | 5 W in loiter, 23 W in climb, 102 W at full throttle standing still | Full throttle on the bench for 10 s at most |

Not covered: flutter of the ailerons and tail, control reversal, and landing on one wingtip or nose first. Landing loads assume 10 mm of crush in grass and skids; hard ground would be worse.

## Differences from the plan

- **Simulink was not used.** The MATLAB licence on this PC has expired. The simulation is in Python.
- ArduPilot runs against our Python flight model, using its JSON interface.

## CAD

All parts are parametric and fit a 220 × 220 × 250 mm printer. STEP files for SolidWorks are in `cad/step`, print files in `cad/stl`.

![Complete aircraft](figures/aircraft.png)

The complete aircraft, 81 parts in place, is `cad/step/aircraft_assembly.step` (opens in SolidWorks and Fusion). [index.html](../cad/assembly/index.html) is a rotatable view. Bought parts are simple shapes at their published sizes; wires, tape and glue are not modelled.

Assembling it exposed four faults that the separate parts had hidden. All are fixed in the print files:

- The outer wings met the centre wing with square ends, so they collided at the 8° bend. The first outer segments now have angled ends, left and right.
- The aileron servo pockets were turned 90°, so the arms would have swung along the span instead of fore and aft.
- A wing rib ran through each servo pocket.
- The left aileron servo segment needed a mirrored print. The pocket is now centred, so both sides use the same file.

![CAD parts](figures/cad.png)

CAD changed the design:

- The first printed wing was 523 g against 420 g assumed. Skins went from 0.8 to 0.6 mm and ribs from 1.2 to 0.8 mm, giving 406 g. **0.6 mm single-wall skins must be proven by a test print.**
- The nose was widened so the battery fits at its first-flight position.

### Fuselage

![Fuselage details](figures/fuselage.png)

| Feature | Design |
|---|---|
| Wing | Four M3 nylon bolts into trapped nuts, on a shaped saddle |
| Battery | Top hatch: hooks under the skin at the front, two screws at the back. A double pack loads with the wing off |
| Avionics, camera | Screw-on belly covers; the camera looks through a 34 mm window |
| Payload | Open bay. The payload's own flat base fills the opening, so there is no door to jam |
| Release | Servo pulls a 3 mm pin 19.8 mm; 14.5 mm is needed |
| Safety pin | 3 mm pin straight through both walls and the payload loop, visible from outside |
| Tail controls | Two servos in the side walls, 2 mm carbon pushrods, two guides on the boom |
| Ailerons | Servo pocket in the second outer wing segment on each side |

| Check | Result | Limit |
|---|---|---|
| Parts overlapping | None | None |
| Fuselage stress, ultimate load | 2.9 MPa | 4 MPa (half of an assumed 8 MPa) |
| Load per wing bolt | 18 N | About 225 N (assumed nylon strength) |
| Pushrod load at 20 m/s | 5.4 N | Buckles at 19 N |
| Aileron servo torque at 20 m/s | 0.125 Nm | 0.196 Nm (servo at 6 V) |

Drawing the details exposed faults in the earlier model: the motor hid its own mounting screws, the ESC overlapped the deck, the release servo had no space, there was no hole for the safety pin, and the rudder would have hit the elevator. All are fixed.

Fuselage walls went from 1.2 to 1.0 mm to pay for the added parts. CAD and model agree on airframe mass within 2 g.

**Not proven:** printed strength across layers is assumed, and landing impact was only estimated. Every component fits the solid model at its published size, but shops sometimes ship revised versions. **Buy the electronics and measure them before printing the fuselage.**

## Battery decision

**Single pack first** (decided 22 December 2026), with a bay sized for both. With real parts, a double pack is predicted at 1.997 kg and about 170 min. That is only 3 g inside the 2.00 kg limit, so decide after weighing the finished aircraft. It balances in the same bay at a 15% static margin.

## Autopilot

The real ArduPlane code (stable channel, 4.7.4-beta1) was flown against our own aircraft model, using our parameters and mission file.

| Test | Result |
|---|---|
| Survey and drop in 4 winds up to 5 m/s | All complete; 100% coverage; lane error 2.8–4.8 m |
| The same without an airspeed sensor, 2 winds | Both complete; drops within 2.9 m |
| Payload miss distance | 0.7–2.9 m |
| Radio loss, in assisted and auto modes | Returns home in 3.2 s |
| Low battery | Returns home after the 10 s confirmation delay |
| Radius fence, 400 m | Turns back; coasts to 444 m |
| Height fence, 105 m | Turns back; peaks at 114 m (375 ft, limit 400) |
| Pilot override | 0.2–0.3 s |
| GPS loss | **No automatic return.** Continues on dead reckoning; pilot must take over |
| Release command while disarmed | **Not blocked.** The physical pin is the only interlock |

![ArduPilot mission](figures/sitl.png)

What this testing fixed: a descending orbit before the drop, because the aircraft glides too well to lose height quickly; longer lane lead-ins (lane error was 13 m); a minimum airspeed that the firmware was rounding down; a lower height fence; a release servo that had no signal until the mission began.

**Limits of this evidence:** the aircraft model is still a prediction, the mission was given the exact average wind, sensors are ideal, servos respond instantly, and landing was not simulated. Expect larger drop errors in reality. This is a generic build, not the flight controller's own firmware, whose feature list was checked separately. Output numbers follow ArduPilot's page for this board; check them against the leaflet too.

[generate.py](../autopilot/generate.py) builds the mission for your field position and the day's wind.

## Your next steps

1. Take the free TRUST test and contact an AMA club about an instructor, autopilot use and payload drops.
2. Confirm on faa.gov that your club's field is a current FRIA, where its boundary runs, and the registration rules. I could not open that page. The mission reaches about 350 m from home and the fence lets the aircraft coast to about 445 m, so the area must be large enough.
3. Buy the transmitter first and start simulator practice.
4. Buy the bench set in [order_plan.md](order_plan.md) and follow [bench_setup.md](../procedures/bench_setup.md). None of it needs a printer.
5. When you are back at a printer, print a 200 mm wing coupon in foaming PLA and weigh it.
6. Before each purchase, follow the check column in [parts_list.csv](parts_list.csv).
