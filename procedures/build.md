# Build guide

Print one wing segment first and weigh it. **A 200 mm centre segment should weigh 40 g. Stop if it is over 42 g,** because the airframe has only 5 g of margin.

## Print
| Part | Material | Notes |
|---|---|---|
| Wing segments, ailerons, fuselage | Foaming PLA | Stand on end; 1 perimeter for wing skin, 2 for fuselage; no infill |
| Tail mount, fin bracket, motor mount, payload release, horns, backplates, rod guides | PETG | 4 perimeters, 40% infill |
| Hatch, belly covers, servo covers | Foaming PLA | Flat, outside face down |

**Buy and measure the electronics before printing the fuselage.** Spaces now match the published sizes in `docs/parts_list.csv`. If a part differs, change `components` in `config/aircraft.yaml` and rebuild.

The makers do not publish the motor hole pattern, servo tab holes or flight controller holes. The motor plate has slots for 15.5–19.5 mm patterns, servo holes are slotted for 27–29 mm, and the controller goes on foam tape.

Stand the front section nose-down, and the middle and rear sections with their front end down. Turn on supports for the openings, the deck and the payload bay frames; the screw bosses and boom fins need none.

Wing segments: 1 `wing_centre_bolted` (middle), 2 `wing_centre_segment`, 1 `wing_outer_root_right` and 1 `wing_outer_root_left` (next to the centre wing; their inner ends are cut at 8° to fit the bend), 2 `wing_outer_servo` (second from the inside, one each side, same print), 4 `wing_outer_main`, 8 ailerons.

Tailplane and fin are cut from 6 mm foam sheet using the STEP outlines, with a 2 mm carbon rod glued into each leading edge.

## Wing
1. Cut the spar tubes: centre 600 mm, two outers 700 mm. Wear a respirator, gloves and eye protection; wet-sand carbon and never dry-sand indoors.
2. Bend each 120 mm aluminium joiner to 8° around a former. Reject it if it kinks or cracks.
3. Wrap 15 mm of each carbon tube end at the joints with thread and thin CA glue, to stop splitting.
4. Glue the centre segments onto the centre tube, then the outer segments, checking for twist on a flat table.
5. Both wingtips must match: measure incidence at each tip. **Maximum difference 0.5°.**
6. Hinge the ailerons with tape on the top surface. Set travel to 15 mm up and down.
7. Glue the full edge of every segment joint and tape over it. The skin joints give the wing most of its twist stiffness, which ground test G5b checks.

## Fuselage and tail
1. Do this while the sections are still open: glue the payload release under the deck, then screw the release servo to its two rails.
2. Join the three sections with epoxy on a straight edge. The corner tabs align them.
3. Bolt the motor to its plate **first**, then screw the plate to the nose with four M2.5 screws. They sit beside the motor, so it must be 28 mm across or less; the X2216 is 27.5 mm.
4. Slide the boom 160 mm into the tail section. Slide both rod guides on, at 683 and 904 mm from the nose, then the tail mount, centred at 1086 mm. Glue only after the tail is square to the wing.
5. Bolt down the tailplane and fin bracket together with four M3 × 20 nylon bolts. Glue the fin between the bracket cheeks.
6. Glue the horns with their pushrod holes over the hinge line: elevator underneath on the right, rudder on the left. Put a backplate behind each.
7. Aileron servos: lay each on its side with the shaft towards the wingtip and the arm through the cover slot, so the arm swings fore and aft. Fit the tail servos in the side walls, right for elevator (arm down) and left for rudder (arm up). Thread the 2 mm carbon rods through the guides.
8. Glue the six belly skids at 37 mm either side of the centreline: 90–176, 258–318 and 377–395 mm behind the nose. They keep the camera lens 6 mm off the ground. Replace them when worn.
9. Push M3 nuts into the slots from the centre of the fuselage. Bolt the wing on with four M3 **nylon** bolts, 30 mm at the front and 20 mm at the back. They are meant to break in a crash.
10. Check the wing sits 1.5° nose-up compared with the tailplane.

## Payload and pins
1. Make the payload 60 × 60 × 23 mm, soft, with a cord loop on top.
2. Set the release arm hole 14 mm from the servo centre. The pin must clear the loop by at least 3 mm when open.
3. Fit the 3 mm safety pin through both side walls **and the loop**, with a red flag on the end. Pull it only at the final pre-launch check.

## Electronics
1. Keep the GPS and compass at least 100 mm from the battery and motor wires.
2. Bench-test everything with the **propeller off**.
3. Outputs: 1 ESC, 3 and 4 ailerons, 5 elevator, 6 release, 7 rudder. Leave 2 empty. Check these against the leaflet with the board.
   **Set the servo supply jumper to 6 V.** At 5 V the aileron servos have too little margin at high speed.
   Receiver on UART1, GPS on UART3, compass on the I2C pads.

4. Under the deck: ESC at the front, then flight controller with its USB board below it, then release servo and camera. The space behind the camera is reserved for a Remote ID module, which is not fitted. GPS goes on top behind the wing, over the 9 mm cable hole.
5. Battery: sits on 5 mm soft foam (part of the landing protection, not optional), held by two straps.
6. Camera: lens down over the 34 mm window, on foam, held by a strap.
7. Later, when the airspeed sensor is bought: mount the pitot tube on the wing outside the propeller's airflow, and run its tubes through the wing's wiring holes.

## Balance
| Condition | CG behind nose | Battery centre behind nose |
|---|---|---|
| **First flight** | 277 mm | about 126 mm |
| Design point, after flight F6 | 287 mm | about 181 mm |

The measured CG decides; the battery position is only a starting point. Never fly with the CG behind 292 mm.
