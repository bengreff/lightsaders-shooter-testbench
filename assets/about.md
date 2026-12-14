# Lightsaders BIOBUZZ turret testbench

FTC team 12928 Lightsaders, 2026-27 season. Three turrets in one simulator, picked from the menu (group "Compare"):
1. **Team turret**: the POLLEN turret on our robot today, decoded from the team's CAD, running the robot's own speed loop.
2. **v5 durable**: our design for both balls (POLLEN and NECTAR), ready to build: the flywheel motor, the squishy feed on its own servo, and ONE hood servo. It is v5 final reinforced to last 10,000 shots with fast POLLEN / NECTAR switching (2026-12-07), and its hood runs a required switching profile.
3. **Passive sprung**: a benchmark only; v4's one hood held by an abstract spring, pushed open by a NECTAR.

- **[Turret comparison](compare/)**: the fair comparison of the three, every number and how it was measured (made 2026-11-19 with the earlier v5: squishy belted to the flywheel, 4 discs).
- **[v5 build pack](build/)**: Turret V5 Durable: what to buy, plates to cut, every print sliced (100 % infill), the assembly steps and the hood's required switching profile. The CAD (SolidWorks, STEP, STL, DXF) is in the team repo: `CAD/mechanisms/Turret V5 Durable/`.

All numbers come from this simulator, an ideal environment: no measurement error and no hardware precision limits, so real life will likely
be slightly lower.

## Turret v5 in detail

Our FTC team's turret shooter for the 2026-27 BIOBUZZ season, for both balls, simulated: the parts that touch a ball, the
mechanisms that move the hood pieces and the frame that holds them (drawn; the robot's goBILDA 3208 gear ring is shown underneath).

## Turret V5 Durable (2026-12-07)
v5 final rebuilt in SolidWorks to last **10,000 shots with rapid POLLEN / NECTAR switching** (our own FE: every printed part at or under
about 25 % of its strength per shot or per switch, every acetal part under 30 %). The ball-contact faces, the drive and the mounting are
unchanged, so the physics here is exactly v5 final's; the drawing is the durable SolidWorks parts. What changed:
- every print solid (100 % infill); the NECTAR tooth's strap 1.5x wider and 3.5 mm deeper, its tongue backed by a 4 mm pad (the base piece
  pocketed to match); the base piece 3.5 mm thicker behind the static NECTAR teeth;
- the top half's acetal plates are 3 layers at the hub (an inner doubler, the +u one a second 40T layer, and an outer layer), the hood gear
  and its pinion 2 layers each (6.35 mm), the pins steel ISO 7379 shoulder screws;
- a doubler plate round the hood servo, the latch ring and the latch pawl doubled, a printed clamp tying the motor can to the servo-side plate;
- **the hood's switching profile is required**: the hood slows into the pins (at most 218 deg/s at 38 deg, 51 deg/s at 182 deg), stays
  gentle while it carries the NECTAR tooth (at most 1930 deg/s2) and lands softly (135 and 186 deg/s). At full servo speed the pins would
  hit at 200-400 N. The testbench runs this profile.

## The design
- **The flywheel motor:** a goBILDA Hogback flywheel (96 mm) with 2 steel discs, on its own goBILDA 5203 motor (HTD 24T:24T).
- **The squishy feed on its own servo** (2026-12-05): a squishy belted to the flywheel jammed and cost consistency on the real robot,
  so the squishy now has a goBILDA 2000-0025-0004 Super Speed servo (continuous mode; 290 rpm with no load, as Ben saw it), geared up
  48T : 30T (1.6x: 464 rpm with no load). It holds each ball in the nip and feeds it only when the robot fires: slow and precise. Below about 300 rpm a POLLEN fed
  at a low wheel speed stalls before the flywheel takes it (25 of 60 jammed at 230 rpm, 0 of 60 from 368 rpm up in this simulation).
- **One hood servo** (goBILDA 2000-0025-0003, 25-3 Speed, at 6 V through a REV Servo Hub or servo power module) turns a 40-tooth
  sector gear on the flywheel axle (1.333 : 1; gear and pinion 2 layers each), so 213 deg of hood travel is 284 deg of servo.
- **The flywheel: 1 Hogback + 2 steel discs, and our own speed loop**, on the motor as fitted to our robot's logs. Every 10 ms, from
  the encoder's whole ticks, the battery voltage and the robot's own feed command: the motor model predicts the speed (corrected by
  what the loop has learned the model misses), the ticks correct it, smoothly while the wheel runs steady and quickly just after a
  ball is fed; the motor gets the feedforward for the target speed + a proportional term + an integral that learns only while the
  wheel is steady (a shot never winds it up); full power when more than 3 % low; "ready" = within 0.5 % for 50 ms. Its motor model
  is deliberately 3-30 % off, so the simulation does not flatter it. After a shot it stays at full power until the speed it
  predicts 20 ms ahead is within 0.3 % of the target (no slow tail, no overshoot from its own lag). After a NECTAR shot at 3000 rpm the
  wheel comes back within 0.5 % in 0.28 s with 5 rpm of overshoot and then holds within about 5 rpm (the team's hub loop,
  160 / 0 / 0 / 15.2, sits 15-20 rpm low). Full power is the limit: about 0.3 s to put back what a ball takes.
- **Every hood part turns about the flywheel axle** on ball bearings, with arms on both sides of the flywheel, and every
  ball-contact face is a surface of revolution about that axle:
  - **POLLEN hood** (yellow): face radius 118.3 mm, trough section radius 39.9 mm, 73 mm wide. Two parts: a lower half (the
    entry plus two side teeth) and a top half (one central tooth, on the gear).
  - **NECTAR hood** (blue): face radius 135.85 mm, section radius 50.6 mm, 86 mm wide. Two static side teeth on a solid
    support with feet down to the turret gear, and one central tooth that rests and slides on that support.
  - The POLLEN parts sit 0.5 mm under the NECTAR faces: the NECTAR hood backs the POLLEN hood.
- **One pin per side does three jobs:** it rides a slot in the lower half's hub (it lifts the lower half up and brings it
  back over the top), it works the lower half's latch, and it pushes the NECTAR arm (the hook).
- **The lower half is latched, positively (no springs, no magnets, no gravity):** a pawl on its hub has a closed track the
  pin runs in. While POLLEN shoots, the track is concentric with the axle, so the pin stops the pawl turning either way and its
  hook stays behind the end of a fixed ring; the balls' push goes through the hook into the ring and the pawl's pivot. To switch,
  the track bends: the pin turns the pawl and draws the hook in under the ring. While carried, the ring keeps the pawl turned, so
  the lower half is locked to the top half (about 1.5 deg of play) and cannot drop over the top. Built to last: the ring is acetal
  on steel standoffs (doubled: 2 layers, and 2 pawl layers), the lower half's rest stops are solid cheeks of the NECTAR support, the
  ring's end is fitted to the hook (no play), the pins are steel shoulder screws clamped through the top half's 3-layer plates and
  the pawl turns on a goBILDA standoff.
- **One servo does every change:**
  - 0-31 deg: POLLEN exit angle (about 56-88 deg), only the central top tooth moves;
  - 31-38 deg: the pin turns the latch open; from 38 deg it lifts the lower half; both swing up over the flywheel;
  - from 182 deg they push NECTAR's central tooth out: NECTAR exit angle about 58-88 deg.
- **Switching POLLEN to NECTAR** follows the required profile: about 0.7-0.8 s each way (the optimiser's settle 0.68-0.78 s; here the hood
  reaches its target within 0.5 deg in about 1.0 s, and a MIXED burst feeds a ball every 0.75-0.79 s), from the servo's catalogue torque and
  speed, the durable hood parts' weight and inertia, and guessed loop gains. (v5 final switched at full speed in 0.48-0.58 s: the profile
  is what lets the parts last.) **MIXED** fires POLLEN, NECTAR, POLLEN, NECTAR in real time: the hood swings as soon as a ball has left it.

- **The frame:**
  - every acetal part (side plates, hood plates, latch, gears) is 1/8 in (3.175 mm; Ben 2026-12-05: "plenty sturdy"); the two side
    plates sit only over the bore, no tie: the two axles clamp them and they screw to the base;
  - ONE printed base piece: the bore ring, the static NECTAR teeth, the NECTAR support and the side plates' ears, screwed to the
    gear ring;
  - the flywheel axle is a goBILDA 12 mm REX shaft, with 12 x 21 mm bearings in every plate;
  - the motor sits behind the bore, 24T:24T HTD 5M on a stock 275 mm belt;
  - the squishy is fixed (8 mm REX in bearings in both plates); its servo's ears are screwed flat to the inside of the -u plate
    (4 x M4 through bolts with nyloc nuts), its case out through a window; a 1906 servo hub carries the 48T aluminium gear, which meshes a 30T
    steel gear on the squishy shaft (31.2 mm centres);
  - the hood servo is screwed to its plate on 4 standoffs, a doubler plate round its window; a printed clamp round the motor can
    is tied to the servo-side plate by 2 goBILDA 38 mm standoffs;
  - the side plates are the turret's own outline: the FLOWER funnel's mounting shapes were removed on 2026-12-14;
  - the base's 2 NECTAR side teeth are bolt-on 5 mm solid liners (a reprinted liner changes the NECTAR squeeze); squeeze POLLEN 1.5 mm,
    NECTAR 3.0 mm (2026-12-14).
- **Mass:** 3.06 kg (SolidWorks, 2026-12-14; prints solid, 100 % infill; the robot-side drive not counted); v5 final 2.68 kg, the 12-07 durable 3.15 kg. The team's POLLEN turret is 1.27 kg (counted from its CAD, prints at 1.0 g/cm3).

## Measured in this simulation
| | |
|---|---|
| Calibration grid (both balls, 1600-4400 rpm, every hood setting, 6 shots a point) | 1404 shots, 0 jams |
| TARGET check: 60 random targets per ball, each fired 4 times | the map's own error (rms): POLLEN 0.31 % speed / 0.38 deg, NECTAR 0.26 % / 0.24 deg; shot-to-shot spread of the balls themselves: POLLEN 0.31 % / 0.45 deg, NECTAR 0.26 % / 0.38 deg; 0 jams in 464 shots |
| Mechanisms + frame over the whole servo travel | no part touches another; every part at least 1.2 mm from the balls |
| Reach from the swivel axis (R105, 228.6 mm) | 173.9 mm at most |
| Six balls of one kind in a row (6.0 m/s at 65 deg; 9 bursts each; v5 final, the same ball physics) | POLLEN 1.52 s, NECTAR 1.58 s from the first exit to the last (means), 0 jams in 108 balls; speed error 0.27-0.36 % rms, elevation 0.61-0.66 deg. With the durable hood (one burst each, 2026-12-07): POLLEN 1.49 s, NECTAR 1.69 s, 0 jams |
| MIXED P N P N P N with the switching profile (TARGET 6.0 m/s at 72.5 deg; one burst, 2026-12-07) | 3.85 s from the first ball's exit to the last (a ball every 0.75-0.79 s), 0 jams; speed error -0.28..+0.69 %, elevation -0.91..+0.21 deg |

## What is NOT verified
- Nothing here has been built. The frame's goBILDA parts are placed from their own CAD (every fastener checked engaged in the team
  CAD); the bearings' flanges and the hub bolt patterns are to check against the bought parts. The hood parts, the latch and the pin follow the servo angle in this model; their contacts
  are checked as solids (no overlaps over the whole servo travel), not simulated as forces.
- **The feeder below the turret must push each ball up until it is seated in the squishy's nip.** Tested 2026-12-05 (same seeds, 52 balls
  of each kind): balls pushed up from a random point of the bore at 0.5-2 m/s, tilted up to 10 deg, until seated: 0 jams (also with the
  measured ball-size spread, sd 0.53 %); a ball that only reaches the squishy and is left to it: NECTAR 51 of 52 jam (the old squishy
  belted to the flywheel: 17 of 52). The squishy cannot draw a NECTAR in from a first touch. The feeder itself is not designed yet.
- The durability numbers are our own FE (voxel, checked against beam theory) with the switching loads from a simulation of the hood's
  real follower bodies; nothing has been fatigue tested. They hold only with the switching profile in the robot code.
- 1/8 in side plates: the motor clamp now ties them together (side plates 11 -> 5 % of their strength in a 1 g jolt, FE).
- The squishy's stiffness is fitted to one hand measurement; its deepest squash (33 mm here) is a guess.
- The squishy servo is modelled at 290 rpm with no load (Ben; goBILDA's catalogue gives that at 7.4 V, 230 at 6 V) with the catalogue's
  matching torque and currents (a straight torque-speed line); its rotor inertia is a guess. At 230 rpm (1.6x: 368) it also fed with 0
  jams; below about 300 rpm at the squishy POLLEN starts to stall.
- The hood servo's loop gains and rotor inertia are guesses, and the hood is rigid against the balls here: how far a real servo
  gives under the ball's push is not measured. Our speed loop runs in this simulation; the robot's code does not run it yet.
- The ball, tread and air laws are the testbench's (calibrated against the goBILDA StarterBot launcher's shots and our
  ball measurements); this geometry has never met a real ball.

## How this page works
MuJoCo 3.13 compiled to WebAssembly runs the same model file as our Python bench; three.js draws it. TARGET mode solves
wheel speed and hood angle from the variant's calibration; DIRECT mode lets you set them yourself.
