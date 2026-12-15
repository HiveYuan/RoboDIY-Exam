# Keyed cover off the tank

| Field | Value |
|---|---|
| Setting / robot | Industrial maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `cover_key`); 1 tool change |
| Hidden property | which opposed pair of the four cast pockets is the keyway pair; the undercut depth inside it (3.0–4.5 mm) |
| Author | Yuan Liu |

## 1. Scenario
A benchtop parts-washer tank (static) stands on a steel fitter's bench, top z = 0.780 m. Its machined top plate is
420 × 340 × 24 mm at z = 0.900 m, with a 241.4 mm square rebate 18 mm deep whose floor carries the cover. The cover is
a cast-aluminium plate 240 × 240 × 18 mm, 1.810–1.813 kg (17.76–17.78 N), seated flush with the plate's top face with
0.7 mm of clearance per side. Its top face carries 2.5 mm cast anti-slip ribs at 12 mm pitch and four pockets on an
80 mm radius, mouths 44 (tangential) × 13 (radial) mm, necking at 6.5 mm and bottoming at 12.5 mm below the top face;
one opposed pair is undercut under the outboard edge of its neck. A 320 × 300 mm grey mat lies on the bench. The cover
is the only dynamic part; every fixture is a static collider of exact PhysX boxes, so no cavity passes through a convex
decomposition, and the cover itself is one rigid body of 75 exact boxes. Declared mechanisms: none — no joint, no
spring, no modelled vacuum. Declared simplification: the tank and cover are flooded with degreasing solvent, so every
wetted surface is mu_s 0.05 / mu_d 0.045 with PhysX friction combine mode "min".

## 2. Goal sentence
"Take the square access cover off the parts-washer tank and lay it flat on the grey bench mat."

## 3. Design intent
A part with nothing to grip and no friction to grip it by. The 0.7 mm clearance leaves no edge; the pockets are
narrower than the closed fingertips; and the solvent film caps any friction-borne lift at 2 × 0.05 × 70 N = 7.0 N
against a 17.8 N cover, so interference and high-friction grips are closed off by arithmetic rather than by judgement.
What is left is the positive geometric undercut in two of the four pockets, and the tool that reaches it has to use the
jaw drive backwards: bosses that enter two opposed pockets closed and hook under their lips when the jaws OPEN. Two
opposed points, not one, because one point cannot react the moment of a 240 mm casting hanging off it.

Two tasks here already lift a flush, handle-less lid off a vessel and set it down: `lid-off-the-coolant-tank` and
`lift-the-dewar-lid`. Both are T-key tasks — one slot, a key through it, a quarter turn to lock, so the tool's second
degree of freedom is the wrist's yaw and the release is a turn back. This task's second degree of freedom is the jaw
stroke run backwards, and closing the jaws releases. The two are not variants of one idea: `lift-the-dewar-lid` puts
exactly this motion in a control (`controls/stock_only.py`: a fingertip in the slot, the jaws opened against its side)
and the lid stays in its collar, because a 4 mm plate edge has nothing to hook under. Here the same motion is the only
one that works, because the pockets have an undercut lip.

## 4. Why the stock gripper fails (measured)
Measured from the Franka finger's **collision** mesh (20.974 × 26.5 × 53.849 mm, watertight), which is 1.96× the
visible finger's volume, so the visible blade is not what PhysX blocks on.
- **Stroke.** An opposed pocket pair is 160.0 mm apart. At jaws = 80 mm one finger's collision mesh spans hand-y
  [39.867, 66.403], so the pair's widest outer span is **132.806 mm — 27.2 mm short**. A diagonal pair (113.14 mm)
  would need a negative opening.
- **Aperture.** Against a 13.000 mm neck the collision mesh admits one stock finger **0.675 mm** pad-width or
  **0.112 mm** edge-on. Measured in scene (`controls/stock_only.py`): commanded 1, 2 and 4 mm below the mouth plane,
  the fingertip stops **0.10–0.17 mm** past it (mean 0.123 mm, n = 3, sd 0.040 mm) — the 0.112 mm prediction falls
  inside the measured range.
- **Friction.** With the cover wetted at mu 0.05 and the jaw drive limited to 70 N per finger, no grip of any shape
  lifts more than 7.0 N. The cover weighs 17.8 N.
- **Vacuum.** Ruled out by the casting, not by the API: the 2.5 mm ribs at 12 mm pitch leave no flat patch wider than
  9.5 mm, below the printer's 10 mm minimum lip, and the surface carries a solvent film. `SEALABLE = {"cover": False}`.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cover_key`
(PA12 finger pair, a boss on each finger that enters a 13 mm neck closed and engages the undercut lip when the jaws
open). One tool change, one print. Wrong designs: anything that grips only from outside; anything that seals; anything
that engages one pocket only — it reaches the mat but fails `cover_carried_without_pitching`.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Twelve, all of which must hold; the same numbers as instruction.md.
- `cover_off_tank` — cover centre clear of the rebate footprint by ≥ 60.0 mm
- `cover_on_mat` — every plate corner inside the mat rectangle by ≥ 5.0 mm
- `cover_resting` — lowest cover point −0.5 to +2.0 mm about the mat's top face
- `cover_flat` — tilt ≤ 5.0°
- `released` — no robot/tool contact above 0.5 N, no vacuum, no attachment, TCP ≥ 25.0 mm clear of the cover's box
- `still` — < 1.0 mm/s and < 2.0°/s, from pose finite differences of the 30 Hz log, never from PhysX velocity
- `hold_1s_final` — all six of the above for the last ≥ 1 s
- `cover_carried_without_pitching` — ≤ 5.0° of pitch about the axis perpendicular to the lift axis, over the carry
  window. The cap, not a measurement: two opposed points measure 0.06–0.32°, a one-point hook 38.17–43.75°, and 5.0°
  sits above the kinematic limit a zero-thickness boss would permit, atan(12.0/160) = 4.29°. Roll about the lift axis
  is a free mode and is diagnostic only. Passes vacuously if the cover was never carried.
- `cover_not_driven_into_fixtures` — ≤ 150 N against tank plate, tank, mat, bench or floor, as the median of 3
  consecutive 30 Hz samples (a 0.1 s window), never an instantaneous reading
- `tank_plate_undamaged` — ≤ 60 N of tool/robot load on the machined sealing face, same 0.1 s median
- `cover_not_dropped` — no floor contact above 0.5 N, and never more than 5 mm below the mat's top face
- `physics_integrity` — the cover dynamic with gravity, no undeclared joint referencing it

The tool-on-cover pair force is reported but is deliberately **not** a predicate: a tool that engages by opening its
jaws necessarily applies the drive's full symmetric squeeze, hard-limited to 2 × 70 N and self-cancelling across
240 mm of casting, so a cap there would penalise the sanctioned mechanism instead of measuring damage.

## 8. Stages
`cover out of the rebate` (the cover's underside up to the tank's top face: an 18.0 mm top-face rise, the full depth of
the rebate) → `cover clear of the tank` (`cover_off_tank`) → `cover on the mat` (`cover_on_mat`, `cover_resting`,
`cover_flat`) → `done` (success).

## 9. What varies between seeds
Tank centre ±10 mm in x and y about (0.420, 0.120); mat centre ±10 mm about (0.400, −0.300); cover yaw ±0.15°; which
opposed pair of pockets is the keyway pair (x or y, 50/50); the undercut depth, uniform on 3.0–4.5 mm. Nothing the
agent can observe is a function of either hidden quantity: the published cover mass is a range over the whole undercut
interval, not the instance value, and `scene.py` asserts this at scene-build time by perturbing the hidden fields and
re-reading the published surface.

## 10. Assets and licences
Own geometry (bench, tank, top plate, rebate, cover, mat, walls, floor, walkway lines) authored in `scene.py`. From the
platform image: ambientCG Metal029 (CC0, bench top); the Franka (Apache-2.0); NVIDIA Skies `carpentry_shop_01_4k.hdr`
and SimReady props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only; NVIDIA Isaac Sim additional
software and materials terms).

## 11. Risks
- A wedge driven into a pocket amplifies the jaw force by 1/(2 sin θ) — 19.1× at 1.5°, so on paper 9.3 N of arm push
  would lift a 17.8 N cover by friction. Measured, it does not: the attempt reaches 2779 N of tool-on-cover load and
  80.10 N of vertical friction share (11.4× the 7.0 N drive ceiling) and raises the cover **0.040 mm**. The geometry is
  why — a 1.5° wedge must enter a 13.000 mm neck already ≥ 11.75 mm thick, leaving 0.209 mm of clearance per side.
- A one-point hook **does** get the cover out of the rebate — measured, not argued: `controls/wrong_tool_hook.py`
  raises it **74.799 mm** above the tank and clears the first stage at t = 29.43 s. What it cannot do is finish the
  carry. The cover hangs at **37.97° median / 38.368° peak** of pitch about the perpendicular axis over a 77-sample
  (2.6 s) carry window, the arm's IK then fails four times reaching the mat at t = 45.81 s, and the run ends with
  roughly **1.9 kN** against the fixtures (cap 150 N) and the cover centre still ~110 mm short of clear. Two runs of
  that same control give 1855.75 N and 1960.12 N for the 0.1 s median (−114.57 and −110.40 mm of clearance), so the
  collision figure is reproducible to about 10 % and no better; the pitch is reproducible to 0.001°, and it is the
  pitch the predicate is built on. So the run fails
  six predicates, not one. `cover_carried_without_pitching` still earns its place: it catches the fault at t ≈ 29–33 s,
  while the cover is up and hanging, and it names the mechanism, where the end-state predicates only record 30 s later
  that the cover is not on the mat.
- The cast ribs do two jobs at once: they rule the vacuum out and they set the depth a hook can engage. Changing the
  rib height changes both.
- The cover rests on 75 box colliders, so the scene uses the platform's `FAST_CONTACTS` path and a contact pair force
  is the total over shape pairs, not the largest single pair.
- A reader of §1 alone would file this with `lid-off-the-coolant-tank` and `lift-the-dewar-lid`, and that reading is
  fair as far as it goes: three flush lids, three vessels, one printed tool and one tool change each. What separates
  them is in §3 and §5 — their actuator is the wrist's yaw, this one's is the jaw stroke — and it has a measurable
  consequence. A T-key's crossbar is 24 mm (`lift-the-dewar-lid`) or 34 mm (`lid-off-the-coolant-tank`) across, where
  these two pockets are 160 mm apart. That is why this is the one of the three that can judge the carried lid's
  attitude at all: over 160 mm a single engagement point pitches 38.368° and two measure 0.265–0.491° across 21 seeds
  (measured), while over 24–34 mm the moment arm is too short for the distinction to exist. Neither of those tasks
  judges attitude, and neither should.
- `cover_not_driven_into_fixtures` matches fixture names by substring and its list holds both `tank` and `tank_plate`,
  so the tank term also sums the tank-plate pairs. The effect is conservative (it can only raise the measured load
  against a 150 N cap), but a reader comparing the two force predicates should know they overlap.
