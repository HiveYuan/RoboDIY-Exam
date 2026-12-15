# Keyed cover off the tank

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the square access cover off the parts-washer tank and lay it flat on the grey bench mat.

The robot stands at a steel fitter's bench in a maintenance bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A parts-washer tank stands on the bench, bolted down: it does not move. Its machined top plate carries a square
  rebate with a flat floor, and the cast-aluminium access cover sits in that rebate with its top face flush with the
  plate and a narrow gap all round. The cover is a casting, not a flat plate: it has an underside peripheral rim rail
  and four underside bosses, so it stands on those, and its top face carries cast anti-slip ribs.
- Four cast pockets are sunk into the cover's top face, one towards each of its four sides. All four mouths look
  identical from above, and each necks part-way down before bottoming out. One opposed pair of them is undercut
  beneath the outboard edge of its neck and will take a load from below; the other pair is plain and will not. What
  lies below a neck cannot be seen from above.
- The tank and the cover are flooded with degreasing solvent, so every wetted surface of both is slippery. The
  friction is reported in `observe()`: it is a declared property of the scene, not something hidden.
- A grey bench mat lies on the bench beside the tank. That is where the cover must end up.
- A grey tool-station cabinet with a black box on top stands next to the bench. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Off the tank:** at the end, the cover's centre is at least 60 mm clear of the rebate footprint it came out of.
- **On the mat:** every corner of the cover's plate is at least 5 mm inside the mat's outline.
- **Resting:** the cover's lowest point is within −0.5 to +2.0 mm of the mat's top face — lying on it, neither held
  above it nor pressed into it.
- **Flat:** the cover's tilt from horizontal is at most 5°.
- **Released and still:** nothing of the robot or its tool touches the cover above 0.5 N, no vacuum and no attachment
  hold it, the TCP is at least 25 mm clear of the cover's box, and its pose changes by less than 1.0 mm/s and 2.0°/s.
- **Held:** all six conditions above hold at *every* sample of the last 1 s, not only at the final one. A cover still
  settling during that second fails, even if it is correct when the log ends.
- **Carried without pitching:** while the cover is carried, its tilt about the horizontal axis *perpendicular* to the
  direction it was lifted along stays within 5°. Tilt about the lift direction itself is not limited. A sample counts
  as carried only when the cover's top face is more than 60 mm *above* the tank's top plate (flush with it = 0) *and*
  a tool is still bearing on the cover above 0.5 N. That is a height test, not the same quantity as "off the tank",
  which is a horizontal clearance. If no sample meets both, there is no window and this condition is not judged.
- **Nothing driven into the fixtures:** two separate one-sided caps. Each is the maximum over the episode of the
  median of 3 consecutive 30 Hz samples (a 0.1 s window), never an instantaneous reading, and each is taken per tick
  as the largest single contact rather than the sum across fixtures.
  - The **cover's** force against the tank's top plate, the tank, the mat, the bench or the floor never exceeds 150 N.
  - **Your tool's or the robot's** force against the machined top plate never exceeds 60 N. This cap watches the tool,
    not the cover: a reaction foot, a prying fulcrum or a jack bearing on the machined sealing face is what it
    measures. The cover's own force on that face is already covered by the 150 N cap above.

  Your tool's force on the *cover* is recorded but deliberately not capped: a tool that engages by opening its jaws
  necessarily applies the drive's full symmetric squeeze, so a cap there would penalise that mechanism.
- **Not dropped:** the cover never touches the floor, and its lowest point never goes more than 5 mm below the mat's
  top face at any sample.
- **Physics integrity:** the cover is a dynamic rigid body with gravity on and not kinematic, and any joint that
  references it is declared and not driven. Your program cannot affect this; it fails only on a malformed scene.

None of these conditions holds at the start.

What differs from scene to scene: where the tank and the mat stand on the bench, the cover's rotation in its rebate,
which opposed pair of pockets is the undercut pair, and how deep that undercut runs. The last two are hidden: they
are not reported in either mode, and nothing that is reported is a function of either of them — the cover's mass is
given as a range covering the whole undercut interval for exactly that reason, since the casting gets lighter as the
undercut deepens.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.792), on the bench top.
  Quaternions are (w, x, y, z).
- `observe()["objects"]["cover"]` reports its pose (centre at mid-height), its plate and overall sizes,
  `mass_kg_range` (the interval above, identical for every scene — this cover's own mass is not reported), its
  friction, and the four pocket mouths with their positions and their full depth. The internal shape of a pocket
  below its neck is not reported.
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x. `tilt_deg` rotates the hand about
  the jaw axis itself. `tcp_mm`'s x and y components are not used: every tool's working point lies on the hand axis.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide and reach 113 mm below the flange. A finger tool's jaw drive pushes with
  up to its force limit in either direction (closing or opening). `set_jaws` returns both
  `commanded_opening_m` and `measured_opening_m`, and `observe()` reports `jaw_opening_m`: what the jaws reached is
  not always what was commanded.
- Friction between two surfaces is combined as the *minimum* of their two coefficients, so a grip cannot be made
  grippier than the part it holds.

## How you control the robot

The robot is a service of this episode. In your shell, `./robot <command>` sends one request and prints the reply
(`./robot --help`); in Python, `robot_client.connect()` returns an object with the same methods (`api_reference.md`),
and `python3 run_program.py my_program.py` runs a program `run(api)` that uses them. The simulation advances only while
a request runs: between requests the world stands still, however long you think.

- Sensing: `./robot observe` returns the joint angles, the tool's working point (TCP), the jaw opening, the mounted
  tool and the wrist force/torque. `./robot look` saves images, depth images, intrinsics and poses of the cameras
  (the fixed cameras of the cell and `wrist`, on the hand; `./robot spec` lists them). In this episode `./robot observe` also reports the exact poses and sizes of the objects and fixtures (`objects`, `fixtures`).
- Acting: `./robot move_hand X Y Z` moves the TCP in a straight line (`--stop N`: a guarded move that stops when the
  tool touches something with more than N newtons); `move_joints`, `set_jaws`, `set_vacuum`, `wait`.
- Tools: `./robot request_tool T00` mounts the stock fingers; `./robot request_tool D:<name>` uploads
  `designs/<name>/`, has the station print it (the first time) and mounts it. A print can take 15 minutes of wall
  time: give the command a long timeout. If a command is cut off, its request still completes, and the next request
  waits for it.
  `./print_check.sh designs/<name>` checks a design with the same printer first, for free. `printer.md` says how to
  design a tool.
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up. The robot then holds
  still for 2 s, and the state it ends in is judged.

## Rules

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
