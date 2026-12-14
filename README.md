# SunramSim

A browser-based simulator for the Sunram family of MRI-guided biopsy robots. It currently models:

- **Sunram 1**: a 7-DOF robot made of a pneumatic hexapod plus a needle-insertion stage.
- **Sunram 2**: a 5-DOF parallel robot. Five racks, driven by linear stepper motors housed in balls in the base, carry the needle holder. Videos: [latest version](https://utwente.yuja.com/V/Video?v=714565&node=3442442&a=36043757), [earlier version with a different needle holder](https://utwente.yuja.com/V/Video?v=714564&node=3442432&a=89843536).
- **Sunram 3**: the successor of Sunram 2, with universal joints instead of ball joints in the base.
- **Sunram 4**: a 4-DOF serial robot: a cart on a rail, two revolute joints driven along curved racks, and needle insertion.
- **Sunram 5**: the successor of Sunram 4. Its cart swings on a curved rail around the breast holder and slides sideways on that rail.
- **Sunram 6**: a prototype with a turntable on the swinging cart, so the needle can point in any horizontal direction. It was partly built but never finished: the optical-fibre position sensors in each axis were hard to assemble and maintain.
- **Sunram 7**: the successor of Sunram 6, with the same 5-DOF chain (swing, turntable, lifter, platform, insertion).
- **Mamri385**: a 6-DOF articulated arm (yaw, shoulder, elbow, forearm roll, wrist, flange roll) with exchangeable needle end-effectors on its flange, plus needle insertion.
- **Mamri457**: a 5-DOF articulated arm on a geared turntable (yaw, shoulder, elbow, wrist, flange roll) with the same end-effectors, plus needle insertion.

Sunram 1–4, Mamri385 and Mamri457 have no biopsy gun (yet): they only hold a needle, and the procedure ends with the needle tip at the target. Sunram 5, 6 and 7 carry a two-stage pneumatic biopsy gun. When fired, the inner needle shoots forward first, then the outer needle follows. The outer needle cuts off the tissue that sits in the sample notch of the inner needle. Each needle rides on a blue piston, which has 21 mm to travel between the rear and front walls of its chamber in the needle holder. The gun starts cocked: both pistons are against the rear walls. After the biopsy, the sampled core is shown in orange once the needle has been withdrawn.

The app opens with Sunram 7 (or the robot you last used) and a **Get started** panel that walks you through a biopsy:
add an MRI scan, choose a target, position the robot, plan the needle path and perform the biopsy.
Every robot starts with its needle tip at home above the same point on the floor, so switching robots keeps the scene in place.
All other panels (MRI scan, Robot, Joint control, End-effector pose, Biopsy, Help) start collapsed.

Buttons in the 3D view control objects directly:
- **Enable robot position gimbal** (at the robot base): move and rotate the whole robot.
- **Enable joint control** (between base and platform): sliders for each motor and, on Sunram 5–7, for the biopsy gun's needles, with **Fire** and **Cock** buttons. The pop-up stays put while you drag one of its sliders.
- **Enable end-effector gimbal** (at the needle tip): move and rotate the needle tip; inverse
  kinematics rejects poses the robot cannot reach and names the limiting joints.
- **Enable gimbal** and **View settings** (at the scan): move and rotate the scan, and adjust
  brightness, contrast and slice positions. The full settings stay in the MRI scan panel.

The chosen robot and the display, motion and biopsy options are remembered in the browser, so a reload brings them back; **Reset to default** (top bar) forgets them.

All robot parts are drawn opaque, even those that are clear or translucent on the real robots; tick **Semi-transparent robot** (Robot panel) to see through the whole robot. Curved CAD surfaces are shaded smoothly (normals are averaged except across edges sharper than 30°), and needles are drawn light so they stand out against the dark background.

With a mouse a gimbal shows its move arrows and rotation rings together; on touch screens it shows
one at a time, with a button to switch. Esc turns the gimbal off.

Features:

- **Joint control**: every motor's position. They can optionally snap to the motor step size ("Discrete motor steps", off by default).
- **End-effector control**: inverse kinematics for the needle-tip pose, by sliders or the gimbal. The sliders and gimbal set a desired pose (setpoint); when it is out of reach the robot moves to the nearest reachable pose (damped least squares from the current joints, within the joint limits) and the setpoint is drawn as a semi-transparent copy of the end-effector.
- **Reachable workspace** (Robot panel): needle-tip positions as points coloured by height (blue low, red high). *Any needle direction*: joint values within their ranges, insertion included, that pass the robot's own checks (40 000 points): mostly random steps from poses already found valid, so that parallel robots (whose random leg lengths rarely fit together) fill their workspace too, plus uniform samples of the joint ranges. *Current needle direction*: those of them that the planner can also reach with the needle along its current direction (5 000 points; slower, as each one needs an IK solution). *Update* samples again, for example after moving the needle.
- **Image data**: a DICOM series (files, folder, or drag-and-drop) or the built-in synthetic prone
  breast phantom, shown as slice planes in 3D and in a dock with axial, coronal, sagittal and
  needle-aligned views.
- **Biopsy workflow**: pick a target (and optionally an entry point), plan the trajectory, then
  **Align → Insert → Fire → Retract** (robots without a gun skip Fire). Moves run at the motor step
  rate. Afterwards it reports how well the specimen notch, or the needle tip, lines up with the target.

## Running

The app has no build step and no external network dependencies (three.js and dicom-parser are in `vendor/`). Serve the folder with any static web server:

```sh
python3 -m http.server 8000      # then open http://localhost:8000
```

It also works on GitHub Pages. Opening `index.html` from `file://` won't work, because ES modules need HTTP.

**Loading a scan from a link:** `?scan=<manifest URL>` loads a DICOM series on start. The manifest is JSON with a
`files` list of DICOM file URLs relative to the manifest (`{"title": "...", "files": ["dicom/0001.dcm", ...]}`);
the server must allow cross-origin requests. The TechMed scans browser on the CloSer server makes such links
(*Use in… → Open in SunramSim*); they stay valid for 24 hours.

Tests (Node ≥ 18):

```sh
npm test                                  # kinematics: IK/FK round trip, needle planning
node tests/make-test-dicom.mjs out-dir    # writes an oblique test DICOM series from the phantom
```

## Coordinate frames

| Frame | Definition |
|---|---|
| Room | The 3D scene ("world"), mm, +z up. The robot starts with its home needle along +x. |
| Scan | DICOM patient frame **LPS**, mm, placed in the room by the scan gimbal. Targets and plans live here. By default the scan is turned so that the patient's up side (from the patient position: prone ⇒ posterior, +Y) points to the room's +z, with LPS x along the room's x (lying on the side: LPS z along x). |
| Robot base | Every robot: +z up, +x along the needle at home (Mamri385: in its ready pose). Sunram 1: origin at the centre of the base plate's top surface, the base plate drawing and STEP frame model turned 180° about z. Sunram 5–7: on the floor under the curved J1 rack at zero swing, 260 / 280 / 264 mm from the swing axis (`baseOrigin`; the CAD frames have their origin on the swing axis). Sunram 2–4: as in the robot files (CAD frames). Mamri385: on the floor at the centre of the pedestal, +x the way the shoulder and elbow tilt the arm at zero yaw. Mamri457: on the floor at the turntable's axis, +x the way the arm tilts at zero yaw, the turntable's motor on the +y side. |
| Platform / flange | The moving part that carries the needle (`homePlatform` in the robot file): the hexapod platform for Sunram 1 and the platforms of Sunram 2–7, level at home with +x along the needle. Mamri385 and Mamri457 have no platform: they use their flange frame, at the centre of the flange face (the top of the J6 ring) on the J6 axis, with the needle along +z. At home that frame has the robot base frame's orientation. The readouts call it "Flange" and give its roll/pitch/yaw relative to home. |
| Needle | Tip at zero insertion (`needle.origin`, platform or flange frame), moving along `needle.dir`. |

The 3D view draws four of these frames, with red, green and blue arrows along their x, y and z axes: the room Ψ<sub>w</sub> (world), the robot base Ψ<sub>r</sub>, the scan Ψ<sub>m</sub> (MRI, at the LPS origin; for now drawn level with the room, z up, at the default placement, and turning with the scan, rather than along the LPS axes) and the end-effector Ψ<sub>e</sub> (at the needle tip, oriented as the platform, as the end-effector gimbal is). "Show coordinate frames" in the Robot panel turns them off. Ψ<sub>m</sub> only shows once a scan is loaded. Frames whose origins coincide share one label (for example "Ψ<sub>w</sub>, Ψ<sub>m</sub>" before a scan is placed). While a gimbal is on, the frame under it is hidden, and buttons that would cover its handles move beside its outer ring. The floor grid is fixed in the room, at the floor height of the robot's default placement, so it stays put when the robot is moved or rotated; the scan's outline box moves only with the scan.

Joint vector `q = [L1 … L6, d]`: L1–L6 are the leg lengths (mm, base ball-joint centre to platform ball-joint centre) and `d` is the insertion depth (mm).

## Sunram 1 geometry: status

`js/robots/sunram1.js` documents where each number comes from.

**From CAD:**
- The six base ball joints. They sit on a 100 mm radius every 60°, as in the base plate drawing (`Delrin_6mm_base_plate_round.cdr`), and the SolidWorks frame model (`Stormram1_frame_step.STEP`) agrees exactly.
- The 10° tilted base cups.
- The rack, motor and ball dimensions, and which platform ball each leg connects to.
- The base plate outline and holes, in `js/robots/sunram1BasePlate.js`.
- The platform plate (`Oct27_Delrin_6mm.cdr`): a three-armed plate whose arms are 120° apart, in `js/robots/sunram1PlatformPlate.js` (generated with `tools/export_sunram1_platform.py`).
- The home pose: platform level, each arm above the base-ball pair of its two legs, all six legs at 150 mm (mid-stroke).
- The base frame is the base plate drawing turned 180° about z, so that +x points along the needle at home, as for the other robots.
- The needle holder parts (`back_holder.STEP`, `biopsy_hole_mount.STEP`), in `models/sunram1/needleHolder.stl` (generated with `tools/export_sunram1_needle_parts.py`). The back holder's socket (18.8 mm outside, 12.8 mm inside) holds the rear of the 12.8 mm needle handle, and the hole mount's countersink takes its front, with the 5 mm needle running through the mount's nozzle (its hole is 4.5–5 mm). Both ride on the insertion carriage. The needle axis is 52.5 mm above the rail, as the back holder sets it; the hole mount stands on an 18.5 mm block so that both line up.

**Still provisional:**
- Which platform holes carry the balls. From photos, each pair sits close together a row in from the arm tip; the model uses 120 mm from the centre, ±15 mm across the arm.
- The leg stroke limits: 75–225 mm, with the racks lengthened from 130 to 170 mm. The platform ball clears the motor top at 75 mm, and the rack end stays past the pinion at 225 mm.
- The ball-joint angle limits.
- The needle axis position on the platform and the stroke (insertion −60 to 140 mm; home at 0). The rail and its motor are still drawn as simple boxes.
- The motor step size and step frequency.
- The motor orientation: at home each motor's long axis points to the robot centre, and the rack runs 20 mm off-centre with the motor body extending outward (from photos).

`tools/cdr_contours.py` converts CorelDRAW laser-cutting drawings into contours in mm, with holes detected as circles. It needs `cdr2xhtml` from libcdr (`apt install libcdr-tools`).

## Sunram 2 geometry: status

`js/robots/sunram2.js` holds the parameters, taken from the SolidWorks model (`Stormram2.STEP`):

- **Base:** five ball motors (R22.5). Motors 1–4 sit at (±22.5, ±40, 73.2) mm and motor 5 at (−59.5, 0, 63.2) mm, in a base frame with its origin on the floor under the stand, x along the needle and z up.
- **Needle holder:** a front and a rear compound ball (R9), 45 mm apart on the needle axis. Racks 1 and 4 end at the front ball, racks 2 and 3 at the rear ball.
- **Hinge:** rack 5 ends in a hinge 14.5 mm behind and 10 mm below the front ball, with its axis perpendicular to the needle. The hinge keeps rack 5 perpendicular to its axis, which fixes the needle's roll. Five rack lengths plus this condition give the holder's full pose.
- **Insertion:** there is no separate insertion motor. The planner moves the whole holder along a straight line over the insertion distance, and checks that every pose on that line is reachable.
- **Display:** the 3D view uses the CAD meshes in `models/sunram2/`, coloured like the real robot; the ball motors are shown grey so they stand out from the white stand. `tools/export_sunram2_meshes.py` regenerates them from the STEP file.

**Still estimates:**
- Stroke limits: racks 1–4 from 40 to 95 mm, rack 5 from 45 to 140 mm.
- Base ball-joint tilt limit: 45°. The socket bore would stop the rack tail at about 49°.
- Motor step size and step rate.

## Sunram 3 geometry: status

`js/robots/sunram3.js` holds the parameters, taken from the SolidWorks model (`Stormram3_Assembly.STEP`). Sunram 2 and 3 share the five-rack kinematics in `js/robots/fiveRackRobot.js`.

- **Universal joints:** each motor block turns about a second axis in a green carrier, which turns about a first axis along the robot's y. The joint centres sit at (±27.5, ±40, 60) mm for the front and rear pairs and at (−82.5, 0, 60) mm for motor 5.
- **Shared carriers:** the two front motors share one carrier, and so do the two rear motors. Each pair of racks therefore lies in a plane through its carrier axis.
- **Needle holder:** the front and rear compound balls are 55 mm apart. Rack 5 ends in a centre joint, a hinge to the holder plus an eye pin, at (−19, 0, −13) mm from the front ball.
- **Roll:** rack 5 cannot twist in its base universal joint, so the hinge axis must stay in the plane of rack 5 and the base axis. That fixes the roll.
- **Check against the CAD model:** forward kinematics from the five rack lengths of the STEP pose reproduces the model's holder joints within 0.05 mm.
- **Home pose:** needle horizontal, and the front (and rear) rack planes vertical.
- **Display:** CAD meshes in `models/sunram3/`, coloured like the real robot: grey frame, lime carriers, blue motor blocks, white racks, clear resin holder. `tools/export_sunram3_meshes.py` regenerates them from the STEP file.

**Still estimates:**
- Stroke limits: racks 1–4 from 40 to 95 mm, rack 5 from 50 to 160 mm.
- Universal-joint ranges: carriers ±35°, rack swing ±25° around home.
- Motor step size and step rate.

## Sunram 4 geometry: status

`js/robots/sunram4.js` holds the parameters and kinematics, taken from the SolidWorks model (`Stormram4.STEP`).

- **Joint 1 (linear):** a cart slides along the base rail (robot y), from −84 to 82 mm.
- **Joint 2 (revolute):** a lifter turns about an axis along y on the cart, from 0.5° to 61.5°.
- **Joint 3 (revolute):** the platform turns about a parallel axis on the lifter, 50 mm further on, from 0.5° to 61.5° (positive tilts the platform up, the opposite of the CAD model). While the lifter is below about 39°, the platform's motor housing hits the cart's rack beyond about 37°; the simulator enforces this.
- **Joint 4 (linear):** the needle holder slides along the platform. This is the insertion.
- **Revolute ranges:** at the top, each motor's centre reaches the end of its 80° curved rack. At the bottom the parts rest on each other (collision checks of the CAD meshes).
- **What the needle can do:** it always stays perpendicular to the rail. The cart sets its sideways position, the two revolute joints set its height and pitch (up to about ±42.5°), and joint 4 inserts it.
- **Home pose:** the lowest position: lifter and platform down, needle horizontal and centred over the rail.
- **Tip solver:** given a tip position and pitch, the joints follow in closed form (two solutions; the reachable one closest to the current joints is used). Yaw and roll cannot be changed.
- **Check against the CAD model:** forward kinematics from the STEP pose's joint values reproduces the model's needle tip within 0.05 mm, at the same pitch.
- **Display:** CAD meshes in `models/sunram4/` (clear amber resin parts, clear acrylic rail and racks, steel needle). `tools/export_sunram4_meshes.py` regenerates them from the STEP file.

**Still estimates:**
- Insertion range: 0–100 mm, while the holder's 106 mm rack stays engaged with the platform's motor.
- Motor step sizes and step rate.

## Sunram 5 geometry: status

`js/robots/sunram5.js` holds the parameters, taken from the SolidWorks model (`Sunram5.STEP`). Sunram 4 to 7 share the serial kinematics in `js/robots/serialRobot.js`.

**Joint ranges.** Each motor may run until its centre reaches the end of its rack, so at least half of the motor still engages the rack. A joint stops earlier where parts collide; collisions were checked on the CAD meshes. The pistons in the STEP file are not all in place, so motor positions come from the motor housings.

- **Joint 1 (swing):** the cart motor runs on a curved rail (radius about 260 mm) around the vertical axis through the breast holder. Range −23.3° to 22.8°, set by the ±23.0° rack on the base.
- **Joint 2 (slide):** the cart slides sideways on the cart motor, driven along a 68 mm straight rack on the cart. Positive is to the right, looking along the needle. Range −33.5 to 34.3 mm.
- **Joint 3 (lifter):** turns about an axis along y, driven along a curved rack on the cart. Range 0–57°. At 0° the lifter's rack meets the cart's rack at the top of their arch; at 57° the motor's centre reaches the end of the cart's rack.
- **Joint 4 (platform):** turns about a parallel axis 62 mm further on, driven along the lifter's curved rack. Positive moves the platform's motor up the rack, which tips the needle down. Range 0–43°; beyond these angles the platform hits the lifter (the rack alone would allow −14° to 60°). With the lifter below 4°, the platform already hits the cart at 38°.
- **Joint 5 (insertion):** the needle holder's straight rack runs through the needle motor. Range −37 to 19 mm. Forwards, the holder's front stop meets the platform (hard contact at 19.2 mm); backwards, the front end of the holder's rack reaches the centre of the platform's motor.
- **Aiming:** the needle runs through the hole in the blue outer needle base. The swing sets the needle's horizontal direction, and the slide shifts the needle line sideways until it passes through the target. So the direction is free within the swing range.
- **Check against the CAD model:** in the model, the cart has swung 1.42°, and the slide, lifter and platform are at zero. The model's needle axis is reproduced.
- **Display:** CAD meshes in `models/sunram5/` (frosted and clear parts, blue needle bases; the cart motor and the cart are separate bodies). `tools/export_sunram5_meshes.py` regenerates them; the pistons and seals inside the motors are left out.
- **Biopsy gun:** the blue inner and outer bases are the gun's pistons, the same design as Sunram 7's. They carry Sunram 7's inner and outer needles, seated in them as in Sunram 7 (`tools/export_sunram67_meshes.py` writes the needles). In the model the pistons sit 19.4 and 6.1 mm ahead of their cocked places.

**Still estimates:**
- Motor step sizes and step rate.

## Sunram 6 and 7 geometry: status

`js/robots/sunram6.js` and `js/robots/sunram7.js` hold the parameters, taken from the SolidWorks models (`Sunram6.STEP` and `S7_Assembly.STEP`). The serial kinematics in `js/robots/serialRobot.js` gain an optional turntable joint.

- **Joint 1 (swing):** the cart runs on a curved rail around the breast holder. The range is where the cart reaches the ends of the rail: Sunram 6 −18.3° to 15.3°, Sunram 7 ±13.35°.
- **Joint 2 (turntable):** turns about a vertical axis on the cart, 230 mm (Sunram 6) or 228 mm (Sunram 7) from the swing axis. On Sunram 6 it hits the rack on the base beyond ±21.5°.
- **Joints 3 and 4:** lifter and platform, as on Sunram 4 and 5. The axes are 70 mm (Sunram 6) or 60 mm (Sunram 7) apart. On Sunram 7, as on Sunram 5, a positive platform angle moves the platform's motor up the lifter's rack.
- **Joint 5:** needle insertion. On Sunram 6 the holder's motor runs along a 161 mm rack on the platform. The range is −13.5 to 147.5 mm, until the motor's centre reaches an end of the rack; no parts collide along the way.
- **Aiming:** with the turntable, the needle's heading is free. When you aim at a target, the robot looks for the swing angle at which the needle line passes the target; the turntable takes the rest of the heading.
- **Check against the CAD models:** the parts are modelled in one frame at a joint pose read from consecutive parts. The simulator reproduces the models' needle tips to within 1 mm (the bevel).
- **Biopsy gun:** the inner needle is 185 mm long with an 18 mm sample notch, 6 mm behind its tip. The outer needle is 145 mm long. Both are taken from the models. Each blue piston has a 21 mm stroke in its chamber. In the models the pistons are not cocked: Sunram 6's are 20 mm ahead of their cocked places, and Sunram 7's are 8.8 mm (inner) and 3.4 mm (outer) ahead.
- **Display:** CAD meshes in `models/sunram6/` and `models/sunram7/`. `tools/export_sunram67_meshes.py` regenerates them.

**Still estimates:**
- Colours: no photos yet.
- Turntable range of Sunram 7: ±30°.
- Lifter and platform ranges: Sunram 6 0–45° and 0–45°, Sunram 7 0–60° and 0–60°. On both, positive platform angles move its motor up the lifter's rack.
- Home (Sunram 4–7): the lowest position, lifter and platform at their lower limits with the needle horizontal.
- Insertion range of Sunram 7: −110 to 20 mm.
- Motor step sizes and step rate.

## Mamri385 geometry: status

`js/robots/mamri385.js` holds the parameters. The kinematics are in `js/robots/armRobot.js`. The parts come as STL files with an offset per part (`stl_offsets.json`) that puts each one in its link frame, at the centre of its housing on the joint axes. `tools/export_mamri385_meshes.py` writes them to `models/mamri385/` and also makes a simple needle. It adds small corrections measured from the meshes (circle fits of the bearing seats and bores), so that every frame lies exactly on its joint axes. The J1–J3 bores are 0.35 mm above the given origins. J4's frame is moved 5.71 mm, so that it starts at the elbow centre. The z axes of J5, J6 and the guide are 0.3 mm off in x and y.

- **Chain:** J1 turns the shoulder housing about the vertical axis. J2 (shoulder) turns the upper arm about the housing's y axis, through the same centre. J3 (elbow) sits 150 mm up the upper arm, also about y. J4 rolls the forearm about the elbow housing's z axis. J5 (wrist) sits 150 mm along the forearm, about y. J6 rolls the flange ring about the wrist's z axis. The last joint inserts the needle along the line the mounted end-effector gives. Positive J2, J3 and J5 tilt the arm towards +x. At zero joints the arm stands straight up.
- **Inverse kinematics:** closed form. Axes 1 and 2 meet in the shoulder, and axes 4–6 meet in the wrist centre. Of the up to eight solutions, the one closest to the current joints is used. When the needle runs along the flange's axis (no end-effector, or the guide), the planner keeps J6 at its ready value, because rolling about the needle does not move the needle line. Otherwise (the motorized needle) the flange takes the ready pose's orientation, turned the shortest way onto the needle direction. The arm holds still while the needle is pushed in from its retracted place.
- **End-effectors:** chosen with *End-effector* in the Robot panel (only shown for robots that have them), *None* by default. Each one sets the needle line in the flange frame (`endEffectors` in the robot file):
  - *None*: the tool point (Ψ<sub>e</sub>, the needle line's start at zero insertion) is the flange frame's origin, the centre of the flange face, and the line runs along the flange's axis.
  - *Needle guide*: the guide and a needle along the flange's axis; the tip at zero insertion is 34.5 mm above the flange face, at the end of the guide's tube.
  - *Motorized needle (rack)*: from `Motorized_Needle_EndEffector.STEP`. The dovetail mount and the rack housing are one part fixed to the flange (the dovetail's bottom face on the flange face, its holes on the ring's). The rack (dark green) carries the needle and slides along the flange's +x with the insertion joint; the needle runs along +x through the bore in the housing's front post, 43 mm above the flange face. Its own ready pose has J5 at −90°, so that the flange faces up and the needle is level along +x. `tools/export_mamri385_endeffector.py` writes its meshes.
- **IK configurations:** a pose has up to eight joint solutions: shoulder facing the wrist or flipped (J1 + 180°, reaching back over the top), elbow up or down, wrist flipped or not (J4 + 180°, with J5 and J6 mirrored). Preferred: shoulder facing, elbow up (J3 ≥ 0), J4 near 0. Three checkboxes in the End-effector pose panel (*Shoulder flipped*, *Elbow down*, *Wrist flipped*) show the current configuration; switching one moves the arm to the same needle-tip pose in that configuration, or names the joint limits that rule it out. The sliders, the gimbal and the planner keep the current configuration.
- **End-effector pose sliders:** they span the whole workspace (x and y ±550 mm, z −450 to 650 mm; roll and yaw ±180°, pitch ±90°), absolute in the base frame, with the angles from home as in the readouts.
- **Home:** all joints 0: the arm straight up, as in the CAD model. **Ready pose** (`ready` in the robot file): J2 20°, J3 70°, other joints 0, the arm bent forward with the needle level along +x. The app places the robot and the scan, sets the default needle direction and centres the Cartesian sliders from the ready pose (other robots use their home pose), and the planner starts its search there.

**From the parts:**
- The meshes and their link frames.
- 150.00 mm between the pivots of the upper arm and of the forearm.
- The shoulder axis is 50.00 mm above the floor. The pedestal's column runs through the J1 housing's bore, and the pedestal's motor sits on top of it. The housing's bottom face rests on the pedestal's step at z = 20, and its top face meets the motor at z = 80.
- The forearm's lower end is the same design as the top of the pedestal: its column runs through the elbow housing.
- The flange face (the top of the J6 ring, where the flange frame sits) is 36.00 mm above the wrist centre, flush with the top of the wrist's output hub. The ring's bottom face sits on the wrist housing's face 2 mm above the wrist axis. The ring's own mesh frame is 14.17 mm below the flange face.
- The guide (`Needle.STL`, hidden in the offsets file) rests on the flange face. The tip at zero insertion is at the end of the guide's tube, 34.5 mm above the flange face. The needles (simple stand-ins) have a diamond point: three flat facets, 5 mm long.

- J6 turns ±200°.
- J5 turns ±130°. (From the meshes, the bare flange and the needle guide would clear J4's cradle all the way round; the motorized end-effector's mount touches it at ±133°, its rack from about −106° depending on J6 and the insertion. The simulator does not check these collisions.)

**Still estimates:**
- The needle (14G, 150 mm long), the 0–100 mm insertion range, joint ranges (J1, J4 ±170°, J2 ±100°, J3 ±135°), and the motor step (0.5°) and step rate.
- Motorized needle: the rack's travel (100 mm, insertion 0 at its rear stop, 100 mm behind its place in the STEP), the needle (153 mm, its tip at the bore exit when retracted; the real needle is still to come).
- No collision checks between the links.
- Colours: resin links like the photo, each a slightly different shade; purple guide; green motorized end-effector, dark green rack.

## Mamri457 geometry: status

`js/robots/mamri457.js` holds the parameters; the kinematics are in `js/robots/arm5Robot.js`. The links come from the MamriSTL repository (`Base.STL`, `Link1.STL`, `Link2.STL`, `Link3.STL`, `Flange.STL`, already in their link frames) and the turntable from `MamriGearedTurntable.STEP`; `tools/export_mamri457_meshes.py` writes them to `models/mamri457/`. The end-effectors are the Mamri385's (`models/mamri385/`): the flange has the same 8 holes at r = 25 mm.

- **Chain:** J1 turns the turntable's disc (with its RC-38 motor and reduction gear) about the vertical axis; the arm's base sits on the disc. J2 (shoulder) turns link 1 about the base's y axis, J3 (elbow) link 2 150 mm further up, J4 (wrist) link 3 another 150 mm up, all about y. J5 rolls the flange about link 3's z axis. The last joint inserts the needle along the end-effector's needle line. At zero joints the arm stands straight up.
- **Five axes:** the three pitch axes are parallel, so the flange's axis always lies in the arm's vertical plane. With the needle across the roll axis (the motorized needle, the default here) every needle line in the workspace can be reached: the roll turns the needle out of the arm's plane. With the needle along the roll axis (no end-effector, or the guide) the needle line must lie in a vertical plane through the yaw axis; the planner then turns the requested direction into the plane through the target, and the End-effector pose sliders and gimbal keep only the needle direction, not the roll about it.
- **Inverse kinematics:** for a yaw angle, the needle direction fixes the flange roll (two ways) and the sum of the three pitch angles; the yaw is the one that puts the wrist in the arm's plane (a 1-D root search), and the shoulder and elbow follow from the planar two-link solution (elbow up or down). The IK configuration checkboxes are *Shoulder flipped*, *Elbow down* and *Flange flipped* (J5 beyond ±90°).
- **Home:** all joints 0, the arm straight up: the flange face is 457 mm above the floor. **Ready pose:** J2 20°, J3 70°; with the motorized needle J2 10°, J3 60°, J4 −70°, so that the flange faces up and the needle is level along +x.

**From the parts:**
- The turntable's disc top is 30 mm above the floor (its feet). The arm's base plate (41 mm below the shoulder axis) sits on it turned 90°, so that its bolt holes meet the disc's 25 mm hole grid and the plate clears the motor: the shoulder axis is 71 mm above the floor.
- 150 mm between the pivots of link 1, and of link 2; the flange face is 86 mm above the wrist axis: 71 + 150 + 150 + 86 = 457.
- Colours: black turntable housing, grey top ring (with the eight lugs), white disc, white motor on a yellow plate, blue arm base and wrist, dark grey link 1, dark blue link 2, white flange.

**Still estimates:**
- Given: J2 cannot tilt backwards (0°), J3 down to −40°, J4 −72° to +95°. Estimates: the upper limits of J2 (100°) and J3 (135°), J1 ±170°, J5 ±200°, the needle and the 0–100 mm insertion range, the motor step (0.5°) and step rate, and which of the 8 steppers drives which joint.
- No collision checks between the links.

### CAD meshes

Export each part as STL or GLB, in **mm**, in the **CAD assembly frame at the home configuration**. Use one file per body: `base`, `platform`, `motor1…6`, `rack1…6`, `needle` (the insertion carriage with the gun and needle).

The simulator converts each part into its body's frame. Set `cad.cadToBase` if the CAD origin isn't the robot base frame.

You can try parts interactively in the *Robot* tab. To make them permanent, add them to `cad.parts`.

## Layout

```
js/core/la.js              small linear-algebra library (plain arrays; runs in browser and Node)
js/robots/stewart.js       generic Gough-Stewart IK / Newton FK / Jacobian / joint limits
js/robots/hexapodRobot.js  hexapod + insertion axis: needle kinematics, trajectory planning, quantisation
js/robots/hexapodVisual.js three.js rendering, CAD part loading
js/robots/sunram1.js       Sunram 1 parameters (sources documented in the file)
js/robots/sunram1BasePlate.js base plate outline and holes, generated from the CorelDRAW file
js/robots/sunram1PlatformPlate.js platform plate outline and holes, generated from the CorelDRAW file
tools/cdr_contours.py      CorelDRAW (.cdr) drawing → contours in mm
tools/export_sunram1_platform.py Sunram 1 platform drawing → js/robots/sunram1PlatformPlate.js
tools/export_sunram1_needle_parts.py Sunram 1 needle holder STEP parts → models/sunram1/needleHolder.stl
js/robots/fiveRackRobot.js five-rack kinematics (Sunram 2 and 3): hinge/universal rack-5 condition, straight-line insertion
js/robots/meshRobotVisual.js rendering from CAD meshes (models/sunram2/ to sunram7/, mamri385/)
js/robots/sunram2.js       Sunram 2 parameters
js/robots/sunram3.js       Sunram 3 parameters
js/robots/serialRobot.js   serial kinematics (Sunram 4-7): straight or curved rail, optional slide and turntable, lifter, platform, insertion
js/robots/sunram4.js       Sunram 4 parameters
js/robots/sunram5.js       Sunram 5 parameters
js/robots/sunram6.js       Sunram 6 parameters
js/robots/sunram7.js       Sunram 7 parameters
js/robots/armRobot.js      six-axis arm kinematics (Mamri385): closed-form IK, needle insertion through a guide
js/robots/mamri385.js      Mamri385 parameters
js/robots/arm5Robot.js     five-axis arm on a turntable (Mamri457): IK for needle lines, needle insertion
js/robots/mamri457.js      Mamri457 parameters
tools/export_sunram2_meshes.py  Sunram 2 STEP model → per-body STL meshes
tools/export_sunram3_meshes.py  Sunram 3 STEP model → per-body STL meshes
tools/export_sunram4_meshes.py  Sunram 4 STEP model → per-body STL meshes
tools/export_sunram5_meshes.py  Sunram 5 STEP model → per-body STL meshes
tools/export_sunram67_meshes.py Sunram 6 and 7 STEP models → per-body STL meshes (and Sunram 5's needles)
tools/export_mamri385_meshes.py Mamri385 STL parts + offsets → link-frame STL meshes (and a needle)
tools/export_mamri385_endeffector.py Motorized needle end-effector STEP → flange-frame STL meshes
tools/export_mamri457_meshes.py Mamri457 link STLs + turntable STEP → link-frame STL meshes
js/robots/registry.js      list of robots
js/imaging/                volume model, DICOM loader, synthetic phantom
js/ui/sliceViews.js        2D reformatted views with overlays
js/ui/gimbal.js            combined move/rotate manipulator
js/main.js                 application
```

## Limitations

- **DICOM**: only uncompressed transfer syntaxes are supported. Convert JPEG/JPEG 2000 data first, e.g. with `gdcmconv --raw`. Single-frame series and enhanced multi-frame series are supported.
- **Collisions**: leg-to-leg, robot-to-patient and robot-to-scanner collisions are not checked.
- **Tissue**: the needle is modelled as rigid, with no tissue deformation or needle deflection.
