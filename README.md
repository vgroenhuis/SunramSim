# SunramSim

A browser-based simulator for the Sunram family of MRI-guided biopsy robots. It currently models:

- **Sunram 1**: a 7-DOF robot made of a pneumatic hexapod plus a needle-insertion stage.
- **Sunram 2**: a 5-DOF parallel robot. Five racks, driven by linear stepper motors housed in balls in the base, carry the needle holder. Videos: [latest version](https://utwente.yuja.com/V/Video?v=714565&node=3442442&a=36043757), [earlier version with a different needle holder](https://utwente.yuja.com/V/Video?v=714564&node=3442432&a=89843536).

The app opens with just the robot and a **Get started** panel that walks you through a biopsy:
add an MRI scan, choose a target, position the robot, plan the needle path and perform the biopsy.
All other panels (MRI scan, Robot, Joint control, End-effector pose, Biopsy, Help) start collapsed.

Buttons in the 3D view control objects directly:
- **Enable robot position gimbal** (at the robot base): move and rotate the whole robot.
- **Enable joint control** (between base and platform): sliders for each motor.
- **Enable end-effector gimbal** (at the needle tip): move and rotate the needle tip; inverse
  kinematics rejects poses the robot cannot reach and names the limiting joints.
- **Enable gimbal** and **View settings** (at the scan): move and rotate the scan, and adjust
  brightness, contrast and slice positions. The full settings stay in the MRI scan panel.

With a mouse a gimbal shows its move arrows and rotation rings together; on touch screens it shows
one at a time, with a button to switch. Esc turns the gimbal off.

Features:

- **Joint control**: the six leg lengths and the insertion depth, optionally snapped to the motor step size.
- **End-effector control**: inverse kinematics for the needle-tip pose, by sliders or the gimbal.
- **Image data**: a DICOM series (files, folder, or drag-and-drop) or the built-in synthetic prone
  breast phantom, shown as slice planes in 3D and in a dock with axial, coronal, sagittal and
  needle-aligned views.
- **Biopsy workflow**: pick a target (and optionally an entry point), plan the trajectory, then
  **Align → Insert → Fire → Retract**. Moves run at the motor step rate. After firing, it reports
  how well the specimen notch lines up with the target.

## Running

The app has no build step and no external network dependencies (three.js and dicom-parser are in `vendor/`). Serve the folder with any static web server:

```sh
python3 -m http.server 8000      # then open http://localhost:8000
```

It also works on GitHub Pages. Opening `index.html` from `file://` won't work, because ES modules need HTTP.

Tests (Node ≥ 18):

```sh
npm test                                  # kinematics: IK/FK round trip, needle planning
node tests/make-test-dicom.mjs out-dir    # writes an oblique test DICOM series from the phantom
```

## Coordinate frames

| Frame | Definition |
|---|---|
| Room | The 3D scene, mm. "Up" depends on the patient position (prone ⇒ the scan's +Y). |
| Scan | DICOM patient frame **LPS**, mm, placed in the room by the scan gimbal. Targets and plans live here. |
| Robot base | Origin at the centre of the base plate's top surface, +z up; x/y as in the base plate drawing. |
| Platform | Moving hexapod platform. The pose at home is `homePlatform` in the robot file. |
| Needle | Tip at zero insertion (`needle.origin`, platform frame), moving along `needle.dir`. |

Joint vector `q = [L1 … L6, d]`: L1–L6 are the leg lengths (mm, base ball-joint centre to platform ball-joint centre) and `d` is the insertion depth (mm).

## Sunram 1 geometry: status

`js/robots/sunram1.js` documents where each number comes from.

**From CAD:**
- The six base ball joints. They sit on a 100 mm radius every 60°, as in the base plate drawing (`Delrin_6mm_base_plate_round.cdr`), and the SolidWorks frame model (`Stormram1_frame_step.STEP`) agrees exactly.
- The 10° tilted base cups.
- The rack, motor and ball dimensions, and which platform ball each leg connects to.
- The base plate outline and holes, in `js/robots/sunram1BasePlate.js`.

**Still provisional:**
- The platform ball positions (the STEP mounts are known to be wrong).
- The home pose.
- The leg stroke limits (estimated as 90–185 mm from the rack and motor geometry).
- The ball-joint angle limits.
- The needle axis and stroke.
- The motor step size and step frequency.
- The biopsy gun's throw and notch dimensions.

`tools/cdr_contours.py` converts CorelDRAW laser-cutting drawings into contours in mm, with holes detected as circles. It needs `cdr2xhtml` from libcdr (`apt install libcdr-tools`).

## Sunram 2 geometry: status

`js/robots/sunram2.js` holds the parameters, taken from the SolidWorks model (`Stormram2.STEP`):

- **Base:** five ball motors (R22.5). Motors 1–4 sit at (±22.5, ±40, 73.2) mm and motor 5 at (−59.5, 0, 63.2) mm, in a base frame with its origin on the floor under the stand, x along the needle and z up.
- **Needle holder:** a front and a rear compound ball (R9), 45 mm apart on the needle axis. Racks 1 and 4 end at the front ball, racks 2 and 3 at the rear ball.
- **Hinge:** rack 5 ends in a hinge 14.5 mm behind and 10 mm below the front ball, with its axis perpendicular to the needle. The hinge keeps rack 5 perpendicular to its axis, which fixes the needle's roll. Five rack lengths plus this condition give the holder's full pose.
- **Insertion:** there is no separate insertion motor. The planner moves the whole holder along a straight line over the insertion distance, and checks that every pose on that line is reachable.
- **Display:** the 3D view uses the CAD meshes in `models/sunram2/`, coloured like the real robot. `tools/export_sunram2_meshes.py` regenerates them from the STEP file.

**Still estimates:**
- Stroke limits: racks 1–4 from 40 to 95 mm, rack 5 from 45 to 140 mm.
- Base ball-joint tilt limit: 45°. The socket bore would stop the rack tail at about 49°.
- Motor step size and step rate.
- Biopsy needle throw and notch dimensions.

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
tools/cdr_contours.py      CorelDRAW (.cdr) drawing → contours in mm
js/robots/sunram2.js       Sunram 2 parameters and kinematics (5 racks, hinge, straight-line insertion)
js/robots/sunram2Visual.js Sunram 2 rendering from CAD meshes (models/sunram2/)
tools/export_sunram2_meshes.py  Sunram 2 STEP model → per-body STL meshes
js/robots/registry.js      list of robots (Sunram 3, 4, 5 and 7 are placeholders)
js/imaging/                volume model, DICOM loader, synthetic phantom
js/ui/sliceViews.js        2D reformatted views with overlays
js/ui/gimbal.js            combined move/rotate manipulator
js/main.js                 application
```

## Limitations

- **DICOM**: only uncompressed transfer syntaxes are supported. Convert JPEG/JPEG 2000 data first, e.g. with `gdcmconv --raw`. Single-frame series and enhanced multi-frame series are supported.
- **Collisions**: leg-to-leg, robot-to-patient and robot-to-scanner collisions are not checked.
- **Tissue**: the needle is modelled as rigid, with no tissue deformation or needle deflection.
