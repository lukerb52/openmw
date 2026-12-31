# OpenOPPAI and NatuPy in OpenMW

Branch `openmw-0.51-physics-testing`, 2026-12-29. First written as an assessment of whether OpenOPPAI can be
integrated; updated after the fixes it called for and a port of NatuPy were added to this branch.

Sources: the OpenOPPAI demo in `~/.local/src/openmw/OpenOPPAI-demo/`, the research notes on
<https://openoppai.com/>, the NatuPy checkout in `~/.local/src/openmw/NatuPy/` (commit `dfc65a6`), and this branch's
jiggle code. Line numbers are left out because they change with every edit.

## Summary

- **OpenOPPAI cannot be integrated as code.** It is a browser demo (HTML, Canvas 2D and JavaScript) with no 3D, no
  skeleton or mesh output and no API, and OpenMW has no JavaScript engine. Its physics is one damped spring per side,
  which the branch already had in 3D.
- **The problems it pointed to are fixed on this branch:**
  1. Auto-rigged jiggle bones were simulated at their parent joint, so left and right moved identically, chest
     rotation added no inertia, and the body-collision limit and the mass response did nothing for breasts. The
     spring now runs at the anchor the auto-rigger finds on the body.
  2. One integration step per frame was unstable for stiff, strongly damped settings at low frame rates. The spring
     now takes fixed steps of at most 4 ms.
- **NatuPy is ported to C++** (`components/natupy`) and is one of two breast-physics modes, picked on the Jiggle tab
  (`[Game] jiggle mode`): **Classic Spring**, the default and unchanged, or **NatuPy**, with its own panel of sliders.
  NatuPy now gets the game's own gravity, scaled apart from the body's motion, a softened root for stairs and jumps,
  and a range that grows with size (see [Gravity in NatuPy mode](#gravity-in-natupy-mode)).
- **Not done:** squash and stretch, size scaling at a constant damping ratio, a reduced-motion mode, left/right
  contact and script impulses (see [Still open](#still-open)).

### What was checked, and what was not

Run in this session:

- **The NatuPy port matches the Python original.** All 36 sizes and conditions were run through three scenarios:
  NatuPy's own test motion; the right side with softness 1.7, damping 0.4 and irregular steps from 1/144 s to 0.1 s;
  and retuning plus `reset()` in mid-motion. Across 1224 checkpoints of 57 values each, the largest difference from
  Python is 3.4 × 10⁻¹⁰ mm. Python itself matches NatuPy's `tests/golden.json` to 7 × 10⁻¹⁵ mm.
- **The live input converter matches NatuPy's offline one.** On a synthetic walk (bob, sway, yaw, pitch, roll and
  arm swing at 60 fps), `NatuPy::DriveTracker` in OpenMW's z-up world was compared with `drive_from_poses()` in
  NatuPy's y-up world. All nine inputs correlate at 0.994 or better and lag by 0–2 frames. The resulting tip motion
  correlates at 0.90–0.95 and is 4–13% smaller, because live input has to be differentiated from past frames and
  smoothed.
- **The changed files compile cleanly** with OpenMW's warning flags (`-Wall -Wextra -Wshadow -pedantic` …):
  `components/natupy/*.cpp`, `components/settings/values.cpp`, `apps/openmw/mwgui/settingswindow.cpp`, and
  `jigglebonecontroller.cpp`, `jiggleautorig.cpp`, `animation.cpp` and `characterpreview.cpp` in
  `apps/openmw/mwrender/`.
- **The Jiggle tab is consistent:** its layout parses; every setting a widget names has a default; the new NatuPy
  settings are declared and defaulted one for one; every string it uses is defined once in `en.yaml`; every widget
  the code looks up exists; panel contents stay inside their panels. The new label formats were run through ICU, as
  OpenMW formats slider labels ("Size (from the body)", "Size (534.21 mL)").
- **The new input** (`makeDrive`, the split `DriveTracker`) gives exactly (0, −9.81, 0) standing, 0 in free fall and
  the expected values lying down, with and without the scales; stairs, jumps and the Tilt sequence were run through it
  and the real `SwayModel` (tables below).
- **The data is vendored and installed.** The 36 coefficient files and NatuPy's licence in `files/data/natupy/` are
  byte-identical to NatuPy commit `dfc65a6` (git blob hashes compared), and the CMake rule copies all 37 into
  `resources/vfs/natupy`.
- **Cost:** one NatuPy step for one breast at 60 fps takes 12.4 µs, measured at `-O2` on this machine. Parsing all
  36 data files takes 40 ms; only the needed ones are loaded, once.

Not run here: the game. The sandbox this was written in blocks Ninja's and CMake's own process launching, so OpenMW
could not be built or linked as a whole. Seen in game since, built outside the sandbox: the tempo of 0.3 was chosen
there; NatuPy mode with the new sliders looked "much better"; and on a Nord woman a size set by hand, about
400–500 mL, looked right where *From the Body* looked worse, so the default size is now 400 mL. **The gravity
changes, step softening and the Tilt preview have not been checked one by one in game.**

## OpenOPPAI

"Research preview v0.0.1" by NyxYujin, MIT licence. The local copy:

| File | Lines | Content |
|---|---|---|
| `dist/index.html` | 43 | Page, controls, ja/en/zh/ko strings |
| `dist/physics.js` | 565 | Spring model, Canvas 2D drawing, mouse/touch/keyboard input |
| `dist/hands.js`, `hand-worker.js`, `pinch.js`, `freehand.js` | 287 | Optional webcam hand tracking |
| `dist/site.css` | 174 | Styles |
| `tracking-assets.ps1` | 17 | Downloads MediaPipe Tasks Vision 0.10.35 and the hand model (Apache-2.0, not included) |

Its model: two independent bodies with a vertical and a lateral spring each, stepped by semi-implicit Euler in
sub-steps of at most 4 ms and kicked by taps, keys or a webcam pinch. There is no gravity and the base never moves.
Size scales the springs so that the damping ratio stays constant. The dome squashes and stretches with width² ×
height constant, and pressing dents its outline. The website's notes describe a trunk-driven spring and a left/right
contact model; neither ships with the demo.

Worth taking: the fixed sub-steps (done), squash and stretch, constant-ratio size scaling and the reduced-motion
mode (all still open). Not worth taking: the Canvas drawing, the 2D pressure field, and the webcam hand tracking.
MediaPipe would mean TensorFlow Lite in OpenMW's build, or a side process plus a new input path, for little use in
an RPG.

## Fix 1: the spring runs at the anchor

### The problem

`JiggleAutoRig` adds `Bip01 L/R Breast` as identity children of `Bip01 Spine2`. The butt bones go under
`Bip01 Pelvis` and the thigh bones under the thighs. The controller's rest point was the bone's rest translation in
its parent's space, which for these bones is zero, so the spring ran at the joint itself:

- `L` and `R` got the same input every frame and moved identically.
- Turning or bending the chest about the joint did not move the rest point, so it added no inertia.
- The body-collision limit pushed along "rest point − joint", which was zero (limit skipped) or, with a Z offset,
  straight up or down.
- The mass proxy used the same distance, so "mass response" did nothing for auto-rigged breasts.

### The change

- **The auto-rigger describes each bone** (`jiggleautorig.cpp`) as a `JiggleBoneFrame`, expressed in the parent
  bone's rest space:
  - the anchor;
  - the body's left, up and forward axes;
  - the outward axis (forward for breasts and thighs, backward for buttocks);
  - a protrusion;
  - a weight gain of 1 / the cone's peak weight.

  The anchor is converted with the inverse of the parent's rest matrix when the meshes were moved into skeleton
  rest space, and with the parent's bind matrix otherwise. Hand-placed anchors from Retarget Jiggle are used the same
  way. New bones get the frame when they are created; existing bones get it on every resync (equip/unequip).
- **The controller** (`jigglebonecontroller.cpp`):
  - adds the anchor to the rest point (the dormant `simulationOffset`) and takes it off again when the bone is
    written, so the bone still moves only by the Z offset plus the swing, and rest pose and weights are unchanged;
  - restarts from rest when the anchor moves by more than 0.1 units, so a resync does not read as a jump of the body;
  - pushes the body-collision limit along the outward axis;
  - takes the glute depth axis from the outward axis too, instead of assuming skeleton −X is backwards (the two agree
    for stock x-forward meshes);
  - takes the mass proxy from the protrusion: how far the anchor stands out of the body surface 7 units higher at the
    same lateral position (the chest above a breast, the small of the back above a buttock). 4 units count as much as
    the 12-unit rest offset of a pre-rigged bone. Thighs get no protrusion, because 7 units above their anchor is the
    hip.
- **Unchanged:** pre-rigged NIF bones, and auto-rigged bones restored for orphaned weights before any anchor was
  found, keep the old behaviour.

### Expect to retune

With the default sliders (stiffness 100, damping 10, softness 70, quickness 70, mass response 1), auto-rigged breasts
used to get mass 0. Now they get a mass that depends on the body. *Computed* from the controller's formulas:

| Protrusion (units) | Mass | Frequency | Damping ratio |
|---|---|---|---|
| 0 (old auto-rigged breast) | 0 | 1.41 Hz | 0.39 |
| 2 | 0.5 | 1.30 Hz | 0.53 |
| 4 | 1.0 | 1.18 Hz | 0.70 |
| 6 or more | 1.5 | 1.04 Hz | 0.92 |

The springs also feel chest rotation now, and left and right differ. Setting `jiggle bone mass response = 0` restores
the old spring constants. `jiggle auto rig debug = true` logs each bone's anchor and protrusion.

## Fix 2: fixed sub-steps

Semi-implicit Euler is stable only while `k·dt² + 2c·dt < 4`. The controller now loops the spring and the
body-collision limit over equal steps of at most 4 ms, holding the frame's body acceleration. That is at most 25
steps at the 0.1 s frame-time cap.

*Modelled in Python* with the same equations, 1-D, starting 1 unit from rest:

- Stiffness 1000, quickness 100, softness 0, damping 100 at 30 fps: one step per frame grows to 7 × 10³³ within
  2 s. Nine sub-steps decay to 3 × 10⁻¹³.
- Default settings: the residual swing after 1.5–2 s is 0.0049 at both 30 and 60 fps with sub-steps. With one step
  per frame it was 0.0042 at 60 fps and 0.0025 at 30 fps, so the feel used to depend on the frame rate.

## NatuPy

NatuPy (<https://github.com/mino-minomushi/NatuPy>, MIT, by Ru, linked from openoppai.com) models the displacement
of 19 points on a breast from the motion of the thorax. It is a 5-degree-of-freedom system with 12 one-way "straps",
a readout and a history correction, fitted to finite element analysis of one adult body. There are 9 sizes (100 to
984.55 mL) and 4 conditions (`none`, `bra`, `sports`, `bikini`).

Its status is experimental (0.1.0), and it was compared with FEM only, not with measurements on people. The authors
ask that it be attached to adult bodies only. Here it can only drive auto-rigged female bodies, and jiggle runs only
for the player and the NPCs listed in `jiggle npc enabled names`.

### Files

- `components/natupy/swaymodel.{hpp,cpp}`: `SwayModel`, a line-for-line port of `src/natupy/model.py`, with a small
  JSON reader for the coefficient files.
- `components/natupy/drive.{hpp,cpp}`: `DriveTracker`, a live version of `drive_from_poses()` that differentiates
  from past frames and smooths with a 25 ms lag. Acceleration is capped at 40 m/s², angular velocity at 20 rad/s and
  angular acceleration at 200 rad/s². Also `armSwing()`.
- `files/data/natupy/`: NatuPy's 36 coefficient files and its `LICENSE`, copied unmodified from NatuPy commit
  `dfc65a6` (`src/natupy/data/`) and listed in `files/data/CMakeLists.txt`, so the build installs them to
  `resources/vfs/natupy/` with the other builtin data. To update them, copy a newer `src/natupy/data/` over them;
  if NatuPy's `model.py` changed too, `swaymodel.cpp` needs the same change. A file of an unexpected shape is
  rejected, and NatuPy mode falls back to the spring for that size.

### Two modes

The Jiggle tab has a **Breast Physics** selector: **Classic Spring** or **NatuPy** (`[Game] jiggle mode`, default
`classic`). Switching takes effect at once and the preview on the tab shows it, so the two can be compared on the same
body; each mode keeps its own settings. Buttocks and thighs use the spring in both modes: in NatuPy mode the tab shows
the NatuPy panel and, below it, the spring's panel retitled "Spring: Buttocks and Thighs". The breast and butt Z
offsets and the toggles sit in a shared panel at the bottom. Every slider has a tooltip. The preview's Motion button
has a new **Tilt**: the body bends forward and back to 90 degrees, then leans to each side, about the hips, so
gravity's effect can be watched.

Classic is unchanged. Its gravity is a steady pull straight down (`jiggle bone gravity`, in units/s²), so the breasts
hang lower than the mesh by gravity / stiffness at rest and swing like pendulums.

### Gravity in NatuPy mode

NatuPy's input is the specific force in the thorax frame: gravity minus the body's acceleration. Standing still it is
(0, −g, 0), and NatuPy's rest is the shape the mesh was modelled in, which already shows gravity. *Measured offline*,
NatuPy's answer to the body leaving upright is smooth and bounded, although lying down and being upside down are not
among its fitted motions. Steady tip displacement from the modelled shape, no support (mm; x out of the body sideways,
y up, z forward):

| Pose | 400 mL | 984.55 mL |
|---|---|---|
| Bent forward 90° | (−8, 14, 6) | (−21, 36, 21) |
| Lying on the back | (4, 17, −9) | (22, 54, −29) |
| Lying on its own side | (15, 12, −9) | (47, 38, −18) |
| Lying on the other side | (−21, 18, 6) | (−59, 43, 16) |
| Upside down | (−6, 31, −1) | (−15, 77, −1) |

On the back they move toward the head, into the chest and outward; bent over they hang away from the chest and toward
each other: plausible directions. So NatuPy keeps the real gravity, and the fork changes how it is fed:

- **The game's gravity.** OpenMW's gravity is 8.96 m/s² at 69.99 units per metre (9.8 "yards" per s²), NatuPy's is
  9.81. Positions are now converted with 9.81 / (8.96 × 69.99) per unit, about 1 / 64, so that standing still is
  exactly NatuPy's rest and a jump exactly weightless. Before, a jump kept 0.85 m/s² of weight (9% of standing).
- **Motion, gravity and sag apart** (`NatuPy::makeDrive`): f = (1 + sag)(g_upright + gravity × (g − g_upright)) −
  motion × a. Gravity only counts as it turns away from upright, so the Gravity slider never changes how the breasts
  look standing still; 0 keeps the standing shape in every pose. Sag adds extra gravity as a steady droop that turns
  with the body; 0 keeps the modelled shape. Motion scales the body's acceleration and turning; at 1 a jump is
  weightless, at 0.5 half so.
- **Step softening.** The game's physics moves an actor's root onto a stair step, off the ground or onto it in one
  frame. The tracker now takes the root (the skeleton's world position) apart from the chest's animated motion
  relative to it, and softens only the root, with two lags (velocity, then acceleration) of `jiggle natupy step
  softening`; the animation keeps the old 25 ms lag on its acceleration.
- **Range scales with size:** the soft limit is `jiggle natupy range` (3 units at the anchor) × √(volume / 400),
  after the measured running motion of A to G cups (Wood et al. 2012: about 4 to 10 cm vertical, peak to peak).
  984.55 mL gets 4.7 units. It used to be the spring's `jiggle bone max displacement` for every size.

*Measured offline* with the real `DriveTracker` and `SwayModel` at 60 fps: a staircase of 10-unit risers every
0.25 s, each taken in one frame, against the same climb done smoothly (400 mL tip, vertical RMS, mm), and the
vertical input 0.15 s and 0.30 s into a 0.6 s jump (0 = weightless, −9.81 = standing):

| Tracker | Stairs, tempo 1 | Stairs, tempo 0.3 | Jump at 0.15 s | Jump at 0.30 s |
|---|---|---|---|---|
| Old: everything through a 25 ms lag | 24.5 | 3.6 | | |
| A real, smooth climb (reference) | 15.2 | 2.4 | | |
| Root softening 0 ms | 7.0 | 0.5 | 0.00 | 0.00 |
| 40 ms | 22.9 | 2.8 | −7.70 | −0.36 |
| 60 ms (default) | 16.9 | 2.2 | −12.97 | −2.06 |
| 80 ms | 12.2 | 1.6 | −14.96 | −4.36 |

- The old tracker made a staircase shake the breasts 60% more than a real climb; 60 ms brings it within 11%. Walking
  and running animation give identical numbers with and without it.
- Softening also spreads the take-off: 0.15 s into the jump the breasts feel a push of 1.3 g, like a real push-off
  but late, and they float from about mid-flight. At 0 ms they float at once, but stair snaps pass on raw, as 40 m/s²
  kicks clipped by the cap.
- The Tilt preview's sequence through the same chain (tempo 0.3) reproduces the steady table at its extremes. At
  Gravity 0 the tip stays within 3 mm of the modelled shape at the extremes (13 mm while turning, from the turning
  itself).

### How it drives a bone

1. **The thorax** is `Bip01 Spine2` with the body axes from the bone's frame. NatuPy's origin is placed so that its
   tip point N3 sits on the anchor, as in NatuPy's `examples/character.py`.
2. **The input:** each frame `DriveTracker::track` turns the root (skeleton) position, the chest's position relative
   to it and the axes into acceleration, angular velocity and angular acceleration in the thorax frame; `makeDrive`
   adds gravity with the scales above. A jump of more than 128 units restarts it, like the spring's teleport reset.
3. **The arm swing** comes from the angles of `Bip01 L/R UpperArm` → `Forearm` seen from the chest, times `jiggle
   natupy arm swing`. An arm held out sideways fades to 0. If the bones are not found, the input is 0.
4. **The output:** N3's displacement is scaled by 69.99 × the actor's scale × the weight gain (1 / 0.25 = 4, because
   the cone paints at most 25% weight at the anchor), soft-limited (tanh) to the range, and moves the bone on top of
   the Z offset. The spring's sliders do not apply to NatuPy breasts.
5. **The size** is `jiggle natupy volume` (400 mL by default), or, at 0, the NatuPy size whose tip stands out of its
   top row (N3 − T1/T2) by the amount closest to the bone's measured protrusion. It falls back to 400 mL when that
   cannot be measured.

Only auto-rigged breast bones use NatuPy. Butt, thigh and pre-rigged bones always use the spring.

### Settings (`[Game]`)

All are on the Jiggle tab.

| Setting | Default | Meaning |
|---|---|---|
| `jiggle mode` | `classic` | `classic` (the spring) or `natupy`; NatuPy also needs `jiggle auto rig = true` |
| `jiggle natupy volume` | `400` | mL per breast, snapped to NatuPy's nine sizes; 0 = from the mesh worn |
| `jiggle natupy condition` | `none` | Support: `none`, `bra`, `sports` or `bikini` |
| `jiggle natupy tempo` | `0.3` | How fast NatuPy's time runs (0.1–1) |
| `jiggle natupy motion` | `1` | Scale on the body's motion (0–2) |
| `jiggle natupy gravity` | `1` | Scale on gravity's change of direction as the body leaves upright (0–2) |
| `jiggle natupy sag` | `0` | Extra gravity as a steady droop, a fraction of g (0–1) |
| `jiggle natupy range` | `3` | Soft limit at the anchor for 400 mL, in units; × √(volume / 400) |
| `jiggle natupy softness` | `1` | 1–2: a wider sway |
| `jiggle natupy damping` | `1` | 1 down to 0.25: the sway lasts longer |
| `jiggle natupy arm swing` | `1` | Scale on the arm-swing input (0–2) |
| `jiggle natupy step softening` | `60` | ms over which the root's one-frame moves are spread (0–200) |

`jiggle natupy` (on/off) and `jiggle natupy intensity` are gone: the mode replaces the first, Motion and Range the
second. Old values in a `settings.cfg` are ignored, so a game that used NatuPy starts in Classic until NatuPy is picked
again.

The defaults keep everything NatuPy computes as fitted (motion, gravity, softness, damping and arm swing 1, sag 0).
The tempo stays at the 0.3 already chosen by eye, and the size at the 400 mL that looked right on a Nord woman.
Range 3 keeps the old limit at 400 mL and gives bigger sizes room; step softening 60 ms matched a real climb above.

### Tempo

As fitted (tempo 1), NatuPy's tip rings at about 5–7 Hz (400 mL) or 3.4 Hz (984.55 mL) after a hop, and settles
within 0.4–1.9 s, measured offline with `SwayModel` alone. That reads as a quiver in game, not a swing. Softness
slows it only to about 3.4 Hz while nearly doubling its size, and damping changes how long it rings, not how fast.
The tempo runs the model on stretched time (`step(dt × tempo)`): it rings tempo times as fast and 1 / tempo times as
long, with about the same number of swings. At 0.3, 400 mL swings at about 1.5 Hz and 984.55 mL at about 1.1 Hz,
close to the spring's 1.0–1.4 Hz. The steady response to gravity does not depend on the tempo.

It does not keep the size. Stretching the model's time is the same as playing the game's motion 1 / tempo times
faster to the unstretched model: at 0.3, a walk's 1.8 Hz bob and 0.9 Hz sway reach it at 6 Hz and 3 Hz, where it
rings, while a one-frame jolt gets shorter. *Measured offline* with `SwayModel` fed directly at 60 fps, the largest tip
displacement in mm, and in brackets the game units drawn after the old soft limit of 3 units:

| Motion | 400 mL, tempo 1 | 400 mL, 0.3 | 984.55 mL, 1 | 984.55 mL, 0.3 |
|---|---|---|---|---|
| Walk: 1.8 Hz steps, 2 cm bob, 1.5 cm sway | 5.9 (0.41) | 12.7 (0.86) | 22.7 (1.45) | 59.9 (2.65) |
| Run: 2.8 Hz steps, 4 cm bob, 2 cm sway | 34.9 (2.02) | 28.5 (1.75) | 80.8 (2.86) | 76.8 (2.84) |
| Hop: 0.45 s in the air | 16.9 (1.12) | 31.7 (1.89) | 52.4 (2.52) | 54.6 (2.57) |
| Spine snaps 3 cm up for one frame | 22.7 (1.46) | 2.1 (0.14) | 18.5 (1.22) | 1.2 (0.08) |

- At 0.3, walking sways 2.2–2.6 times as much as at tempo 1 and a hop up to 1.9 times, while a one-frame snap shrinks
  11–15 times. Much of what the tempo removed was frame-scale jolts, which step softening now handles for the root.
- At 984.55 mL and 0.3, walking and running drew 2.7–2.8 of the 3 units the old limit allowed, so they looked nearly
  alike. The size-scaled range gives that size 4.7 units.
- After the hop, the tip rings for 2.2 s (400 mL) or 3.9 s (984.55 mL) at 0.3, against 0.55 s and 1.2 s at tempo 1.
- NatuPy's own limit lets the tip move 14–17 cm (10–12 units), depending on the condition, so the soft limit is what
  keeps it in shape.

With `jiggle bone debug = true`, each NatuPy bone logs its chosen size once, then its input, tip displacement (mm)
and range every 60 frames.

### Assumptions to check in game

- **The axes.** With `jiggle bone debug = true`, standing still should log force ≈ (0, −9.81, 0) and spin ≈ 0, and in
  mid-jump the force should fall towards 0. Anything else means an axis or the root is wrong.
- **The root** is taken to be the skeleton's world position, which the game's physics moves. If stairs still jolt
  with step softening at 60 ms, or walking changes with it, that is wrong for this scene graph.
- The game is taken at 69.99 units per metre for the breast's size, and NatuPy's model is a 1.70 m body. Only the
  actor's scale is applied, not the body mesh's height.
- The weight gain of 4 assumes the auto-rigger's cone weights. A body painted on an earlier pass around a different
  anchor (for example, before armour moved the anchor forward) will move more or less than NatuPy says.
- The protrusion probe (7 units above the anchor, ±2.5 units sideways, ±1.5 units vertically) is a heuristic. In
  game it looked worse on a Nord woman than about 400–500 mL set by hand, which is why it is no longer the default.
  If the logged protrusion looks wrong, set the size by hand.
- Live input is late by 1–2 frames plus the smoothing, so the sway is 4–13% smaller than NatuPy computes offline.
  Motion can make up for it.
- Spine2 stands in for the thorax.

## Still open

From the original list, not done:

- **Squash and stretch:** scale the bone around the anchor, volume-preserving. This needs a rotation/scale write
  in place of the translation-only one, and normals will be slightly off under strong non-uniform scale.
- **Size scaling at a constant damping ratio:** OpenOPPAI's `k ∝ 1/size²`, `c ∝ 1/size`, as a second mass-response
  mode. The protrusion now gives it a size.
- **A reduced-motion mode:** critical damping, `c = 2√k`.
- **Left/right contact:** possible now that the sides differ, but NatuPy already covers the sway, so the value is
  low.
- **An `addImpulse` Lua hook.**
- **Support from clothing:** the support condition is one setting for every body; it could follow the chest slot
  (bare or shirt → none, cuirass → sports or NatuPy off).
- **Size from the body mesh:** the size is picked from the outermost mesh's protrusion, so armour changes it, and
  on a Nord woman it looked worse than a size set by hand. Measuring the race's bare chest part instead of what is
  worn, and calibrating the probe against sizes that look right in game, would be the next steps.

## Licences

- OpenOPPAI (MIT, © 2026 NyxYujin): no code was copied; the sub-step idea is credited in a comment.
- NatuPy (MIT, © 2026 るー): `swaymodel.cpp` and `drive.cpp` translate its code and carry its notice. The
  coefficient files and its `LICENSE` are vendored unmodified in `files/data/natupy/` and installed to
  `resources/vfs/natupy/`. MIT is compatible with OpenMW's GPLv3.
- MediaPipe (Apache-2.0) is not used.

## Trying it

1. Build as usual. `resources/vfs/natupy/` in the build should hold the 36 `.json` files and `LICENSE`.
2. In the Options menu's Jiggle tab, with `Enable Jiggle Physics + Auto-Rig` on, pick **NatuPy** under Breast
   Physics. The preview beside the sliders shows the change at once; set its Motion to **Tilt** to watch gravity,
   **Bounce** for a hop, or Walk and Run.
3. Switch back to **Classic Spring** to compare: it is the spring as before, and each mode keeps its settings.
