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
- **NatuPy is ported to C++** (`components/natupy`) and can drive auto-rigged breast bones in place of the spring
  (`[Game] jiggle natupy = true`). It is off by default.
- **Not done:** squash and stretch, size scaling at a constant damping ratio, a reduced-motion mode, left/right
  contact, script impulses, and any options-menu UI for the new settings (see [Still open](#still-open)).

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
  `components/natupy/*.cpp`, `components/settings/values.cpp`, and `jigglebonecontroller.cpp`, `jiggleautorig.cpp`
  and `animation.cpp` in `apps/openmw/mwrender/`. All six new settings have defaults.
- **The data is vendored and installed.** The 36 coefficient files and NatuPy's licence in `files/data/natupy/` are
  byte-identical to NatuPy commit `dfc65a6` (git blob hashes compared), and the CMake rule copies all 37 into
  `resources/vfs/natupy`.
- **Cost:** one NatuPy step for one breast at 60 fps takes 12.4 µs, measured at `-O2` on this machine. Parsing all
  36 data files takes 40 ms; only the needed ones are loaded, once.

Not run: the game. The sandbox this was written in blocks Ninja's and CMake's own process launching, so OpenMW could
not be built or linked as a whole. **Nothing here has been seen in game**, and every tuning choice below is untested.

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
  rejected, and the option falls back to the spring.

### How it drives a bone

1. **The thorax** is `Bip01 Spine2` with the body axes from the bone's frame. NatuPy's origin is placed so that its
   tip point N3 sits on the anchor, as in NatuPy's `examples/character.py`.
2. **The input:** each frame, `DriveTracker` turns the origin and axes into specific force, angular velocity and
   angular acceleration in the thorax frame. Units are world metres at 69.99 units per metre (OpenMW's
   `Constants::UnitsPerMeter`). A jump of more than 128 units restarts it, like the spring's teleport reset.
3. **The arm swing** comes from the angles of `Bip01 L/R UpperArm` → `Forearm` seen from the chest. An arm held out
   sideways fades to 0. If the bones are not found, the input is 0.
4. **The output:** N3's displacement is scaled by 69.99 × the actor's scale × the weight gain (1 / 0.25 = 4, because
   the cone paints at most 25% weight at the anchor) × `jiggle natupy intensity`. It moves the bone on top of the Z
   offset. The spring's `jiggle bone max displacement` soft-limits how far the flesh at the anchor moves (tanh, as for
   the spring's swing); the other spring sliders do not apply.
5. **The size** is `jiggle natupy volume`, or, at 0, the NatuPy size whose tip stands out of its top row (N3 − T1/T2)
   by the amount closest to the bone's measured protrusion. It falls back to 400 mL when that cannot be measured.

Only auto-rigged breast bones use NatuPy. Butt, thigh and pre-rigged bones always use the spring.

### Settings (`[Game]`)

| Setting | Default | Meaning |
|---|---|---|
| `jiggle natupy` | `false` | NatuPy drives auto-rigged breasts (also needs `jiggle auto rig = true`) |
| `jiggle natupy volume` | `0` | mL per breast, snapped to the nearest size; 0 = from the mesh |
| `jiggle natupy condition` | `none` | `none`, `bra`, `sports` or `bikini` |
| `jiggle natupy softness` | `1` | 1–2: a wider sway |
| `jiggle natupy damping` | `1` | 1 down to 0.25: the sway lasts longer |
| `jiggle natupy intensity` | `1` | Scale on the displacement |
| `jiggle natupy tempo` | `0.3` | How fast NatuPy's time runs (0.1–1); slider on the Jiggle tab |

As fitted (tempo 1), NatuPy's tip rings at about 5–7 Hz (400 mL) or 3.4 Hz (984.55 mL) after a hop, and settles
within 0.4–1.9 s, measured offline with `SwayModel` alone. That reads as a quiver in game, not a swing. Softness
slows it only to about 3.4 Hz while nearly doubling its size, and damping changes how long it rings, not how fast.
The tempo runs the model on stretched time (`step(dt × tempo)`), which keeps the size and the number of swings:
at 0.3, 400 mL swings at about 1.5 Hz and 984.55 mL at about 1.1 Hz, close to the spring's 1.0–1.4 Hz.

With `jiggle bone debug = true`, each NatuPy bone logs its chosen size once, then its input and tip displacement
(mm) every 60 frames.

### Assumptions to check in game

- The game is taken at 69.99 units per metre, and NatuPy's model is a 1.70 m body. Only the actor's scale is applied,
  not the body mesh's height.
- The weight gain of 4 assumes the auto-rigger's cone weights. A body painted on an earlier pass around a different
  anchor (for example, before armour moved the anchor forward) will move more or less than NatuPy says.
- The protrusion probe (7 units above the anchor, ±2.5 units sideways, ±1.5 units vertically) is a heuristic. If
  the logged protrusion looks wrong, set `jiggle natupy volume`.
- Live input is late by 1–2 frames plus the smoothing, so the sway is 4–13% smaller than NatuPy computes offline.
  `jiggle natupy intensity` can make up for it.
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
- **Options-menu controls for the other NatuPy settings:** `jiggle natupy` has a checkbox on the Jiggle tab; volume,
  condition, softness, damping and intensity are `settings.cfg`-only, like the verlet settings.

## Licences

- OpenOPPAI (MIT, © 2026 NyxYujin): no code was copied; the sub-step idea is credited in a comment.
- NatuPy (MIT, © 2026 るー): `swaymodel.cpp` and `drive.cpp` translate its code and carry its notice. The
  coefficient files and its `LICENSE` are vendored unmodified in `files/data/natupy/` and installed to
  `resources/vfs/natupy/`. MIT is compatible with OpenMW's GPLv3.
- MediaPipe (Apache-2.0) is not used.

## Trying it

1. Build as usual. `resources/vfs/natupy/` in the build should hold the 36 `.json` files and `LICENSE`.
2. In `settings.cfg` under `[Game]`, set `jiggle auto rig = true` and `jiggle natupy = true`, and optionally
   `jiggle natupy volume` and `jiggle natupy condition`.
3. Compare with `jiggle natupy = false`, which is the fixed spring. `jiggle bone mass response = 0` brings back the
   old spring constants.
