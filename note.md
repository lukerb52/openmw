# Jiggle / Verlet port — status and next steps

Branch: `openmw-0.51-physics` (upstream OpenMW 0.51 + physics/jiggle work).

## Source of truth

The known-working jiggle, Verlet and menu code is **sunhawken/openmw**, branch
`claude/openmw-vr-fixes`, commit **`4105ab2b36`**
(<https://github.com/sunhawken/openmw>). That build stores its config in
`~/.config/brutalmorrowind/`; this branch uses `~/.config/openmw/`.

Do **not** port from sunhawken's older `f5641e1546` (what `../openmw-physics`
had checked out). It lacks the sideways-torso fix and the reworked menus, and
porting from it cost most of the early time.

To compare against the reference on a new machine:

```sh
git remote add sunhawken https://github.com/sunhawken/openmw.git
git fetch sunhawken claude/openmw-vr-fixes
git diff 4105ab2b36 -- apps/openmw/mwrender/jiggleautorig.cpp   # etc.
```

## What has been ported

Copied **byte-for-byte** from `4105ab2b36`:

- `apps/openmw/mwrender/`: `jiggleautorig.*`, `jigglebonecontroller.*`,
  `jiggleglute.hpp`, `verletclothcontroller.*`
- `apps/openmw/mwgui/`: `jiggleretargetpanel.*` (see local change below),
  `jigglenpclist.*`
- `components/misc/`: `jiggleanchors.hpp`, `jigglepolicy.hpp`,
  `jigglezoffset.hpp`, `nifbonewriter.*`
- `files/data/mygui/`: `openmw_jiggle_setup.layout`,
  `openmw_jiggle_retarget.layout`, `openmw_settings_window.layout`
- `files/data/l10n/OMWEngine/en.yaml`, `docs/openmw-verlet-cloth.md`

Merged **jiggle/Verlet changes only** (3-way, per commit) into shared files:
NPC/animation/actor code, `characterpreview`, `riggeometry`, `skeleton`,
console ("Add to Jiggle" button), Lua `types.NPC.setJiggleEnabled`, `worldimp`,
`settingswindow`, `game.hpp`, `settings-default.cfg`. The sunhawken commits
replayed were:

`7f28b6c20e a8e98bc814 a4be731ed3 f99edfa0bc ceac914539 6c82d09701 52151ed601 15a34dde2d 98b1817085`

Deliberately **left out**: VR, Appearance (head/hair) tab, Bru combat, Jolt
physics/ragdoll/dismemberment, occlusion culling, big-battle speedups, Hazaeki,
Curvy Body logic. This branch keeps its own Bullet ragdoll
(`ragdollposebridge`).

Small supporting ports: VFS `getPhysicalPath`, NIF `mTranslationOffset` /
`NIFStream::getPosition` (for "Bake breast offset into NIF"), "options menu real
time" in `datetimemanager.cpp`. Settings `curvy body meshes`,
`curvy naked body`, `mouse directional attack(+invert)`, `soft shadows` and
`shadow update interval` are declared so the copied menu loads, but **do
nothing** here.

### Local change (not in sunhawken)

`jiggleretargetpanel.cpp`, `onSaveClicked`: Save now stores whichever dot of
each pair is further to the character's left as the L dot (swapping if
needed). Each jiggle bone only moves flesh on its own side, so dots placed the
wrong way round made the jiggle a tiny patch near the collarbone. That was the
cause of "jiggle in random tiny spots"; swapping the dots by hand fixed it.
**This change is committed but has not been built or tested yet** (the build
machine ran out of disk space).

## Current status

- Builds with `ninja -C build openmw` (before the local Save change).
- Retarget Jiggle shows the torso upright; dots drag and persist.
- Jiggle lands correctly once dots are on the correct sides.
- Verlet water floating is included (`verlet water = true`).

## Next steps

1. **Build and test the Save fix.** Place the dots the wrong way round, Save,
   and confirm they snap to the correct sides and the jiggle stays correct.
2. **Only one mesh gets jiggle.** The debug log showed `painted 1 mesh(es)`:
   the worn shirt, not the Better Bodies body under it
   (`meshes/bb/bb_n_nord_f_skins.nif`, split into 11 pieces). Check jiggle
   naked and in other outfits.
3. **Butt depth.** Logged butt anchors had the same front-facing depth sign as
   the breasts (about +8). Check the butt jiggle is on the back, not the front
   of the hips.
4. **Verlet water floating.** Confirm hair/cloth floats in water.
5. **NPC jiggle** (optional): female NPCs jiggle only if listed. Add them via
   console (`~`, click NPC, **Add to Jiggle**), Options → Jiggle → Advanced →
   NPC List, or `jiggle npc enabled names = Name1,Name2` under `[Game]` in
   `settings.cfg`. Listing is by display name.
6. Turn `jiggle auto rig debug` back to `false` when done (verbose). With it on,
   `grep "Jiggle auto-rig" ~/.config/openmw/openmw.log` shows considered
   meshes, saved anchors used, bones added and meshes painted.

## Placing Retarget dots

- **Front view:** the character faces you, so their **L** goes on **your right**.
- **Back view:** their **L** goes on **your left**.

## Build notes

- Use one build directory and `ninja -C build openmw`. If its CMake cache is
  stale (e.g. after moving the checkout), re-run `cmake -S . -B build` on that
  same directory, keeping existing options. Don't create extra build dirs.
- New source files need adding to `apps/openmw/CMakeLists.txt` /
  `components/CMakeLists.txt`; new layouts to `files/data/CMakeLists.txt`.
- When the game fails at startup after a port, check: every setting declared in
  `components/settings/categories/*.hpp` has exactly one default in
  `files/settings-default.cfg`; every `getWidget(..., "Name")` exists in a
  layout; every `#{OMWEngine:Key}` exists in `en.yaml`.

## Lessons from this port

- Confirm which exact commit actually works before porting anything.
- Copy files exactly; don't rewrite or "improve" working code while porting.
- Ask for a debug log before guessing at runtime causes.
