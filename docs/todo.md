# lib4speed: missing functions and bugs (inventory 2026-11-22)

Status of the NFS III engine work (viewer `build/lib4speed-viewer`, source `src/lib4speed`). Order inside each section = my proposed priority.
Legend: [ ] open, [x] done, [?] unclear, needs a check against the original.

## A. Not playable yet (blockers for "NFS3 completely playable")
1. [~] Driving: FIRST VERSION DONE (2026-11-22: bicycle model from carp.txt on the virtual road, see world-renderer-status.md "DRIVING MODEL"); still open: surfaces, suspension/jumps, tire marks, tuning against the original, the other cars' data (only the Corvette was measured), carp fields not used yet. Originally: needs physics (carp.txt: LibOpenNFS' CarpFile prints "Could not find number in line" warnings, so the file is only partly parsed), ground contact
   (virtual road height/normal per `vroad` point, FRD surface), steering/throttle/brake/gears, wheel suspension/body roll (wheel spin and steering are only animated).
2. [ ] Input: only debug keys (arrows: speed/steer, C paint, L lights, F1-F3, F9). No key/gamepad mapping, no config.
3. [ ] Race logic: start grid/countdown (start.dat of the original is missing in the data), checkpoints/laps from the virtual road, timer, positions, finish, wrong way.
4. [~] Opponents: STAND-IN DONE (2026-12-06): --opponents <n> / L4S_OPPONENTS (viewer): n cars of other models on a grid ahead of the player, each with its own Nfs3Vehicle, driven by the autopilot logic (pure pursuit, speed by curvature, not the original's AI), they start with the player's first throttle (L4S_OPP_GO=1 at once), car against car collision between all of them (Nfs3Vehicle::setEarlierCars: the later car tests against the earlier ones, player first), race position in the HUD from the unwrapped road index. TODO: the original's AI (opponent controller around - in nfs3.exe, speeds*.bin, personalities, skill levels), traffic, cops, grid positions of the original, lap counting / finish for all, opponent sounds, lights. Original: traffic (17 traffic + 6 pursuit models load), cops (pursuit); AI tables (carp.txt aiAcc*) unused.
5. [ ] Collisions: car-car, car-wall, car-objects (smackable signs), damage.
6. [ ] Cameras (C cycles: heli, in car, bumper, roof, high, low; paint moved to P). Details to do later (user 2026-12-06: positions later, more views possible):
   - heights / distances were measured at a standstill from the original (mode ids poked into the camera slot; names from the camera name table : 1 In Car, 2 Bumper, 3 Heli, 4 Roof, 5 High, 6 Low): check them again in motion; the user thought the chase camera looked too low (not verified, old code was 2.35 m above the car origin, now 1.72 as measured).
   - mode 6 (Low) measured identical to In Car at a standstill; bumper pitch (+10 deg at the first sample) unexplained; In Car right offset sign (+0.40) unchecked against the dash.
   - dynamic part of the original (lag, speed dependent distance and field of view, shake) not measured; chase lag is still our own (7.5 / 14 per s).
   - camera slots like the original (4 slots configured in the menu, defaults Heli + In Car; C cycles the non-None slots), replay / TV cameras (51 camera animation points per track, .ccm records: nfs3-re analysis/ccm-camera-contract.md), opponent view (mouse), rear view mirror, more views of our own.
   - In Car / Bumper hide the body; the dashboard (dash.qfs, DASHHUD) is NOT drawn yet: see the dashboard item.
7. [ ] HUD (speed, rpm, gear, map, position, lap, timer), menus, loading screens; the launcher still starts the recompiled original, not lib4speed.
8. [ ] Sound: nothing (engine/effects `*.bnk` BNKl banks need an own parser, music `*.mus` ffmpeg can decode most, `show*.mus` not, speech banks, movies `*.mad` ffmpeg works).
9. [ ] Split screen, multiplayer, save games, career/tournament, options.

## B. Rendering: missing or not like the original
1. [ ] Dynamic fog regions of the HRZ file (colour/density interpolated by track slice, e.g. Hometown slices 150-300); the "effect on pixmap" value.
2. [ ] Time of day / weather variants: `3trNNn.hrz` (night), `3trNNw.hrz` (weather), `3trNNnw.hrz`; sky.fsh CHRN/CHRW/CHNW (chrome maps), CLDN/CLWD (clouds: stars at night), SUNN/SUNW (moon, weather sun);
   rain/snow particles, lightning. The tracks trk004-008 are variants of 0-3 (identical start positions).
3. [ ] Night lighting: street lights (LIGHT entities: trk006 128, trk008 191, trk007 50) have no glow/halo; headlight cones on the road, lens brightening, brighter brake lights, lights on at night start.
4. [ ] Horizon pixmap (HRZ "Has a pixmap", sky.fsh), per-track sun azimuth/elevation (Hometown azimuth fitted -107.4, elevation 32 is a guess), sun size (guess), earth gradient below the horizon.
5. [ ] Animations: texture animations (flags, water, tunnel lights), animated objects (XOBJ keyframes: 0-5 per track, e.g. trk008 5), nothing animated at all except cars.
6. [ ] LOD: the original switches car LODs by distance (it drew the MEDIUM LOD at ~6 units: 1092 vertices); we always draw "high". No track LOD, no frustum/occlusion culling (all blocks within
   3000 units are drawn: 230k-500k vertices, 60 fps v-sync limited on the Intel UHD 620, no GPU timing yet).
7. [ ] Chrome reflection: tint (177/199/218) is Hometown's for every track; the blend factor was calibrated by eye; the original's pass covers the body only (done: wheels/lamps excluded).
8. [ ] Shadows: blob only; no tyre marks/smoke/sparks/skid marks; no windscreen effects.
9. [ ] Track brightness: hills are ~24 % darker than the original (shade factor itself matches on the road), horizon of the original is paler, clouds slightly more contrasty/bluer.
10. [ ] Filtering: no anisotropic filtering, no anti-aliasing; texture upscaling only for cars (Lanczos x2), tracks not.
11. [ ] Backend: OpenGL 3.3 only (Vulkan postponed by the user), Linux only tested (Windows/macOS untested).

## C. Data / loader gaps
1. [ ] LibOpenNFS warnings: trk004 skips QFS blocks 157-162 ("width 28264" etc.), trk000 176-179 (width 0): no triangle uses a missing texture (checked: 0 vertices on the white fallback layer, no NaN),
   but whether anything should have been drawn with them is unknown.
2. [ ] FCE: polygon flags 0x80 (cout, diab), 0x5 (diab) unknown; dummies other than HF*/TR* unused; part "tiny/small body" unused; damage parts not looked at.
3. [ ] carp.txt: partly parsed (see A1). fedata missing for traffic cars (names/colours generated).
4. [ ] Per-track data not read: speeds*.bin (AI speeds), tut*.bin, *.ccm, the `.can` camera files beyond the intro, SPEEDS, track `sound` entities (1-8 per track), COL extras.
5. [ ] Extractors: BNK sound banks, MUS/MAD conversion script for NFS3, textures not exported yet (`fsh_tool.py export` works, run it when needed).

## D. Visual issues to verify against the original (not known to be wrong)
1. [?] knoc / traffic 0000 (rusty armoured truck): the chrome map smears a V pattern over the large flat rear panel; does the original reflect there at all? (per-vertex sphere UV now, like the original.)
2. [?] trk002/trk006 start, left wall: long vertical streaks on the big green wall (UV stretch or the real vine wall?).
3. [?] Lane markings on the track: not compared quantitatively; start line texture (checker) correct on all 9 tracks.
4. [?] Sky: clouds pattern/wind phase only similar; Hometown view matches within ~10 levels on the columns I measured.

## E. Bugs found and fixed in this session (for reference)
- tile seams on the ground (padding bleed), mirrored/upside-down signs (UV order, sign backs), light shafts (additive grey ramp), missing lane markings (sfx.fsh),
  FRD vs FSH texture size mismatch, car LOD choice (part groups), garbled low-poly cars (TGA origin bit ignored by the game), black spikes at cars (underside polygons, back faces),
  black box in the Corvette's rear window (glass base texture, unflipped normal), pop-up lamps leaving slivers, wrong sun side, build without optimisation (18 fps).

## F. Infrastructure
- [ ] No automated tests; reference comparison is manual (recipe in world-renderer-status.md: unattended run of nfs3hp + camera from the memory dump).
- [ ] No settings file for the viewer (all via environment variables, ~50 L4S_* switches).

## Dashboard (2026-12-06)
- DONE: In Car / Low camera draw the car's dash.qfs (640x480 picture, transparent windscreen) as sprites (src/lib4speed/dashboard.*, Backend::setSprites), rev counter and speedometer needles (orange lines, angles measured from the dial scales: tach 234 deg + 24 deg per 1000 rpm, speedo 256.5 deg + 1.54 deg per mph, hubs (243.5, 363.5) / (294, 363.5)), steering wheel sprite turned by the steering input (90 deg at full lock, a guess). Widescreen: the picture's edge columns are stretched. Our bottom text panels are hidden in the cockpit.
- TODO: needle look of the original (shape, length, shadow) and the needle response (smoothing?); the real wheel turn ratio; the four small gauges are baked into the picture (static needles); the original's top HUD bar (KPH, laps, gear, rear mirror, RPM x1000, time, position) and the minimap bottom right are not copied; other cars' dash.qfs not checked (only corv); bumper / roof views have no dash.
- USER 2026-12-06 (dashboard fine tuning, later): the steering wheel does not turn at the right angle yet (check the original's ratio / sprite pivot, compare with screenshots at full lock); the needles do not run right (compare the sweep and the zero / end positions with the original in motion, response speed). Gameplay first.
- NFS4 tracks: the player's car is not stopped by the track boundary; holding only throttle it leaves the road near slice 40
  on HILLS and drives on beside the scenery (seen 2026-12-09: 310 m off the road after 22 s). Police in the viewer: patrol works,
  chases not yet tested there; no siren lights, no speech, no helicopter, no roadblock objects.
- NFS4 cars (2026-12-09): DONE the FCE4 parts (":HB" body, ":HLFW".. wheels as turning wheels, ":O*" extras: mirrors, top,
  chassis, driver) and the reflection map from the track's sky.qfs (CHRD). TODO: which ":O*" parts the original shows when
  (":OL" pop-up lights, ":OT" top of convertibles, ":OD"/":OH" driver); NFS4 sky / clouds (sky.qfs CLDD etc., the NFS III code
  reads .hrz files); the green racing line overlay is on by default.
- NFS II SE cars on the NFS4 engine (2026-12-09, test): `--car F355` on an NFS4 track loads <name>.geo from the SE's
  GAMEDATA/SIM/CARDATA/CARDATA.VIV (the SE has no loose .geo files) and the textures of CARMODEL/PC/<name>.QFS packed into one
  atlas; physics and sound from the NFS4 car of the same name, else FF50 (L4S_NFS2_DONOR). Found: polygon flag 0x4 = mirrored
  right hand copy (reversed winding), 0x1 triangle / 0x2 quad; palette 0000 pure greens = paint (game recolours them), index
  255 transparent; model origin on the ground; wheels = rim block + tyre block, vertices away from the block position.
  TODO: the texture placement bits 0x8 0x10 0x40 0x80 (not checked: the tyre treads look wrong), the SE's own colour table,
  NFS II physics from the car's .DAT/.DES instead of a donor, the lower detail parts.
- NFS4 track boundary (2026-12-09): DONE as a stand-in: without road quads (NFS4) the car uses the walls of the virtual
  road (vroad leftWall / rightWall, ~11.7 m on Hills; Nfs3Vehicle::collideWalls, before only with L4S_OLD_WALLS). Test: Hills,
  CCOR, gas only for 25 s: the car stays inside (before: 310 m off the road at 22 s). TODO: the original's walls (the HS FRD
  stores no posData: slices from polyVroadData.vroadEntry, 8 vroad points per block; which of flags[5] is NFS III's
  polyData.flags), collisions with the fixed objects (lamp posts) on NFS4.
- NFS4 fixed objects (2026-12-09): DONE. The original (car_collide_track_objects, object_hit_kind) walks
  the RefExtraObjects of the car's block (block record +0x5a8 count, +0x5ac records of 20 bytes, the NFS III layout) and tests
  only (byte 0x13 & 3) != 0: 1 solid (radius word / 2), 2 knocked over (radius * 2; below a speed threshold solid), 3 the
  second hit kind; 0 (e.g. 0xb0, the Hills lamp posts) is no obstacle. Knocked over objects: XObj header type 4 + index =
  the block's RefExtraObject (like NFS III crosstype 4 / crossno), they fall like in NFS III. Without road quads the block
  comes from the virtual road (8 points per block) and the neighbour blocks are tested too. Tests (Hills, CCOR, --autopilot
  with L4S_AUTOPILOT_OFFSET): -5.8 m knocks sign 0 at 4 s, +5.8 m signs 3 and 8, -9 m stops at tree 4 (56 -> 2 km/h).
  TODO: the speed threshold of kind 2 (11 or 0 by car+0x1f8 & 2), kind 3, the knock orientation byte (header unknown1 guessed).
