# Development notes

The raw engineering log of this project, kept as written: the simulator's documentation, every experiment, and the
numbers behind each decision. Paths are relative to the repo root. For a guided version see
[BUILD.md](BUILD.md) and [HOW-IT-WORKS.md](HOW-IT-WORKS.md).

Simulator for the DIY handheld laser-line 3D scanner.
Ray-traces what both cameras would see during a handheld sweep, then runs a reference
reconstruction pipeline on those frames and scores it against the true part. The point
is to tune the rig and the software before (and alongside) the real hardware.

Default config = the hardware ordered 2026-11-16: 2× Innomaker U20CAM-9281M (OV9281
1280×800 mono global shutter), 3.6 mm M12 lenses, two red line lasers in an X, red LED
rings, 6 mm retro dots, 140 mm baseline toed in to 380 mm.

## Quick start

```bash
./sim rig                                   # instant geometry report (FOV, overlap, mm-per-px)
./sim run --out runs/test --frames 60       # render 60 frames + reconstruct + score (~2 min)
./sim recon runs/test --set pipeline.peak_method=com   # re-run only the software on the same frames
./sim sweep rig.baseline_mm=100,140,200 --frames 60    # compare designs
./sim view runs/test --mesh                 # 3D cloud, blue = on surface, red = ≥1 mm off
./sim compare runs/test                     # fit scan to the STL: shape error, scale, skew
python -m scansim.snapshot runs/test        # headless top/front/side PNG of the cloud

# any STL (auto-centred on the table); keep dots off small parts
./sim run --out runs/benchy --set scene.mesh=models/3DBenchy.stl --set scene.dots.on_part=false \
    --set trajectory.speed_mm_s=60 --set trajectory.lane_spacing_mm=30 --set trajectory.margin_mm=30

# same frames, different software / calibration error, side by side
./sim recon runs/benchy --name recon_plane03 --set pipeline.calib_error.plane_deg=0.3
./sim compare runs/benchy --name recon_plane03
```

## GPU renderer

`camera.renderer: auto` (default) renders on the GPU through OpenGL 4.3 / headless EGL (Mesa
radeonsi, no ROCm), falling back to the CPU ray tracer if there is no context. `gpu` / `cpu` force one.
The CPU renderer stays as the reference: `tests/test_gpu.py` checks the two agree.

| Benchy, 270 frames, same config | render time | STL compare p95 |
|---|---|---|
| CPU (Open3D ray tracer) | 405 s | 0.778 mm |
| GPU (6900 XT) | 22 s | 0.781 mm |

Workers are started with `spawn`, not `fork`: a forked child inherits the parent's EGL/Mesa state
and hangs forever with no frames written (what happened on 2026-11-16).

## Scan vs STL (`compare`)

Crops the cloud to the part, then fits rigid (point-to-plane ICP) and affine (12-param), both
Huber-weighted. Reports error as scanned / after rigid / after affine, per-axis scale %, shear
angles, and surface bias. Writes `recon*/compare.json` (includes the affine `A`, `t`).

What the sim showed (Benchy, 2026-11-16):

| injected error | as scanned | after rigid | after affine |
|---|---|---|---|
| none | 0.161 mm | 0.162 | 0.162 |
| dot map 0.5 % scale | 1.401 | **0.192** | 0.192 |
| laser plane 0.3° | 0.951 | 0.792 | **0.776** |

The affine correction only fixes *global linear* error. Calibration errors (laser plane, focal,
dot map) mostly show up as **view-dependent** misregistration, so warping the finished cloud
doesn't fix them. Use the STL comparison as the measurement, and fix the calibration
parameters. On real hardware the reference has to be something whose shape you know (gauge blocks,
a machined part, or a print you've measured). A printed Benchy differs from its STL by more than this scanner's error.

Change anything with `--set section.key=value` (repeatable) or `--config my.yaml`
(a partial YAML merged over `config/default.yaml`). Every knob is commented there.

## What gets simulated

| Thing | How |
|---|---|
| Lens | pinhole + OpenCV distortion (k1 k2 p1 p2 k3), rays per sub-pixel |
| Laser | a fan in a plane; Gaussian line profile, thickness grows away from focus, brightness ∝ 1/range × cos(incidence) × albedo, shadowed by the part |
| LED ring + retro dots | dots are real disc geometry; bright return only to the camera whose ring lit them |
| Motion | handheld serpentine sweep + slow wander + ~10 Hz tremor; motion blur by sub-rendering over the strobe |
| Sync | `camera.sync_offset_ms` makes cam1 fire late |
| Multiplex | `rig.multiplex: true` alternates laser groups per frame |
| Sensor | optical blur, shot noise, read noise, full well, 8/10/12-bit ADC, saturation |
| Calibration error | `pipeline.calib_error.*` perturbs what the pipeline *thinks* the rig is |

Not simulated: speckle, shiny/translucent surfaces, rolling shutter, USB frame drops, real trigger electronics.

## Outputs (`runs/<name>/`)

- `frames/cam0|cam1/NNNNNN.png` — the images (same format the real cams will give)
- `gt.npz` — true rig pose per frame for each camera, laser group
- `calib_true.json` — the true rig (intrinsics, extrinsics, laser planes)
- `part.ply`, `table.ply`, `dots.npz` — scene
- `preview_frame0.png` — both cameras side by side
- `recon/report.txt|json`, `recon/cloud.ply` (coloured by error; table removed: RANSAC plane + keep the part's connected blob, `pipeline.remove_ground`), `recon/ground.ply` (what was removed), `recon/cloud_gtpose.ply`, `recon/poses.npz`

The report shows errors twice: **full pipeline** and **true poses**. If those differ, the error
comes from tracking. If both are bad, it comes from peak finding or triangulation.

## Code map

| File | Role |
|---|---|
| `scansim/geometry.py` | Camera / Laser / Rig models, frames, (de)serialisation |
| `scansim/scene.py` | test part (or your STL), table, dot placement |
| `scansim/trajectory.py` | handheld motion |
| `scansim/render.py` | the ray tracer + sensor model |
| `scansim/simulate.py` | renders a run (multi-process) |
| `scansim/rigreport.py` | design numbers without rendering |
| `scansim/recon.py` | **the pipeline**: dot detection, pose tracking, laser peaks, triangulation, scoring |
| `scansim/compare.py` | scan vs STL: rigid + affine fit, scale / skew |
| `scansim/snapshot.py` | headless orthographic views of a cloud |

`recon.py` reads frames from disk like the real hardware will, so it's meant to become the real
pipeline. Point it at real captures once there's a real calibration.

## Dots on the part vs on the table (2026-11-16)

`scene.dots.on_part` / `on_table`. Part dots only go where the surface under the whole sticker is flat
within `flat_tol_mm` (a flat disc on a curve is partly buried and its seen centre shifts). Small or organic
parts need 3 mm dots (`scene.dots.diameter_mm=3`) at 7-10 mm spacing to fit enough of them.

| model, serpentine+orbit | dots | pose error mean / p95 | STL compare p95 |
|---|---|---|---|
| Dauntless | table, 6 mm | 0.023 / 0.046 mm | 0.30 mm |
| Dauntless | part only, 3 mm @ 10 mm | 0.33 / 0.79 mm | 0.33 mm |
| Gunner | part only, 3 mm @ 7 mm, tol 0.3 | 2.1 / 4.5 mm | 0.60 mm |
| Tank | part only, 6 mm @ 10 mm | 0.28 / 0.55 mm | 0.36 mm |

Part-only dots track, but poses are ~10x worse than with dots spread over the table: a small cluster
has a short lever arm. Best is both (part dots so the part can be flipped, table dots for accuracy).
The tracker re-acquires by voting for the dot pattern's image shift (`pipeline.reacquire_px`), and only
accepts a pose if `min_inlier_frac` of the detected dots are inliers (a few matches out of many = wrong lock).

## Scan paths: top-down vs wave (2026-11-16)

`trajectory.mode=serpentine+wave` sweeps over the top, then circles the part 3x while moving between
15 deg (nearly side-on) and 65 deg, aiming lower on the part when low. Dots on the part only:

| model | top + 45 deg orbit: coverage | top + wave: coverage | STL p95 | frames tracked |
|---|---|---|---|---|
| tank | 72% | 87% | 0.38 mm | 100% |
| gunner | 93% | 98.5% | 0.61 mm | 99.8% |
| Dauntless (34 mm tall, flat) | 93% | 96% | 0.41 mm | 69% |

Flat parts lose tracking at the low end of the wave (their dots are seen edge-on): use
`trajectory.wave_elevation_deg=[30,65]` or add table dots. Undersides (tank belly, between the tracks)
can't be seen from above 15 deg; flip the part for those.

Recon is parallel (image work on all cores) with an analytic Gauss-Newton pose solve:
~35 s -> ~12-15 s per 600 frames, same results.

## Fine detail: what limits it (tank, wave path, dots on part)

Detail coverage = share of the part surface with a scan point within 0.5 mm.

| path | detail coverage | note |
|---|---|---|
| wave, 150 mm/s | 76.5% | laser lines 5 mm apart (speed / fps) |
| wave + close passes 220-380 mm (`wave_standoff_mm`) | 66.4% | worse: cams converge at 380, stereo check fails more up close |
| wave, 75 mm/s | **83.8%** | lines 2.5 mm apart: track teeth, deck studs, exhausts come out |
| wave, 75 mm/s + close passes | 74.9% | |

Line spacing (hand speed / camera fps) is what limits detail, not distance. 60 fps at 150 mm/s = 75 mm/s at 30 fps.

## Looking at a scan without the STL

- `./sim view runs/x --plain`   grey cloud shaded by its own normals
- `./sim view runs/x --surface` Poisson mesh from the cloud alone (saved as `recon/surface.ply`, opens in MeshLab/Blender)
- `./sim shots runs/x`          headless GPU images: `recon/scan_cloud.png`, `recon/scan_surface.png`

Normals are oriented with the per-point direction to the scanner, which recon stores in `cloud.ply`
(re-run `./sim recon` on runs made before 2026-11-16 late, or the surface comes out inside-out).
Dark = back of the surface (seen through a hole or from inside). Round holes = retro dots (no laser under a sticker).

## Multi-scan: turn the part, stitch (2026-11-16)

Stickers stay on the part, so put them all over it (`scene.dots.all_sides=true`, same dots in every
orientation) and turn it between scans (`scene.mesh_rotation_deg=[rx,ry,rz]`; tank: `[0,90,0]` = on its side,
`[90,0,0]` = on its nose). Then:

    ./sim merge runs/a runs/b ... --out runs/merged          # dots (default) or --method surface
    ./sim shots runs/merged                                  # scan-only images + surface.ply

The stitcher uses only what hardware has (each scan's cloud + the dots it saw): finds the same dot
constellation in two scans by distances (no IDs), Kabsch, then point-to-plane ICP. `part_pose.txt` (truth) is
only used to score it. Tank, 6 orientations at 75 mm/s, dots on part only:

| | outer surface within 1 mm / 0.5 mm | stitch error vs truth |
|---|---|---|
| one scan alone | 69-84% / 61-75% | |
| **6 merged** | **97.2% / 94.3%** | 0.06-0.14 mm mean, 0.26 max (dots) |
| 6 merged, surface features only | 97.3% / 94.4% | 0.09-0.19 mm mean, 0.28 max |

Needed on the way: **relocalization** (lost tracking -> triangulate the dots both cams see, find that
constellation in the dot map; upside-down scan went 17.7% -> 96.3% tracked), and ground removal that finds
the table when it's 2% of a tall part's cloud (RANSAC over planes the scanner and the part are both above,
sampling low points; table-band thickness measured per scan).

Time per orientation (75 mm/s, ~2700 frames): render ~2.5 min on the GPU (8 workers), recon ~1.5 min.

## Accuracy vs detail: edge trim, smoothing, scale (2026-11-17)
Small, curvy parts (gunner, 108 mm): 6 mm stickers find no flat spot -> 0 dots. Use
`scene.dots.diameter_mm=3 part_spacing_mm=5 flat_tol_mm=0.3` (~65 dots). The sim now warns under 4 dots.

`pipeline.edge_trim_px=5` drops laser-line points next to depth jumps and at line ends (where the line
runs over an edge, the peak smears across two surfaces and the point floats). Recon a run with it:
`./sim recon runs/X --name recon_trim --set pipeline.edge_trim_px=5`, merge with `--recon recon_trim`.

| 6-scan merge | coverage 1 mm / 0.5 mm | error vs STL mean / p95 |
|---|---|---|
| tank, default | 97.2 / 94.3% | 0.214 / 0.602 mm |
| tank, edge trim 5 px | 93.9 / 91.3% | 0.159 / 0.467 mm |
| gunner, default | 100 / 99.4% | 0.353 / 0.839 mm |
| gunner, edge trim 5 px | 96.8 / 91.1% | 0.201 / 0.527 mm |

Off by default: better numbers, but it costs coverage at edges, and the surface does not *look* smoother.
The orange-peel texture on the tracks is ordinary measurement noise (~0.1-0.2 mm on 2-3 mm links);
point smoothing (MLS) improves the numbers but not the look. The real lever is resolution: at 380 mm
a pixel is 0.32 mm; `sim rig --set camera.focal_mm=6 --set rig.converge_mm=220 ...` gives 0.11 mm/px and
~5x less depth error per px of line error. But the path planner aims at the part centre from a fixed
standoff, so a close rig (145 mm view) or a big part (tank x12, 2.3 m: scanner inside the part 32% of
the time) gets ~2% coverage. TODO: surface-following path (stand off from the surface, not the centre).

## Any size, any rig: cover path + rig presets (2026-11-17)
`trajectory.mode=cover` plans like a person scanning: sample the outer surface, group it by facing direction
(26) and into patches ~0.45 x the rig's view, one viewpoint per patch at the standoff along the normal
(tilted when the line of sight is blocked; never under the table), a nearest-neighbour + 2-opt tour,
then a dense path pushed out wherever a move would come within 0.5 x standoff of the part. Along the
whole path it counts dots that would be in view and eases back (up to 1.6 x standoff) where < 8.
Everything is in units of the view, so a 60 mm figure and a 2.4 m tank both work (tests/test_scale.py).

`auto` settings follow the rig: `trajectory.standoff_mm` (= rig.converge_mm), `pipeline.depth_range_mm`
(0.45-1.75 x), `rig.laser_focus_mm`, `lighting.led_ref_mm` (ring light rated for the working distance),
the table (grows with the part), and `pipeline.px_scale`: pixel thresholds are tuned for 0.317 mm/px;
geometry ones scale with px per mm, laser-line ones with the line width in px, the stereo gate with sqrt.

Rig presets (`--config config/rigs/<name>.yaml`):
| preset | working distance | mm per px | view | dots |
|---|---|---|---|---|
| (default) | 380 mm | 0.32 | 253 mm | 6 mm |
| mini | 220 mm, 6 mm lens, 100 mm baseline, 0.3 mm laser | 0.11 | 88 mm | 3 mm @ 7 mm |
| large | 700 mm, 260 mm baseline, 1 mm laser | 0.58 | 467 mm | 10 mm |

Single scans, cover path, upright, dots on the part only:
| part | rig | tracking | coverage 1 mm | error mean / p95 |
|---|---|---|---|---|
| tank (195 mm) | default | 98.7% | 95.6% | 0.180 / 0.539 mm |
| tank | mini | 97.0% | 93.1% | **0.075 / 0.216 mm** |
| gunner (108 mm) | mini | 84.5% | 97.6% | 0.138 / 0.324 mm |
| tank x12 (2.3 m) | large, 200 mm/s, 15k frames | 86.6% | 79.3% (83.0% true poses) | 0.285 / 0.524 mm |

(old serpentine+wave path, tank, default rig: 91.3% coverage; tank x12 with it: 3.8% even with true poses.)
Dot density matters on the mini rig: 6 mm dots only fit 94 spots on the tank -> 59% tracking; 3 mm @ 5 mm
-> 902 dots blank ~18% of the surface; 3 mm @ 7 mm is the balance.

## Hot shape detection: planes + cylinders from the raw laser lines (2026-11-17)
`scansim/shapes.py`, on by default (`pipeline.shapes.enabled`). Per frame, in the scanner's own frame
(before any pose): each laser line (cam0, already stereo-confirmed) is split at gaps/jumps, whole runs that
fit a circle much better than a line become arcs, the rest is split into straight pieces. "Straight" is judged
against that string's own noise (second differences), so it adapts to any rig. Two straight pieces from the
two lasers of the X that are coplanar within noise = a plane from ONE frame. After tracking, candidates go
to the part frame, merge (3 deg / 0.6 mm), and refit on every straight piece lying in them. Arcs are grouped
by radius, their centres clustered (they lie on the axis), axis from the surface normals, RANSAC circle.
Score: flatness vs noise (rms/noise ~1 = flat; gently curved faces fit worse than their noise), frames,
size, view spread. The table is recognised from ground removal and set to `go`.

    ./sim shapes runs/X                      # list (truth columns are simulator-only)
    ./sim shapes runs/X --auto 0.7           # keep score >= 0.7, drop the rest;  --keep 3,7 --drop 5
    ./sim shapes runs/X --snap --png         # cloud_snapped.ply (points on kept shapes moved onto them), shapes.png

Tank, cover path, default rig, one scan: plane 1 (deck, 924 frames) is 0.012 mm / 0.03 deg from the STL face
while single points are ~0.1 mm noisy. Snapping onto the 4 auto-kept planes: those 138k points go from
0.076 -> 0.024 mm mean (p95 0.219 -> 0.075). Cylinders (123): radius within ~0.03-0.2 mm, but few frames each
(the X cuts them obliquely -> ellipses; circle-only arc test misses many). TODO: ellipse arcs; boxes
(perpendicular plane triples); phase 2 = confirmed shapes as tracking anchors next to the dots.

## Zebra stripes, dot trimming, second pass (2026-11-17)
The ridges along the laser strokes come from per-frame pose error: rebuilt with the TRUE poses they mostly
vanish (only fine sensor noise remains). Two fixes, both on by default:
- `pipeline.dot_trim`: ~10% of dot centres are 1-2 px off (oblique / partly hidden / crossed by the laser);
  after the solve, dots > 3x the median reprojection error are dropped and the pose re-solved.
  Tank: pose error 1.24 -> 0.88 mm, 0.20 -> 0.14 deg.
- `pipeline.refine` (scansim/refine.py, "phase 2"): every frame re-solved with its dots + its own laser
  points on a reference built from all frames (voxel-averaged cloud, wide normals) and on confirmed hot
  shapes (exact planes/cylinders, score >= 0.8) as anchors. 3 rounds, ~30-60 s.
| one scan, cover path | before | trim + refine | true poses (floor) |
|---|---|---|---|
| tank, default rig, mean error | 0.180 mm | 0.156 mm | 0.120 mm |
| gunner, mini rig, mean error | 0.138 mm | 0.130 mm | 0.099 mm |
Recovering LOST frames from geometry alone made things worse in tests (wrong poses slipped in), so a lost
frame only comes back with >= 5 agreeing dots and its points on the surface.
Pictures now carry the title, the size of what is shown and a scale bar per view.

## Best so far: mini rig + 0.15 mm laser, 6 scans merged (2026-11-17)
`--config config/rigs/mini.yaml --set rig.laser_fwhm_mm=0.15 --set rig.laser_rayleigh_mm=30` (blue-laser class;
the thinner beam stays sharp over only ~+-30 mm, which is simulated), cover path, 6 orientations -> runs/tankmini6_*.
Single scans: 0.032-0.050 mm mean error, 81-86% coverage. Stitch error 0.013-0.022 mm.
| tank, 6-scan merge | coverage 1 mm / 0.5 mm | error vs STL mean / p95 |
|---|---|---|
| default rig, 0.5 mm laser | 97.0 / 94.3% | 0.194 / 0.599 mm |
| mini rig, 0.15 mm laser | 96.0 / 90.0% | **0.054 / 0.205 mm** |
Also added: refine drops frames whose points fit the shared surface far worse than the rest (median + 6 MAD;
reference only from places seen by >= 3 frames, so a bad frame can't vouch for itself); `remove_strays`
when no table was seen (cover paths on small rigs barely see it); stray filter on merged clouds.

## Real rig: capture + sync (2026-12-08)

`tools/realscan.py` drives the real hardware: Nano trigger (`firmware/trigger_nano`) + both U20CAM-9281M cameras.

```
.venv/bin/python tools/realscan.py --check 5     # headless: fps per cam, Nano count, A/B sync, laser peaks
.venv/bin/python tools/realscan.py               # live window: rectified cams, laser lines, 3D points coloured by depth
.venv/bin/python tools/realscan.py --record      # also save every raw MJPEG frame to runs/real/<time>/
```
Keys: space save points (PLY) + images, r record, l laser mode, [ ] exposure, t trigger on/off, q quit.

- Nano: CH340 clone, old bootloader. Flash: `arduino-cli compile -u -p /dev/ttyUSB0 -b arduino:avr:nano:cpu=atmega328old firmware/trigger_nano`
  (arduino-cli in ~/.local/bin). Serial needs the `dialout` group, or `sudo chmod 666 /dev/ttyUSB0` after each plug-in.
- Wiring: D9 -> cam A FSIN+, D10 -> cam B FSIN+, GND -> FSIN-. Lasers on D5/D6 via 2N7000, one cam STROBE -> D2 (not fitted yet).
- **Trigger mode tops out at ~52 Hz** (free-run 120). Default 50 Hz: 1:1 pairs, B-A ~0.25 ms. At 50 Hz scan ~60 mm/s for the
  line density the sim assumed at 120 fps/150 mm/s.
- Opening a V4L2 stream resets exposure: controls are set after the stream starts. 1 ms = laser-only image.
- Frame times are the host arrival clock (V4L2 buffer timestamps move in 4 ms steps).
- No tracking yet: points are per frame, in camera-A rectified coordinates. Dots need light at the lens (ring/torch):
  under room light the printed rings are unreadable at usable exposures.
- One-off tests + first sample data: `tools/realtests/`, `runs/real/first_test/` (floor plane rms 0.34-0.40 mm from one still pair).

### Wiring (soldered Nano, 2026-12-13) + focus / debug modes
FSIN: D9 -> cam A, D10 -> cam B. FET gates: A0 laser A, A2 laser B, A4 LED rings (both lenses).
Nano commands added: `l0/l1/l2` LEDs off / flash with each exposure (default) / on; `m3/m4` laser A only / B only;
status also reports `trigs` (Timer1 pulses sent).

    ./.venv/bin/python tools/realscan.py --focus    # free-run, LEDs on: sharpness bar per cam, turn lens to 100%
    ./.venv/bin/python tools/realscan.py --hwtest   # each laser / LED ring alone -> OK/FAIL per camera
    ./.venv/bin/python tools/realscan.py --debug    # hwtest, then 4 Hz live view: per-frame strip of laser A/B + LED seen

Focus at the working distance (~400 mm), lock the lens, then re-run stereo calibration.

### Calibration + rigidity findings (2026-12-13)
- `tools/stereocal.py` now: SYNCED by default (Nano FSIN 20 Hz, lasers/LEDs off; `--free` = old unsynced way),
  hand-held OK (only blur matters), one shared exposure for both cams (`ExposureLink`), auto WB / backlight comp /
  anti-flicker OFF (they made cam B drift), camera reconnect on USB drop-out, flat-on views capped at 8 (they
  calibrate badly), 2 min warm-up hold (`w` skips), board size remembered (`tools/camprobe_out/calib/last_board.json`).
- `tools/rigtest.py`: calibration-free rigidity test (pixel shift of every corner per camera; B-A matters).
- Findings: lens model fine (mono 0.08-0.10 px); cameras exposure-synced (FSIN->exposure 9.05 ms A / 9.09 ms B);
  stereo stuck at 0.37-0.41 px because the printed mount flexes: ~0.2 deg A-vs-B jumps when handled
  (yaw when set down, pitch/twist when hand-held) = ~5 px = ~4 mm depth at 400 mm; + ~0.5 px A-vs-B thermal
  settle in the first ~90 s. FIX: stiff metal bar/plate, 4 screws per board, handle at the centre, glued lenses.
- Current `config/calib/stereo_latest.yaml` = 20261213_205226 (hand-held, 0.41 px): rough use only.
- GOTCHA: ~9 ms FSIN->exposure delay: at 50 Hz (10 ms high) the trigger-gated lasers only cover ~0.95 ms of the
  exposure -> keep exposure <= 0.9 ms at 50 Hz or move laser timing in firmware.

### Dot tracker / real scanning (2026-12-13): `tools/dottrack.py`
Live: `./.venv/bin/python tools/dottrack.py [--record]`; offline: `--from runs/real/scan_<t>/raw`.
Per synced pair: retro dots (segment >110, peak >=160, dark-ring check rejects laser segments + headlight glints)
-> rectified centres -> unambiguous row pairs -> 3D (rig = rectified A frame). Pose: reprojection fit of the map
in BOTH cameras (dots seen by only one camera count), 3D constellation search (scansim.merge.match_dots) when lost.
Map built on the fly (first frame = world), dots confirmed after 3 sightings. Laser profiles (thresh 100, dots
masked) -> world -> cloud.ply. Static test: 100% tracked, pose noise 0.04 mm / 0.02 deg with only 3 dots.
Needs MORE DOTS: the car front shows ~5-6 per camera, 3 in both.

### Drift cleanup (2026-12-13): `tools/dotba.py` + dottrack
Duplicate dots (< 12 mm, never seen in the same frame) merged + bundle adjustment of all poses and dots; runs in
the background while scanning (every ~3 s, every 5th frame) and once over everything when saving; the viewer
redraws after each correction. `--map-first` (live, key m) / `--two-pass` (offline) = map dots first, freeze,
scan against the fixed map. `--no-ba` = old behaviour. Car recording: ghost (double hood) gone; tracked 93 -> 97%,
rejected jumps 195 -> 48, dots 264 -> 116 (closer to the real count). Final pass ~40 s for 8000 frames.

### 2026-12-14: plane check, interleave, camera-B tilt tracking, real shapes
- Laser-plane check: the two laser planes are fitted per scan (rig frame, RANSAC); points > 1 mm off the frame's
  plane are dropped. Removed the "shotgun" spray (LED-ring highlights on glossy Lego paired as laser).
- Interleave (firmware `i1`, default in dottrack live): even trigger = LED rings only (dots), odd = lasers only
  (A/B alternate). Laser frames placed by interpolating between neighbouring dot frames; laser threshold 40.
  Recordings carry raw/meta.json {interleave}.
- Camera-B tilt tracking: B's rectified rows drifted -8.5..+3.5 px vs A during a hand-held scan (lens/mount
  rocking ~0.3 deg). Each dot frame measures the offset and updates a tilt estimate applied to pairing, pose fit,
  BA, rays and laser rows. Bad segment 21% -> 85% tracked. Sideways motion not observable -> rigid mount needed.
- `tools/realshapes.py <scan dir>`: scansim.prims (CGAL RANSAC) on a real cloud. Works for big flat faces now;
  Lego studs/steps need ~0.2 mm surface noise (now ~0.8 mm): metal mount + glued lenses + recalibration + spray.

## Known shortcuts / TODO

- `pipeline.init_from_gt: true` — frame 0 pose comes from ground truth (no bootstrap yet).
- The dot map is known (simulator gives it); real life needs a dot-map building step.
- Surface error is unsigned distance to the true mesh (it doesn't see errors *along* the surface).
- Next: simulated ChArUco + laser-plane calibration so calibration error comes out of the real procedure instead of being injected.
- Next: calibrate against a reference scan: optimise laser planes / focal / dot-map scale so the scan matches the STL.
- Outlier tail: a few wrong-plane points (whole-scene rms 0.77 vs p99 0.30 on the test block). Part-only error on the Benchy (p95 0.78) is much worse than the table (0.17): edges, grazing angles.

## iPad test page

`./.venv/bin/python tools/ipadtest/server.py`, then open the printed `https://` address in Safari (it warns about the
self-signed certificate once). Tests both USB cameras through a hub on the iPad, and how fast the iPad does the image
and stereo steps on recorded frames (the rig pose step is not included). Results: `tools/camprobe_out/ipadtest/`.

## Native tracker (phone / Pi)

`native/`: C++ port of dottrack.py's position tracking, dot map, laser placement and drift cleanup (`track.hpp`, no
dependencies), plus tools to test it on recordings. Tracking only: no camera input, recording or display yet.

    cd native; g++ -std=c++17 -O3 -march=native replay.cpp -o /tmp/replay -lpthread
    ../.venv/bin/python features.py ../runs/real/<scan>/raw /tmp/scan.bin     # dots + laser peaks, writes scan.calib.txt too
    /tmp/replay --selftest /tmp/scan.calib.txt
    /tmp/replay /tmp/scan.bin /tmp/scan.calib.txt -o OUT_DIR                  # --all-dots for recordings without interleave
    ../.venv/bin/python pyref.py /tmp/scan.bin PY_DIR; ../.venv/bin/python compare.py PY_DIR OUT_DIR --cloud

Beyond the Python: cleanup on its own thread (`--async`; `--lag N` makes its delay repeatable for tests), poses held near
the tracked ones in the cleanup (PRIOR_MM), proof required after losing the dots (RELOCK_*), predicted pose tried before
a wide search (PREDICT_FIRST), frames that don't fit the final map left out (DROP_MM). `tools/phonetest/`: camera and
image-step tests for a rooted phone; build with `zig c++ -target aarch64-linux-musl -static`.

### Live scanner on the phone (or a Pi)

`native/scanner.cpp` + `rig.hpp` (cameras, Nano, recorder) + `img.hpp` (image step) + `www/controls.js`: capture, tracking,
recording and the web page in one program. Needs root on Android (camera devices, wake lock).

    native/build.sh arm                     # static binary, fetches its toolchain on first use
    native/phone/install.sh [demo RAW_DIR]  # PC -> phone over adb, /data/local/scanner (calibration included: rerun after calibrating)
    native/phone/app/build.sh               # after changing the app; install.sh installs it too

On the phone: open **3D Scanner** in the app drawer (allow root once). Back steps back inside the pages (3D view -> list,
cameras -> scan page); off the last page it returns to the start screen and stops the program, asking first only while a scan runs. Without the app:
`su -c 'sh /data/local/scanner/start.sh [demo|stop]'`, then http://localhost:8765; other devices: port 8765 on the phone's address.

Scans land in the phone's `Scans/scan_*/raw` in the same layout as realscan.py --record, so `tools/dottrack.py --from` works on
them. Tested on the rig 2026-12-21 (hub: both cameras at 50 Hz + Nano over usbfs; camera settings are written twice, a
different value first, because the driver skips a write that matches its stale copy after a replug).

Speed (2026-12-21, bracket scan, 13373 frames, Nothing Phone 2): final cleanup 20.3 s -> 2.3 s (one block per frame and dot
in the Schur step, SIMD Cholesky, 4 cores after Stop, stops at FINAL_RTOL 1e-5: every pose within .033 mm of the full 40
steps), worst live frame 61 -> 7 ms (3D search tries each dot triple once, keeps its tables while lost), busy threads pinned
to the fast cores (an image is 8 ms on a slow core, 2 on a fast one). The old tracker already moves a weakly tied stretch of
the 12-14 car scan by up to 11 mm on a one-frame change in cleanup timing; the new one stays inside that.
Battery (2026-12-21): the rig runs only while the scan page is open or a scan runs. The program starts with cameras + Nano
asleep; the page's /status polls wake them (~2.5 s; the Nano is opened without the DTR reset), 20 s without a poll puts
them back to sleep (Nano stopped + closed, streams off, rig USB devices + hub set to autosuspend). Ready state triggers at
10 Hz, scans at 50. Wake lock only while scanning. The page stops polling when hidden, the app pauses its WebView, and the
3D view draws only when something changed. Measured, screen on: rig awake at 10 Hz ~+450 mA over asleep.
Past scans: `library.html` (button on the scan page and in the app): list, 3D view (height colours), delete. Endpoints
`/scans`, `/cloud?name=&max=`, `/cmd?do=delete&v=`; `/ping` checks the program without waking the rig.
Tools: `PROG=imgbench native/build.sh arm` (image step per core), `replay ... --final-rtol X --threads N`, `SLOW=ms replay`
lists slow frames.
