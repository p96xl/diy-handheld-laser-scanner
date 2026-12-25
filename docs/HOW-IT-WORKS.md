# How it works

The detailed version: what each part does, the numbers behind the choices, and the things that turned out to matter.
Plain-language summary first in each section; the specifics follow.

- [The idea](#the-idea)
- [Timing: the Arduino](#timing-the-arduino)
- [Image step](#image-step)
- [Stereo](#stereo)
- [Where is the scanner? (tracking)](#where-is-the-scanner-tracking)
- [Keeping it straight (drift cleanup)](#keeping-it-straight-drift-cleanup)
- [From laser frames to the cloud](#from-laser-frames-to-the-cloud)
- [Running it on a phone](#running-it-on-a-phone)
- [Speed and battery](#speed-and-battery)
- [How the design was chosen (the simulator)](#how-the-design-was-chosen-the-simulator)

## The idea

Two calibrated cameras see the same laser stripe. For each image row, the stripe's horizontal position differs a
little between the two cameras (the *disparity*); that difference gives the distance. That's a few thousand 3D points
per frame, but in the scanner's own coordinates. To combine frames, the scanner has to know where it was for each
one: that's what the sticker dots are for. They're a fixed constellation in the world; seeing them gives the pose.

Why two cameras and not one camera + a calibrated laser plane (the classic single-camera triangulation)? Two cameras
measure the stripe directly, so the laser can be any cheap module, slightly wobbly or not, and the same cameras also
triangulate the dots for tracking.

## Timing: the Arduino

**Plain:** the Arduino makes both cameras take each picture at the same instant, and decides which light is on for it.

- **Hardware trigger.** Timer1 on the ATmega328 generates the frame clock (default 50 Hz, 50% duty) on D9 and D10,
  wired to each camera's FSIN input (optocoupler, ~19 mA, hence one pin per camera). Both cameras expose on the same
  edge: measured B-A offset ~0.25 ms of *arrival* jitter; the exposures themselves start ~9.05 ms / 9.09 ms after the
  edge, i.e. together.
- **Trigger mode** on the U20CAM firmware is enabled through the UVC control that's labelled
  `focus_automatic_continuous` (the vendor reused it). The camera must be in its **120 fps MJPEG** mode to take every
  pulse; in 30 fps mode it takes every second one. Triggered mode tops out at **~52 Hz**; above that pulses get
  dropped. Hence 50 Hz.
- **Exposure 0.9 ms.** Short enough that the room is nearly black and only the lasers and the lit dots show; the lasers
  are only on during the high half of the trigger period, and the exposure starts ~9 ms after the edge, so it has to
  end before ~10 ms.
- **Interleave.** Even pulses: LED rings only (dot frames). Odd pulses: lasers only, A and B alternating (laser
  frames). With rings and lasers in separate frames, ring reflections on glossy surfaces can't be mistaken for laser
  (that used to produce a "shotgun spray" of false points). Dot frames and laser frames are told apart by dot count
  and brightness, so nothing has to be counted in sync.
- **Serial protocol** (115200): `g`/`s` go/stop, `r<hz>`, `m0..m4` laser modes, `l0..l2` LED modes, `i0/i1`
  interleave, `?` status. See the sketch header.

## Image step

**Plain:** for each picture, find the bright round dots, or find the thin laser line, and ignore everything else.

- MJPEG frames (~20-35 KB at these exposures) are decoded by libjpeg-turbo, **Y channel only** (the sensor is mono; the
  chroma is padding). The frames have no restart markers, so each decode is sequential; the two cameras' frames are
  decoded on two cores in parallel. ~1.4 ms per image on the phone's fastest core.
- **Dots:** threshold segments > 110, flood fill, then: area 8-800 px, fill ratio > 0.45, aspect 0.33-3, peak ≥ 160,
  and a **dark-ring test** (the stickers are white retro dots with a black ring; laser specks and glints fail it).
  Centre = intensity-weighted centroid.
- **Laser:** rectification maps (OpenCV-equivalent, fixed-point bilinear) are applied only to 16-px row blocks whose
  source area has light in it (most of the image is black). Per row: 5-tap blur, local maxima over ±4 px above
  threshold, one peak per 12 px. The sub-pixel centre is the brightness-weighted centre of the whole peak, out to the
  dark valley on each side (at most ±8 px). The wide window averages out pixel noise, JPEG blocks and laser speckle, and
  stopping at the valleys keeps a second line (fast mode) out. Against the old 5-px centroid, on the same recordings:
  noise within a line 0.215 → 0.136 mm on glossy white Lego, 0.172 → 0.13 mm on the bracket; the surface doesn't move
  (< 0.03 mm). Using only the brightest 3 px, to dodge the glow inside white plastic, was worse (0.33 mm).

## Stereo

- Images are rectified so a point appears on the same row in both cameras. Dots pair up when they're on the same row
  (±2.5 px), inside the disparity range for 200-900 mm, and the match is unique both ways.
- Laser peaks pair up row by row when both cameras have the same number of peaks (≤ 4) in that row.
- **Camera B tilt tracking.** On the printed frame, camera B rocks by up to ~0.3° when handled, which shifts its
  rectified rows by several pixels and breaks row matching. Each dot frame measures the row offset from the dot pairs
  and updates a tilt estimate that's applied to pairing, pose fitting and laser rows. This took a hand-held scan from
  21% to 85% tracked on a bad stretch. (It can't see sideways motion, hence: build a stiff frame.)

## Where is the scanner? (tracking)

**Plain:** the dots it has seen so far form a map. Each new frame, it finds the position where the map's dots would
appear exactly where the cameras see them.

- **Map:** dots triangulated in the first frame define the world. New dots are added when seen in stereo, or when
  single-camera sightings from different frames intersect ("rays"). A dot counts as confirmed after 3 stereo or 5
  single-camera sightings.
- **Pose:** start from a constant-velocity prediction, match map dots projected into each image to the detected dots,
  then Levenberg-Marquardt on the 2D reprojection error in **both** cameras (dots seen by only one camera still
  count), Huber loss, exact derivatives. Three matching rounds with shrinking gates (12, 5, 3 px). Accepted if the rms
  is under 1.5 px.
- **Lost and found:** after a gap, it searches the map in 3D for groups of 3 dots whose distances match 3 dots in the
  frame (every triple once, ≤ 300), aligns, and grows the match. A re-found pose must **prove** itself: ≥ 4 dots,
  < 0.8 px rms, ≥ 70% of what the cameras see explained, and a geometry that pins it down to < 1 mm. Without the proof
  it could lock onto a wrong-but-similar part of the map and shift everything by centimetres.
- **Jump check:** a pose that moved more than 12 mm or 4° per frame from the last good one is rejected.

## Keeping it straight (drift cleanup)

**Plain:** small errors in each frame's position add up as you scan. Every few seconds the scanner re-solves all the
positions and all the dots together so that everything agrees, and once more thoroughly when you stop.

- **Bundle adjustment** over poses + dot positions, Huber cost on reprojection in both cameras. Every 150 tracked
  frames on every 5th frame (keyframes), on its own thread on a copy of the map; the result is carried over and the
  frames in between follow their neighbouring keyframes. The final pass uses every frame.
- **Solver:** poses are eliminated per frame (Schur complement), leaving a dense system of 3 × (number of dots), solved
  by Cholesky. One block per (frame, dot) even when both cameras saw it, SIMD dot products, and on Stop the work is
  split over 4 cores. Stops when an iteration gains less than 1e-5 of the cost (every pose ends within 0.033 mm of
  running all 40 iterations).
- **Prior:** each pose is softly held to where tracking had it (5 mm slack at 400 mm). Frames with good dots are ~20×
  better determined than that and move freely; a stretch tied to the rest by only a few dots no longer swings away.
- **Duplicates:** two map dots closer than 12 mm that were never seen in the same frame are the same physical dot
  (created twice after a tracking gap) and get merged; that's what closes loops.
- **Unsure frames:** after the final pass, frames whose dots pin their pose to worse than 2 mm are left out.

## From laser frames to the cloud

- A laser frame sits between two dot frames; its pose is interpolated between theirs (rotation and translation, on
  SE(3)). Frames more than 4 frames away from a tracked dot frame are dropped.
- **Laser-plane check:** each laser draws a plane in the scanner's own coordinates. After the first ~40 000 points, both
  planes are fitted (RANSAC + least squares); from then on, points more than 1 mm off their plane are dropped. Real
  laser hits are always on a plane; reflections and mismatches mostly aren't.
- Output: `cloud_live.ply` (float32 x, y, z in the first frame's coordinates, mm) and `summary_live.txt`, plus every raw
  camera image (`raw/A`, `raw/B`, `frames.csv`) so the scan can be redone later.

## Running it on a phone

**Plain:** Android normally only lets apps use cameras through its own camera system, which doesn't support these
cameras' trigger mode or 120 fps MJPEG over USB. With root, the scanner skips all that and talks to the Linux kernel
underneath, like it would on a laptop.

- **One static binary.** C++20, built with zig's clang for `aarch64-linux-musl` (or `x86_64`), libjpeg-turbo with NEON,
  no other dependencies. ~900 KB.
- **Cameras:** V4L2 directly (`/dev/video*`, mmap buffers, MJPEG). Found through sysfs, identified by USB port (both
  boards report serial "SN0001"). A camera that's re-plugged forgets its settings while the driver keeps its cached
  values, so every control is written twice (different value first).
- **Arduino:** Android kernels usually don't include the CH340 serial driver, so the program includes a tiny one:
  USB control transfers over usbfs (`/dev/bus/usb/...`), same init sequence as Linux's `ch341.c`, without asserting DTR
  (so opening it doesn't reset the Nano). On a laptop it uses `/dev/ttyUSB*` normally.
- **USB bandwidth:** each camera in 120 fps mode reserves 3072 bytes per 125 µs microframe; two of them on one USB 2.0
  hub fit (just). Measured on the phone: both at 120.7 fps, no bad frames.
- **Without root** (`native/rig_uvc.hpp`): the app asks Android for the devices (USB permission; Android 9+ also wants the
  camera permission before it will offer a USB camera), opens them and starts the engine (shipped in the APK as
  `libscanner.so`) as its own child process, handing over the open USB file descriptors on a local socket (SCM_RIGHTS).
  The engine then does uvcvideo's job in user space: reads the descriptors, VS_PROBE/COMMIT for MJPEG 1280×800 at 120
  fps, picks the smallest isochronous alt setting that fits (3072 B per microframe), queues 12 iso transfers (as large
  as the kernel will allocate: 96 KB failed on the phone, 48 KB works), reassembles frames from the UVC payload headers
  (FID / EOF / error bits) and sets exposure and "focus auto" (= trigger mode) with class control requests. It takes the
  cameras from the kernel driver only while streaming and gives them back after. Android's app sandbox has a seccomp
  filter (it killed the first version over `accept`; the engine now uses `accept4` and turns any other blocked call into
  an error instead of a crash). Cost: about 2x the CPU of the kernel driver while the cameras run.
- **UI, phone:** a native Android app (Java screens, point cloud on the GPU with OpenGL ES 2, drawn only when something
  changes). The engine stays a separate process (root where available: kernel camera driver and USB sleep; otherwise the
  app's own child), started once when the app opens and kept while it's open, so moving between screens is instant.
  They talk over one long-lived local TCP connection on port 8766 with framed binary answers (no HTTP, no browser).
  Only the calibration screen is a page, shown inside the app.
- **UI, laptop:** the engine's small web page on port 8765 (status, live voxels, previews, controls, past scans,
  calibration), localhost only unless `--lan`, so an iPad or another computer can watch.
- Phones mix slow power-saving cores with fast ones, and the same image takes 6× longer on a slow core. The two busy
  threads are pinned to the fast cores, the background cleanup to fast cores other than the top one, everything else
  is left to Android.
- At 2-7 ms of a 20 ms frame budget, the cores mostly idle at low clock, which is also the efficient way to run.
- **Battery:** the rig (2 cameras streaming, rings flashing, hub) costs ~450 mA when awake. So it only runs while the
  scan page is open or a scan is going: 20 s after the page stops asking for updates, the program stops the Nano,
  closes the camera streams and lets every rig USB device and the hub autosuspend. Waking takes ~2.5 s. The ready
  screen runs at 10 Hz, scans at 50. The wake lock is held only while scanning. The page polls slower when idle, stops
  when hidden, and the 3D view redraws only when something changed.

## How the design was chosen (the simulator)

Before buying parts, a simulator (`scansim/`, `./sim`) ray-traced what the two cameras would see during a hand-held
sweep over a 3D model, ran the reconstruction on those frames and scored it against the true shape. It's how these
were picked: global-shutter mono cameras, 3.6 mm lenses, ~140 mm baseline toed in to ~380 mm, two lasers in an X,
MJPEG at q90 being as good as raw, red LED rings and 6 mm dots. Its documentation and the full development log are in
[DEV-NOTES.md](DEV-NOTES.md).

## Fast and detail lasers

Detail along a sweep is set by how far apart the laser lines land (2.7 mm median in a normal hand-held pass), so the
scanner switches between two ways of using the lasers:

- **Fast:** both lasers in every laser frame: two lines per frame, big areas covered twice as fast. Each point is
  kept if it lies on either laser plane; one paired with the wrong line between the cameras (near the crossing) lies
  on neither and goes.
- **Detail:** one laser per frame (no mix-ups) and the speed gauge asks for ~35 mm/s, so lines land ~1 mm apart:
  holes, edges, small features.
- **Auto (default):** fast while painting new surface, detail once the lines keep landing where many lines already
  were (you went back to an area to get it right). At least 1.5 s per mode, with hysteresis. The Lasers button on
  the scan screen picks Auto / Fast / Detail.
- **LED, laser, laser:** with firmware that has `i2`, 2 of every 3 frames are laser frames while tracking is steady
  (33% more lines); after any wobble it drops back to LED, laser until tracking has held for 2 s. The engine asks the
  Nano (`?` must answer "patterns i2") before using it; older firmware keeps working with LED, laser.

## Cleaning and meshing

- **Streak filter (live):** where a laser line runs almost along camera A's line of sight (a surface seen edge-on), its
  points smear out into hairs. Each point's line direction comes from its neighbours in the rows above and below; points
  whose line is within 25° of the view ray are dropped, and so are lone specks.
- **Line refinement (after the scan):** every laser line gets a small rigid nudge (at most a few tenths of a mm /
  degree, held near its tracked pose) so it lies on the surface described by the *other* passes: lines from within
  ~2 s of it are left out of that reference, since they share its pose error. Rigid per line, so a line's own shape
  (a fender flare, a hinge) moves as one piece and is never flattened. It removes part of the doubled layers and
  ridges: on the bracket scan the steel plate went from 0.61 to 0.56 mm rms. About 3 s on the phone (spread over the cores, ~150 points per line, 2 rounds). There is no
  point snapping onto detected shapes: it flattens real details (flares, hinges) that stand less proud than the noise.
- **Frames must agree (after the scan):** sweeps overlap, so real surface gets hit by many frames. After the final
  cleanup, a point is kept only if at least 3 different frames hit its 2 mm cell. That removes the ghost lines from a
  moment the pose was off, and background swept past once.
- **Mesh:** each scan saves `cloud_frames.bin` (every laser frame with the scanner's pose). The mesher averages points
  into 0.75 mm cells, keeping the direction to the camera. It fits a normal to each from its neighbours and flips it to
  face the camera (the scanner knows this, generic tools have to guess). Then it blends the signed distance to those
  tangent planes per voxel and extracts the surface (surface nets), keeping only places backed by enough data. Gaps
  between laser lines fill in, a doubled layer from drift averages into one, and where there's no data the surface
  ends rather than inventing a blob. A Replay writes the file for older scans.
  Then every vertex is moved onto a small curved patch (quadratic, 6 mm across) fitted to its surroundings: the 2-4 mm
  ripple from pose error and noise goes (plate ripple 0.144 -> 0.105 mm on the bracket), curves bigger than the patch
  (an 18 mm rod) stay round, and neighbours on another level are left out, so steps stay sharp. Pockmarks up to ~5 mm
  get closed; bigger openings (real holes, sides that were never seen) stay open. ~8 s on the phone.
