# A handheld 3D laser scanner that runs on a phone or a laptop

Two little camera boards, two red laser lines and a $5 Arduino. Plug it into an **Android phone** (root optional) for a fully
handheld scanner, or into a **Linux laptop**, wave it over an object, and a 3D point cloud builds up on the screen
while you scan. Same program either way. No cloud service, no subscription.

<p align="center">
  <img src="docs/images/scanning-the-car.jpg" width="420" alt="The rig (held together with tape) scanning a LEGO Porsche on the floor, red LED rings lit">
  &nbsp;
  <img src="docs/images/phone-live-scan.jpg" width="230" alt="The phone app showing the live point cloud of the car, tracking OK, distance and speed gauges green">
</p>

<p align="center">
  <img src="docs/images/car-point-cloud.png" width="760" alt="Point cloud of the car from two angles, coloured by depth and height">
  <br><sub>A LEGO Porsche, scanned by hand. Colours are depth / height. The small white circles are the sticker dots the scanner uses to know where it is.</sub>
</p>

---

## Contents

- [What is this?](#what-is-this)
- [How well does it work?](#how-well-does-it-work)
- [Phone or laptop?](#phone-or-laptop)
- [How it works, in five steps](#how-it-works-in-five-steps)
- [Parts list](#parts-list)
- [Building one](#building-one)
- [Using it](#using-it)
- [When something goes wrong](#when-something-goes-wrong)
- [What's in this repo](#whats-in-this-repo)
- [Windows and Mac (work in progress)](#windows-and-mac-work-in-progress)
- [The simulator: built before the hardware](#the-simulator-built-before-the-hardware)
- [Shape detection: from points to planes and pipes](#shape-detection-from-points-to-planes-and-pipes)
- [Known limits and what's next](#known-limits-and-whats-next)

<p align="center"><img src="docs/images/meme.jpg" width="340" alt="Meme: 'White people don't say Hobby anymore, they say: I'm autistic and this is my special interest hyper fixation'"><br><sub>Why does this exist?</sub></p>

---

## What is this?

A 3D scanner measures the shape of a real object and gives you a cloud of points (and from that, a 3D model you can
print, measure or design around). Good handheld ones cost thousands. This is a DIY one built from cheap parts, where
the "computer" is an ordinary Android phone or a laptop.

It works the same way the expensive laser scanners do:

- **Two cameras** look at the object from slightly different angles, like your two eyes. Anything both cameras see,
  the scanner can work out how far away it is.
- **Red laser lines** draw sharp stripes across the object. Those stripes are what gets measured: thousands of points
  per frame, wherever the lines land.
- **Sticker dots** on or around the object let the scanner track where it is while you move it, so every frame's
  points land in the right place in one shared 3D model.
- **A phone or a laptop** runs all of it, live, 50 frames per second, and shows the model growing while you scan.

> **Heads-up:** you'll need a soldering iron, a way to flash the Arduino (the Arduino IDE on any computer), and once, a
> computer with adb to install the app. Calibration happens in the app. After that, scanning is phone-only (or laptop).

## Phone or laptop?

The scanner program is one C++ program. It runs on an Android phone (as an app) or on a Linux laptop (open its page
in a browser). The rig, the calibration and the scans are the same; pick whichever suits the job.

| | 📱 **Phone mode** | 💻 **Laptop mode** |
|---|---|---|
| **You need** | Android phone (arm64, USB-C, Android 10+), USB-C hub. **Root optional** | Any Linux laptop/PC with USB |
| **Feels like** | A real handheld scanner: rig + phone, no cables to a desk | Rig on a cable, screen on the desk (or on a tablet over Wi-Fi) |
| **Start it** | Tap **3D Scanner** in the app drawer | `native/laptop.sh`, then open http://localhost:8765 |
| **Speed** | 50 fps live, ~2-7 ms per frame | 50 fps live, ~2 ms per frame |
| **Best for** | Scanning things where they are (car, engine bay, furniture) | Bench work, development, re-processing, experimenting |
| **Extra** | Battery-aware: the rig sleeps when you're not looking at it | Also has the original Python tools (`tools/dottrack.py`) with more knobs and live debugging |

Both save the same files (point cloud + every raw camera image), so a scan from the phone can be re-processed on the
laptop later.

## How well does it work?

Honest numbers from real hand-held scans so far:

| | |
|---|---|
| **Surface noise** | about **0.16 mm** along a laser line, **0.3 mm** over a whole flat face (after focusing the lasers with Laser check) |
| **Frames tracked** | 82-93% of the time (the rest is when too few dots were in view) |
| **Speed** | 50 frames/s live; each frame done in ~2-7 ms (phone) or ~2 ms (laptop) of its 20 ms budget |
| **Saving a scan** | about 3 s after you press Stop |
| **Cost** | roughly **$150** in parts, not counting the phone |

It already gets real shapes (car body, seats, wheels; brackets with their bolt holes). It is not yet a calibrated
metrology tool: the printed frame flexes a little, which is the biggest error source right now (see
[Known limits](#known-limits-and-whats-next)).

<p align="center"><img src="docs/images/bracket-mesh.jpg" width="760" alt="Mesh of a welded steel bracket exported from the app: two plates joined by round rods, bolt holes and weld beads visible"><br>
<sub>A welded steel bracket, scanned hand-held with the phone after focusing the lasers, exported as a mesh straight from the app
(the ragged sheet around it is the table).</sub></p>

<p align="center">
  <img src="docs/images/phone-past-scans.jpg" width="220" alt="Past scans list in the app">
  &nbsp;
  <img src="docs/images/phone-3d-viewer.jpg" width="220" alt="A scanned bracket in the app's 3D viewer, coloured by height">
  <br><sub>Saved scans on the phone, and one opened in the built-in 3D viewer (drag to turn, pinch to zoom).</sub>
</p>

## How it works, in five steps

<p align="center"><img src="docs/images/what-the-cameras-see.jpg" width="760" alt="Left and right camera images of the car side by side: the two laser lines cross in an X over the hood, black-ringed dots on the body"><br>
<sub>What the two cameras see (early test, longer exposure so you can see the car): the laser X and the black-ringed dots. While scanning, the exposure is so short that only the lasers and the lit dots show.</sub></p>

1. **The Arduino is the conductor.** 50 times a second it sends a pulse to both cameras so they take their picture at
   *exactly* the same instant, and it switches the lights: one frame the LED rings flash (to light up the sticker
   dots), the next frame one laser flashes (to draw a line), then the rings again, then the other laser.
2. **The phone finds the dots** in the ring-lit frames. Dots seen by both cameras get a 3D position; comparing them to
   the dots it has already mapped tells the phone exactly where the scanner is and which way it's pointing.
3. **The phone finds the laser line** in the laser frames, in both camera images, row by row. Where the same spot of
   the line shows up in each image gives its distance. That's up to a few thousand 3D points per frame.
4. **Each laser frame is placed in the model** using the scanner position from the dot frames just before and after it.
5. **Every few seconds it tidies up.** Small tracking errors add up, so in the background it re-solves all positions
   and dots together so everything agrees ("bundle adjustment"). When you press Stop it does one final, thorough pass
   and saves the cloud.

<details>
<summary><b>The technical version</b></summary>

- **Sync:** ATmega328 Timer1 drives FSIN on both U20CAM boards (OV9281, global shutter) at 50 Hz; the cameras must be in
  their 120 fps MJPEG mode to accept every pulse (triggered mode tops out at ~52 Hz). Exposure 0.9 ms. Lasers and the
  LED rings are low-side MOSFET switched and gated by the same timer, so light is only on during the exposure.
  Interleave: even pulses = rings only, odd = lasers only, A/B alternating.
- **Image step:** libjpeg-turbo decodes the Y channel only. Dots = bright blobs passing size, fill, aspect, peak and
  a dark-ring test (retro dots with a black ring), sub-pixel centroid. Laser = precomputed rectification maps applied
  only to row blocks with light in them, 5-tap blur, local maxima, 5-px centroid.
- **Stereo:** rectified rows, unique row matches within 2.5 px, disparity limits for 200-900 mm. Camera B's slight
  rocking on the printed frame is tracked as a per-frame tilt estimate and corrected.
- **Pose:** Levenberg-Marquardt, Huber loss, 2D reprojection of the dot map into both cameras (dots seen by only one
  camera still count). Relocalisation after a loss: 3D constellation search over dot triples, accepted only with a
  tight 2D fit over at least 4 dots.
- **Drift cleanup:** bundle adjustment over keyframes (poses + dots), Schur complement down to a dense 3·dots system,
  each pose softly held to where tracking had it (5 mm prior), duplicate dots merged. Runs on its own thread while
  scanning; the final pass uses all frames on 4 cores.
- **Laser placement:** laser frames get poses interpolated (SE(3)) between the neighbouring dot frames. The two laser
  planes are fitted once by RANSAC; points more than 1 mm off their plane are dropped (kills reflections).
- **One program, two platforms:** a static C++ binary (built with zig for aarch64-musl or x86_64-musl). No Android camera
  API: V4L2 directly; the Arduino through the kernel's serial driver on a laptop, or a tiny user-space CH340 driver over
  usbfs on the phone (Android kernels usually lack the driver). Busy threads pinned to the fast CPU cores. The UI is the
  native app on the phone (screens + OpenGL ES 3D view, talking to the engine over one local connection), the engine's
  own small web page on a laptop (so a tablet or iPad can watch too).

Full write-up with all the reasoning and numbers: [docs/HOW-IT-WORKS.md](docs/HOW-IT-WORKS.md).
</details>

## Parts list

Prices are what I paid (USD, late 2026) and will drift. Any listing with the same specs is fine.

<img align="right" src="docs/images/amazon-order.jpg" width="200" alt="My Amazon order: two camera boards, a pack of red LEDs, the lenses, the laser modules and a sheet of retro-reflective dots">

| Part | Qty | ~Price | What it does | Notes |
|---|---|---|---|---|
| **innomaker U20CAM-9281M** camera board | 2 | $36 each | The two "eyes" | 1 MP mono **global shutter** (OV9281), USB 2.0, has an external trigger (FSIN) input. Global shutter + trigger is the important bit. |
| **3.6 mm M12 lens** (e.g. PATIKIL 2-pack) | 1 pack | $13 | Sharper lenses than the stock ones | ~50° view after calibration. Focus at ~40 cm, then glue the thread. |
| **Red line laser module**, 650 nm, ≤ 5 mW | 2 | ~$10 | Draws the measuring lines | Must be *line* lasers (my first order turned out to be dot lasers). |
| **Red LEDs** (5 mm, ~2.5 V) for **home-made LED rings** | ~12 | ~$5 a pack | Light up the sticker dots | I made the rings myself: a circle of red LEDs wired in parallel around each lens (one ring = 2.5 V), and the **two rings in series** so together they run straight off 5 V. The light must come from right next to the lens or the dots won't glow. |
| **Retro-reflective dots**, 6 mm, black ring | 1 sheet | ~$10 | Position tracking | Stick them on and around the object, 2-5 cm apart. |
| **Arduino Nano** (clone, CH340) | 1 | ~$6 | Camera sync + light switching | Clones often have the "old bootloader", see [build notes](docs/BUILD.md#3-flash-the-arduino). |
| **Logic-level N-MOSFET** (2N7000, or AO3400 / IRLZ44N) + 100 Ω and 10 kΩ resistors | 3 | ~$5 | Switch the lasers and LEDs | The Nano pins can't power lasers directly (20 mA max). |
| **USB-C hub / OTG adapter** with 3 USB-A ports **and USB-C power-in (PD)** | 1 | ~$20 | Plugs everything into the phone | Phone mode only (a laptop has the ports). Mine is a "USB-C Digital AV adapter" with a USB 2.0 hub inside. Both cameras at full speed through one USB 2.0 hub works. |
| **The brain**: Android phone *or* Linux laptop | 1 | (yours) | Runs the scanner | Phone: tested on a **Nothing Phone 2** (Android 15), arm64, works with or without root. Laptop: any Linux with USB 2.0+ (I use Linux Mint). |
| **Frame** | 1 | filament | Holds it all | Mine is 3D printed: [`hardware/camera-holder.step`](hardware/camera-holder.step) (Fusion export) and a ready-to-print [`.stl`](hardware/camera-holder.stl). Cameras 135 mm apart, lasers in the middle. **A metal bar is stiffer**, see below. |
| Wire, perfboard, heat-shrink, a USB cable to cut up for 5 V | | ~$5 | | |
| **Tape** | lots | | Structural | See photo. |
| *Recommended:* USB-C PD power bank (20 W+, 10 000 mAh) | 1 | ~$25 | One battery for everything | Plugs into the hub's power-in; powers the rig and charges the phone. |

<p align="center"><img src="docs/images/camera-holder.png" width="700" alt="The printed camera holder: a pad with four screw holes for each camera at both ends, a twin laser mount in the middle, X-braced frame behind"><br><sub>The printed holder: camera pads at both ends, the twin laser mount in the middle.</sub></p>

<p align="center">
  <img src="docs/images/camera-board.jpg" width="230" alt="innomaker U20CAM-9281M camera board, FSIN and STROBE pads at the top">
  <img src="docs/images/lens.jpg" width="250" alt="3.6 mm M12 lenses">
</p>

## Building one

The whole process, with pictures and wiring, is in **[docs/BUILD.md](docs/BUILD.md)**. In short:

<p align="center"><img src="docs/images/hardware-test.gif" width="640" alt="The rig on the desk flashing each laser and the LED rings in turn during the hardware test"><br>
<sub>The early rig running the hardware test: the Arduino flashes each laser and the LED rings one at a time while the cameras check they can see each one.</sub></p>


1. **Frame:** mount both cameras 135 mm apart, toed in slightly; lasers between them, crossing; an LED ring around each lens.
2. **Wiring:** Nano D9/D10 → camera triggers, A0/A2 → laser MOSFETs, A4 → LED MOSFET. One shared ground for everything.
3. **Flash the Arduino** with [`firmware/trigger_nano`](firmware/trigger_nano/trigger_nano.ino).
4. **Focus and test** on a PC: `tools/realscan.py --focus`, then `--hwtest` (every laser and ring OK/FAIL per camera).
5. **Calibrate** in the app (or on the scan page in laptop mode): show the [board](docs/calibration-board.png) on any
   screen or print it, type in its measured width, and move the rig around it for a couple of minutes. No PC needed.
   (The PC tool `tools/stereocal.py` still works too.)
6. **Focus the lasers** with **Laser check** in the app: rig square to a light wall at 40 cm, turn each laser's focus
   until the width bottoms out. On the test bracket this one step took the noise along a laser line from 0.23 to 0.16 mm and made the round
   rods about 2.5x rounder.
7. **Phone mode:** download the app (below) and install it; "3D Scanner" appears in the app drawer. No root needed.
   **Laptop mode:** `native/laptop.sh` and open http://localhost:8765.

### Download the phone app

**[Latest release → 3d-scanner-x.y.apk](https://github.com/p96xl/diy-handheld-laser-scanner/releases/latest)**
(Android 10 or newer, 64-bit ARM: practically every phone from the last five years).

1. Download the `.apk` on the phone and open it. Android asks to allow installs from your browser or file app the
   first time: allow it for that app.
2. Open **3D Scanner**, plug the rig in through the hub, and allow camera access and the USB devices (tick "always").
3. **Calibrate** once (menu → Calibrate), then **Laser check**, then scan.

The same release has **`trigger_nano.hex`**, the Nano firmware, if you'd rather flash it than build it
(`avrdude -p m328p -c arduino -P /dev/ttyUSB0 -b 57600 -U flash:w:trigger_nano.hex` on a PC; a rooted phone can use
`native/nanoflash.cpp`). Building it yourself from source works too: `native/phone/install.sh` (it also installs the
slightly more efficient rooted engine when the phone has root).

<details>
<summary><b>Wiring at a glance</b></summary>

```
Arduino Nano                     camera A        camera B
  D9  ───────────────────────── FSIN+
  D10 ─────────────────────────────────────────  FSIN+
  GND ───────────────────────── FSIN-  ────────  FSIN-
  A0  ──[100Ω]── gate  MOSFET ── laser A (-)
  A2  ──[100Ω]── gate  MOSFET ── laser B (-)
  A4  ──[100Ω]── gate  MOSFET ── LED rings (-)
        (10 kΩ gate → GND on each MOSFET, sources to GND)

  +5 V (separate USB lead, NOT the Nano's 5V pin) ── laser A (+), laser B (+), LED rings (+)
  GND of that 5 V ── Nano GND  (must be shared, or the MOSFETs never switch)
  Nano USB, camera A USB, camera B USB ── USB hub ── phone
```
</details>

## Using it

The scan page is the same on both:

1. Stick dots on and around the object.
2. **Phone:** open **3D Scanner**, tap **Scan**. First time: allow camera access and the USB devices (tick "always"), or
   root when Magisk asks on a rooted phone.
   **Laptop:** run `native/laptop.sh`, open http://localhost:8765.
3. Tap **Start scan** and sweep slowly, about 40 cm away. The **Distance** and **Sweep speed** bars tell you if you're
   too close, too far or too fast; keep them green. If **Tracking** says LOST, move back over dots it has seen.
4. Tap **Stop + save**. Then in **Past scans**, for every scan:
   - **View**: the point cloud in 3D (drag to turn, pinch to zoom).
   - **Replay**: runs the scan's recorded camera frames through the scanner again, live on the scan page, exactly as
     if you were scanning. Great for seeing where tracking got lost, or re-running an old scan after a software update.
   - **Export**: tick what you want: the **point cloud** (.ply), a **mesh** (.ply: a surface built
     with the scanner's own position for every laser line; scans made before this version get it after one Replay), and/or the **scan images** (every camera frame, to re-process on a PC). It lands in the phone's
     **Download** folder (laptop: `runs/scans/exports/`).
   - **Delete**: removes the scan and its images (each scan keeps them: 0.5-1 GB).

Scans live in the phone's `Scans` folder, or `runs/scans/` on the laptop (`cloud_live.ply` = the point cloud, opens
in MeshLab, CloudCompare, Blender...). The raw images are kept too, so a scan can be re-processed later on a PC with better settings:
`tools/dottrack.py --from <scan>/raw`.

**Laser safety:** these are ≤ 5 mW class 3R red lasers. Don't look into them or point them at anyone's eyes. They
only switch on after you press Start (or "Test lasers" on the Cameras screen).

## When something goes wrong

Most problems have come up already. **[docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md)** has the full list; the
common ones:

| You see | Usually means |
|---|---|
| Tracking LOST all the time, 0% tracked | Cameras plugged into the swapped USB ports: Cameras → **Swap A / B** |
| Lasers never light up | They only fire after Start; or the laser 5 V and the Nano don't share a ground |
| Arduino resets / lights flicker when lasers turn on | Lasers powered through the Nano: give them their own 5 V |
| Camera picture far too bright | An old build: update (camera settings now get re-sent after a replug) |
| "Could not start" in the app | The message says why: usually a USB / camera permission (tap Allow), no calibration copied yet (re-run `install.sh`), or on a rooted phone Magisk → Superuser |
| Phone battery drains while idle | The rig stays powered while plugged in: unplug it, or power the hub from a power bank |
| Laptop: "No USB cameras found" / "No Nano" | Permissions: `sudo usermod -aG video,dialout $USER`, log out and in |

## What's in this repo

| Folder | What |
|---|---|
| [`native/`](native/) | **The scanner** (phone and laptop): C++ program (`scanner.cpp`, `track.hpp`, `img.hpp`, `rig.hpp`), web pages (`www/`), `laptop.sh`, the Android app + installer (`phone/`), `build.sh` (Linux / Android / Windows / Mac), `package.sh` (Windows / Mac kits). Hardware per system: `rig_linux.hpp`, `rig_win.hpp`, `rig_mac.hpp` |
| [`firmware/trigger_nano/`](firmware/trigger_nano/) | Arduino sketch: camera sync, laser and LED switching, serial commands |
| [`tools/`](tools/) | PC tools: `realscan.py` (live view, focus, hardware test, recording), `stereocal.py` (calibration), `dottrack.py` (the original Python tracker, re-process recordings), `rigtest.py` (frame stiffness test) |
| [`scansim/`](scansim/), `sim`, [`tests/`](tests/), [`config/`](config/) | A full simulator of the scanner (renders what the cameras would see, reconstructs, scores against the true shape). Used to choose the cameras, lenses, laser layout and frame rate before buying anything. |
| [`docs/`](docs/) | Build guide, troubleshooting, how it works, and the raw development notes |

## Windows and Mac (work in progress)

> 🚧 **Windows and macOS builds exist but haven't been tested on real hardware yet.** Linux and Android are the tested
> ones. Phone mode works whatever computer you have, except that the one-time setup (calibration, installing the app)
> currently needs Linux.

| Part | Linux / Android | Windows | macOS |
|---|---|---|---|
| Tracking, cleanup, laser maths, image step | ✅ tested | ✅ builds | ✅ builds |
| Cameras | ✅ V4L2 | 🧪 Media Foundation, written, **untested** | ❌ not yet (needs raw UVC control requests) |
| Arduino (Nano) | ✅ | 🧪 COM port, written, **untested** | 🧪 serial port, written, **untested** |
| Scan page, Past scans | ✅ | 🧪 builds | 🧪 builds |
| Calibration in the app | ✅ | ❌ not in this build yet | ❌ |
| PC tools (Python) | ✅ | ❌ use Linux-only `v4l2-ctl` | ❌ same |

**Trying it on Windows:** build the kit on Linux with `native/package.sh win` (it bundles the program, the pages and your
calibration), copy the zip over, unzip, plug in the rig and double-click **1-check-hardware.bat**. That's a 5-second
check (`scanner --probe`) that ends with a one-line verdict: both cameras found, Nano answering, and whether the cameras
actually follow the Nano's trigger. If it says OK, **2-start-scanner.bat** opens the scan page in the browser.
If you try it, please open an issue with what the check printed.

**On a Mac** the same kit (`native/package.sh mac`) finds the Nano, but not the cameras yet.

**If you're on Windows or a Mac and just want it to work:** boot Linux from a USB stick (Ubuntu or Linux Mint "live
USB", nothing gets installed) and use laptop mode. Flashing the Arduino works from the normal Arduino IDE anywhere.

<details>
<summary><b>The technical version: what could still go wrong on Windows</b></summary>

- The cameras need three non-standard things: **MJPEG 1280×800 at 120 fps passed through undecoded** (source reader with
  converters disabled + the native MJPG type), **manual exposure ~0.9 ms** and **trigger mode**, which these boards hide
  behind the UVC "focus, auto" control. Windows counts exposure in powers of two seconds, so it uses 2⁻¹⁰ s = 0.98 ms
  (fine: the lasers only light the first ~0.95 ms of it). The real unknown is trigger mode: if Windows' UVC driver
  doesn't offer a focus control for these boards, it can't be switched from a normal program. The hardware check
  reports exactly that.
- Camera A vs B: both boards report the same serial number, so they're told apart by USB port location (from the
  device tree), and only USB `0c45:636d` cameras are used, so a laptop's own webcam is never picked.
- macOS: AVFoundation doesn't expose UVC controls for external cameras, so exposure and trigger mode will need IOKit
  USB control requests to the camera's control interface (what camera-settings apps do).
- All builds come from one Linux machine: `native/build.sh arm|x86|win|mac` (zig cross-compiles to all four).
</details>

## The simulator: built before the hardware

Before buying a single part, I wanted to know whether this could work at all, and which parts to buy. Nothing
off-the-shelf simulates a hand-held two-camera laser scanner, so we built one: **`scansim/`**, run with `./sim`.

**What it does, in plain terms:** you give it a 3D model (any STL) and a scanner design. It "films" a virtual
hand-held scan of that model: what both cameras would see, frame by frame, including the laser lines, the glowing
dots, motion blur, a shaky hand, sensor noise and JPEG compression. Then it runs the scanning software on those
pictures and compares the result against the original model, so you get a real error number in millimetres.

<p align="center">
  <img src="docs/images/sim-camera-view.jpg" width="760" alt="Simulated view of both cameras: dark image with glowing dots and a faint laser X on an engine model"><br>
  <sub>What the simulator renders: both cameras' view of a (virtual) engine, the X of the two lasers and the lit dots.</sub>
</p>

<p align="center">
  <img src="docs/images/sim-engine-live.jpg" width="300" alt="The live viewer on a phone showing a simulated engine being scanned, tracking 100%">
  <br><sub>A simulated scan of a full-size engine + gearbox (2 m long) streaming into the live viewer on
  a phone, the same viewer the real scanner uses now.</sub>
</p>

It's how the design was chosen: global-shutter mono cameras over colour ones, 3.6 mm lenses, ~140 mm between the
cameras angled to meet at ~38 cm, two lasers crossing in an X, red LED rings with retro dots, and the finding that
120 fps MJPEG at high quality is as accurate as uncompressed video (which the cameras can only send at 10 fps).

<details>
<summary><b>The technical version</b></summary>

- **Rendering:** GPU (OpenGL 4.3 through headless EGL, moderngl), with the CPU ray tracer (Open3D) kept as the
  reference: `tests/test_gpu.py` checks the two agree. 270 frames: 22 s on the GPU vs 405 s on the CPU.
- **Modelled:** pinhole + OpenCV distortion, Gaussian laser profile that widens out of focus, brightness from range,
  incidence and albedo, shadows, real disc geometry for the dots with retro-reflection only to the camera whose ring lit
  them, hand tremor (~10 Hz) and wander, motion blur over the exposure, shot/read noise, ADC bits, saturation, camera
  sync offset, and deliberate calibration error (`pipeline.calib_error.*`) to see what a bad calibration costs.
  Not modelled: speckle, shiny or translucent surfaces, USB drop-outs.
- **Scoring:** `./sim compare` fits the scan to the STL (rigid + affine) and reports shape error, scale and skew;
  `./sim sweep rig.baseline_mm=100,140,200` compares designs side by side; `./sim merge` stitches scans of the same part
  turned over.
- **Results:** the full-size engine above: 98.4% of frames tracked, 0.13 mm mean error (p95 0.42 mm). Best small-part
  result: a mini rig with a thinner (0.15 mm) laser, 6 scans merged: 0.054 mm mean error vs the STL.
- **Not the real rig (yet):** the sim's numbers are for an ideal, rigid rig. The real one is currently limited by its
  printed frame flexing, which the sim showed is the thing to fix.

All commands and experiments: [docs/DEV-NOTES.md](docs/DEV-NOTES.md#quick-start).
</details>

## Shape detection: from points to planes and pipes

A point cloud is just dots. For anything mechanical you usually want the actual shapes: *this is a flat face, this is
a pipe of 22 mm diameter, this hole is 8 mm*. So the project also finds those automatically.

<p align="center">
  <img src="docs/images/sim-shapes-planes-cylinders.jpg" width="440" alt="Simulated engine scan: flat faces in blue, cylinders in orange">
  <img src="docs/images/sim-shapes-pipes.jpg" width="440" alt="Same engine: each joined pipe run in its own colour">
  <br><sub>Found on the simulated engine scan. Left: every flat face (blue) and cylinder (orange). Right: cylinders joined
  into whole pipe runs, one colour per pipe.</sub>
</p>

<p align="center">
  <img src="docs/images/car-shapes.jpg" width="760" alt="Real car scan with detected flat faces in different colours">
  <br><sub>The same on a real scan of the LEGO car: side panel, hood, seats and floor come out as faces.</sub>
</p>

**What it gets you:** a measured flat face is far more precise than any single point on it, because thousands of
points average out. On the simulated tank, one face came out within 0.012 mm of the true model while single points
were ~0.1 mm noisy. Snapping the points onto the shapes they belong to cleans a scan up a lot. On the engine, the
"exact surfaces" step rebuilt 1 209 faces and cylinders, 0.03 mm mean error where it covered the part, and it can export them for
FreeCAD as real CAD geometry.

**Honest status on real scans:** it works for big flat faces today. The real scans are still too noisy (~0.8 mm
surface noise at the time) for small features like LEGO studs, and snapping too eagerly flattened curved parts like
the car's fenders. Both get better with the stiffer frame.

<details>
<summary><b>The technical version</b></summary>

- **Hot detection, per frame** (`scansim/shapes.py`): each laser line is split at gaps and jumps; runs that fit a circle
  much better than a line become arcs, the rest straight pieces ("straight" judged against that line's own noise).
  Two straight pieces from the two lasers of the X that are coplanar = a plane from a single frame. After tracking,
  candidates merge across frames (3° / 0.6 mm) and refit; arcs are grouped by radius and their centres clustered
  onto an axis. Each shape gets a score from flatness vs noise, frame count, size and viewing spread.
- **Whole-cloud fitting** (`scansim/prims.py`, `./sim prims`, `tools/realshapes.py` for real scans): CGAL efficient
  RANSAC for planes and cylinders, cylinders chained into pipes, FreeCAD macro export.
- **Exact surfaces** (`scansim/autosurf.py`, `./sim autosurf`): coarse shapes refitted on full-resolution inliers,
  multi-scale flatness seeds + region growing, sharp edges where faces meet, and cells are only filled where the scan
  agrees (so ribs, bosses and lettering stay as mesh instead of being flattened).
- **As tracking anchors** (`scansim/refine.py`): confirmed shapes are used next to the dots in a second pass to
  re-solve each frame's pose.
</details>

## Known limits and what's next

- **The printed frame flexes.** Bumping it moves one camera relative to the other by ~0.2°, which is ~4 mm of depth
  error at 40 cm. The software tracks part of this, but a stiff metal bar is the real fix and is next.
- **With or without root.** The app works on any phone. Without root it asks Android for the cameras and the Arduino
  (tick "always" and it never asks again), then the scanning engine streams the cameras itself (its own UVC driver over
  isochronous USB) instead of the kernel doing it. Tested on the Nothing Phone 2 with the real rig. The cost: about
  twice the CPU while the cameras run (~28% of one core vs ~14% at the ready screen), and the rig's USB devices can't be
  put to sleep, so unplug the rig when you're done. With root the app uses the kernel's camera driver and USB sleep.
  The **Mode** button on the app's start screen picks automatically, or forces either.
- **Laptop mode with the C++ program is new.** It's the same code as the phone and it's tested on recordings, but live
  scanning from the laptop so far was done with the Python version (`tools/dottrack.py`). Windows/macOS: work in
  progress, see [above](#windows-and-mac-work-in-progress).
- **Needs dots.** Fewer than ~4 dots in view of both cameras and tracking is lost.
- Next: metal frame, one power bank for everything, mesh/STL export on the phone.

---

<sub>Built with a lot of help from Claude (Anthropic), which wrote most of the code while I built, broke and tested the
hardware. Uses [three.js](https://threejs.org) (MIT) for the 3D views and [libjpeg-turbo](https://libjpeg-turbo.org).</sub>

**License:** [MIT](LICENSE). Build it, change it, sell it, just keep the license notice. Product photos in
`docs/images` belong to their makers; the meme belongs to the internet.
