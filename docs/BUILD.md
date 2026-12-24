# Building the scanner

This goes in the order you'd actually do it. Each step says what you're doing and why, then the exact commands.
If something doesn't behave, [TROUBLESHOOTING.md](TROUBLESHOOTING.md) probably has it.

**You'll need:** the [parts](../README.md#parts-list), a soldering iron, a 3D printer (or a metal bar and a drill),
a **Linux PC** for setup (Ubuntu/Mint tested), and any tablet or screen to show the calibration board.

- [1. Frame](#1-frame)
- [2. Wiring](#2-wiring)
- [3. Flash the Arduino](#3-flash-the-arduino)
- [4. PC software](#4-pc-software)
- [5. Focus the lenses](#5-focus-the-lenses)
- [6. Hardware test](#6-hardware-test)
- [7. Calibrate the cameras](#7-calibrate-the-cameras)
- [8a. Laptop mode](#8a-laptop-mode)
- [8b. Phone mode](#8b-phone-mode)
- [9. First scan](#9-first-scan)

---

## 1. Frame

The frame holds the two cameras at a fixed distance and angle. **Everything the scanner measures depends on that
geometry staying put**, so stiffness matters more than anything else here.

Layout (what mine uses, and what the simulator settled on):

```
        camera A                                   camera B
   ( LED ring )   laser A  ╲   ╱  laser B    ( LED ring )
        |◄──────────────── 135 mm ───────────────►|
         ╲  both turned slightly inward so their    ╱
          ╲   centres meet about 38 cm in front    ╱
```

- **Cameras** 135 mm apart (anything 100-150 mm works; you calibrate whatever you build), toed in so their views
  overlap most at ~40 cm, which is the scanning distance.
- **Lasers** between the cameras, rotated so their lines cross in an X on the object. Two different angles means every
  surface direction gets crossed by at least one line.
- **LED rings** right around each lens. The sticker dots reflect light straight back to where it came from, so the
  light has to come from next to the lens. (Camera B started with a single LED off to the side: its dots stayed dark.)
  Mine are home-made: red 5 mm LEDs (~2.5 V each) in a circle around each lens, wired in parallel, so one ring runs at
  2.5 V. The **two rings are wired in series**, which makes 5 V together, so they run straight off the 5 V supply
  through one MOSFET.
- **Arduino** on the back with short wires.

**Lessons from mine:**

- A printed frame flexes. Handling it rocked one camera by ~0.2° against the other, which is ~4 mm of depth error at
  40 cm. Use a **metal bar** (aluminium flat bar is fine), **all 4 screws** on each camera board, and **glue the lens
  threads** once focused (a turned lens = recalibrate). `tools/rigtest.py` measures how stiff your frame is without
  needing a calibration.
- Don't mount the phone on the camera bar: its weight and your taps bend the bar. Mount it on the handle.
- My printed holder is in [`hardware/`](../hardware/): `camera-holder.step` (edit it in any CAD program) and
  `camera-holder.stl` (print it). The camera board's own CAD model is on innomaker's site (U20CAM-9281M).

## 2. Wiring

**In plain terms:** the Arduino sends one wire to each camera saying "take a picture now", and switches three small
transistors (MOSFETs) that turn the two lasers and the LED rings on and off. The lasers and rings get their power from
their own 5 V supply, and the Arduino just opens and closes the switch.

| Nano pin | Goes to | Why |
|---|---|---|
| **D9** | camera A **FSIN+** | trigger for camera A |
| **D10** | camera B **FSIN+** | trigger for camera B (same signal, own pin: each camera's input takes ~19 mA) |
| **GND** | both cameras' **FSIN-** | |
| **A0** | gate of MOSFET 1 → laser A | |
| **A2** | gate of MOSFET 2 → laser B | |
| **A4** | gate of MOSFET 3 → both LED rings | |
| D2 *(optional)* | one camera's STROBE | not needed: lasers are timed from the trigger instead |

Each MOSFET (low-side switch):

```
 Nano pin ──[100 Ω]──┬── gate
                     └─[10 kΩ]── GND        (keeps it off while the Nano boots)
                 drain ── load (-)          load (+) ── +5 V
                source ── GND
```

**Power, the part that bit me twice:**

- **Don't run the lasers and rings from the Nano's 5 V pin.** It goes through a small diode on the Nano; with
  everything switched on, the Nano browns out and resets. Give the lights their own 5 V (I cut up a USB cable; a
  4th USB port on the hub or the power bank's second port works).
- **The lights' ground and the Nano's ground must be connected.** The MOSFET switches relative to the Nano's ground;
  if the 5 V supply's ground isn't tied to it, the lasers just never turn on. When everything runs from one power bank
  through the hub, they're connected automatically.

USB: both cameras and the Nano plug into the hub, the hub plugs into the phone (or the PC, for setup).

## 3. Flash the Arduino

The sketch is [`firmware/trigger_nano/trigger_nano.ino`](../firmware/trigger_nano/trigger_nano.ino). Its header
lists every serial command if you want to poke at it (`?` prints the status, `t` turns lasers + LEDs on for aiming).

**Arduino IDE:** open the sketch, Board *Arduino Nano*, Processor *ATmega328P (Old Bootloader)* (most clones; if
upload fails, try the other one), Upload.

**Command line** (what I used):

```bash
arduino-cli core install arduino:avr
arduino-cli compile -u -p /dev/ttyUSB0 -b arduino:avr:nano:cpu=atmega328old firmware/trigger_nano

No PC at hand? `native/nanoflash.cpp` flashes the Nano straight from a rooted phone (or any Linux box) over USB,
without avrdude: build the .hex with arduino-cli (`--output-dir fw`), then on the phone with the scanner stopped:

```sh
nanoflash usb trigger_nano.ino.hex          # 57600 = old bootloader (default); add 115200 for the new one
```

It writes, reads every page back to verify, and never touches the bootloader, so a failed run can be retried.
```

Linux needs permission for the serial port: `sudo usermod -aG dialout $USER` (log out and in once).

Check it: open the serial monitor at 115200 baud and send `?`. It should answer with the rate and modes.

## 4. PC software

```bash
git clone <this repo> && cd <repo>
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

The PC tools find the cameras by USB port (both boards report the same serial number, so the port is the only way to
tell them apart). Find yours with `ls -l /dev/v4l/by-path/` and pass them as `--cam-a` / `--cam-b`, or edit the
`BYPATH` port numbers at the top of `tools/stereocal.py` and `tools/realscan.py`. **Camera A is the left one** when
you hold the scanner the way it scans.

## 5. Focus the lenses

```bash
.venv/bin/python tools/realscan.py --focus
```

LEDs on, cameras free-running, with a sharpness bar per camera. Hold something with fine detail at ~40 cm, turn each
lens slowly to the peak, then lock it (a drop of glue on the thread). Any lens change after this means recalibrating.

## 6. Hardware test

```bash
.venv/bin/python tools/realscan.py --hwtest     # each laser and LED ring alone: OK / FAIL per camera
.venv/bin/python tools/realscan.py --check 5    # 5 s headless: fps per camera, sync between A and B, laser found
```

You want both cameras at 50 fps, OK for every channel, and the two cameras' frames arriving together. Point it at a
wall or the floor for `--check`.

## 7. Calibrate the cameras

Calibration measures exactly where the cameras are relative to each other and how their lenses bend the image.
Without it, nothing is measurable. **It's built into the app** (and the laptop scan page): no PC, no Linux needed.

1. Show the [calibration board](calibration-board.png) on another screen (laptop, TV, tablet: full screen, brightness
   up) or print it, and keep it flat.
2. Measure the **width of all 9 squares** with a ruler, in mm.
3. In the app: **Calibrate**, type the width, **Start**. Move the rig around the board (or the board in front of the
   rig): 30-60 cm away, tilted left / right / up / down, and into every corner of both pictures (the red areas). It
   captures by itself whenever both cameras see the board and you hold still for a moment.
4. After 15+ captures (up to 50), press **Calculate** (10-30 s). It shows the result, saves it, and uses it right away;
   the previous calibration is kept as `calib.txt.bak`.

**Good result:** error under ~0.6 px ("GOOD"). If it's much higher, it's almost always the frame moving between
captures (see [Frame](#1-frame)), not you.

The PC tool does the same thing with a board page served to a tablet: `.venv/bin/python tools/stereocal.py`, then
`native/phone/install.sh` copies its result to the phone (only if it's newer than the phone's own calibration). The
in-app calibrator uses the same board, the same steps and gives the same results (checked on the same captures:
focal lengths within 0.05 %, camera spacing within 0.07 mm).

## 8a. Laptop mode

The rig plugs straight into the laptop (the hub is optional: two cameras + the Nano = three USB ports).

```bash
sudo usermod -aG video,dialout $USER     # once, then log out and back in: cameras + Nano without sudo
native/laptop.sh                         # builds the first time, then runs
```

Open **http://localhost:8765** in a browser. That's the scan page (same as the phone app's). Scans are saved to
`runs/scans/`. `Ctrl+C` in the terminal quits (a running scan gets saved first).

- `native/laptop.sh --lan`: also serve the page to a phone or tablet on the same Wi-Fi (`http://<laptop ip>:8765`), so
  you can watch the scan build up on a tablet while the laptop sits on the bench.
- `native/laptop.sh demo runs/real/<scan>/raw`: play back a recorded scan, no hardware needed.

**The Python version** (`tools/dottrack.py`) is the original laptop scanner. It's slower (it processes a subset of
frames live and catches up when saving) but has more options and a live debug window; everything in `native/` was
ported from it and checked against it.

```bash
.venv/bin/python tools/dottrack.py --record --web   # live scan, 3D view on http://localhost:8765, raw frames saved
.venv/bin/python tools/dottrack.py --from runs/real/<scan>/raw   # re-process a recording (phone or laptop)
```

## 8b. Phone mode

**Root is optional.** Without root the app asks for access to the cameras and the Arduino the first time (tick
"always"), and runs the scanner engine itself. With root (Magisk) it uses the kernel's camera driver and USB sleep,
which is a bit easier on the battery. Rooting usually means unlocking the bootloader (which **wipes the phone**); see
[Magisk's guide](https://topjohnwu.github.io/Magisk/install.html) if you want it. Tested: Nothing Phone 2, Android 15,
both ways.

**Developer options:** Settings → About → tap *Build number* 7 times. Then in Developer options turn on *USB
debugging* (or *Wireless debugging* if the phone's only USB port will be busy with the hub, like mine).

**Install from the PC:**

```bash
adb pair <phone ip>:<pairing port>      # wireless debugging only, once: code is on the phone screen
native/phone/install.sh                  # builds if needed, copies program + calibration + pages, installs the app
```

It installs the app (which carries the scanner engine) and this rig's calibration; on a rooted phone also the rooted
engine. The first run downloads its compilers (zig, a JDK and the Android build tools, ~1 GB) into
`~/.local/share/scanner-build`. **Re-run `install.sh` every time you recalibrate**: it converts and copies
`config/calib/stereo_latest.yaml` to the phone.

The app is signed with a key that's created on the first build at `~/.local/share/scanner-build/app.keystore`.
**Keep that file**: Android only accepts updates signed with the same key.

What lands on the phone: the program, pages and calibration in `/data/local/scanner/`, scans in the phone's
`Scans` folder, and **3D Scanner** in the app drawer.

## 9. First scan

- Dots on and around the object, 2-5 cm apart, some on the surface it sits on. More is better than fewer.
- **Phone:** open **3D Scanner**, tap **Scan**, allow root in the Magisk prompt (first time only).
  **Laptop:** `native/laptop.sh`, open http://localhost:8765.
- **Cameras** shows both live pictures and the dot count per camera. "Test lasers" flashes them for aiming.
- **Start scan**, then sweep slowly at ~40 cm. The Distance and Sweep speed bars should stay green. Overlap your
  passes, and go back over areas it already has now and then (that's what keeps the model from drifting).
- **Stop + save**, then look at it in **Past scans**.

If tracking is LOST from the very first frame and never recovers, camera A and B are swapped: Cameras → **Swap A / B**
(it's remembered).

### Optional: watch from another device

Laptop: `native/laptop.sh --lan`. Phone: `su -c 'sh /data/local/scanner/start.sh lan'`. Either makes the scan page reachable from a PC or iPad on the same Wi-Fi at
`http://<ip>:8765`. It's off by default because anyone on that network could then use it (including turning
the lasers on).

### Optional: re-process a scan on the PC

Every scan keeps its raw camera images. To redo one with the Python tracker (slower, more options):

```bash
adb pull /sdcard/Scans/scan_<date>_<time>
.venv/bin/python tools/dottrack.py --from scan_<date>_<time>/raw
```
