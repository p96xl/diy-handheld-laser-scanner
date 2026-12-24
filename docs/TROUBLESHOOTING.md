# Troubleshooting

Everything here actually happened while building this. Each entry: what you see, why, what to do.
The scan page also shows live warnings (camera missing, Nano missing, phone hot, storage full...): read those first.

- [Tracking and scan quality](#tracking-and-scan-quality)
- [Lasers and LEDs](#lasers-and-leds)
- [Cameras](#cameras)
- [Arduino (Nano)](#arduino-nano)
- [Phone](#phone)
- [Laptop](#laptop)
- [Calibration](#calibration)

---

## Tracking and scan quality

**Tracking LOST from the very first frame, 0% tracked**
Camera A and B are the wrong way round (they're told apart only by which USB port they're in).
→ Cameras → **Swap A / B**. It's remembered.

**Tracking keeps getting lost mid-scan**
It needs about 4+ dots seen by *both* cameras at once.
→ More dots, closer together (2-5 cm). Keep ~40 cm away (Distance bar green). Move slower (Sweep speed green).
When it's lost, move back over an area it already mapped: it re-finds itself there.

**The model looks doubled / ghosted in places**
Drift: small tracking errors added up before the cleanup could fix them.
→ Overlap your passes and revisit earlier areas; that's what the cleanup uses to pull everything together. A scan with
long stretches over few dots is the usual cause.

**Hairy streaks sticking out of edges**
Real laser hits on edges seen at a grazing angle, or the background. Not a tracking problem.
→ Clean them in MeshLab/CloudCompare (statistical outlier removal), or scan edges more face-on.

**A spray of junk points around shiny surfaces**
Reflections of the LED rings being mistaken for the laser. The interleaved mode (rings and lasers never on in the same
frame) plus the laser-plane check removes almost all of it; both are on by default.
→ If you changed the firmware's `i` setting, set it back (`i1` while scanning is sent automatically).

**Surface looks fuzzy / thicker than it should**
Usually the frame flexing or a lens that turned after calibration. See [Calibration](#calibration).

## Lasers and LEDs

**The lasers never light up**
1. They only fire while scanning, or with **Test lasers** on the Cameras screen. Before you press Start, only the LED
   rings flash. That's on purpose.
2. The lasers' 5 V supply and the Nano don't share a ground. The MOSFETs switch relative to the Nano's ground, so
   without a common ground they never turn on.
→ Run a wire from the Nano's GND to the laser supply's GND (−). Safe as long as one side is battery-powered or both
come from the same supply.

**The Nano resets / everything flickers when the lasers come on**
The lasers and rings are being powered through the Nano's 5 V pin (there's a small diode on it). Too much current, the
voltage dips, the Nano browns out.
→ Give the lights their own 5 V (a separate USB lead, a 4th hub port, or the power bank). Keep the grounds connected.

**Dots don't glow in one camera**
The light isn't coming from close enough to that lens. Retro-reflective dots send light straight back to the source.
→ Put a ring (or at least LEDs) right around each lens.

**Laser lines missing in the camera picture**
Normal for the "Cameras" preview between laser frames; the lasers are only on for ~1 ms per frame. Use **Test lasers**
to aim them.

## Cameras

**Picture far too bright, nothing found**
The cameras forget their settings when re-plugged or when their stream opens, while the Linux driver still remembers
the old value and skips "unchanged" writes. Fixed in the program (every setting is written twice, a different value
first).
→ Update. If you're writing your own tools: write a different value, then the one you want.

**One camera runs at ~120 fps instead of 50, or 25 instead of 50**
Trigger mode isn't on (free-running), or the camera is in its 30 fps mode (then it takes every second trigger pulse).
→ The program sets both; "Find cameras again" on the Cameras screen redoes it. Triggered mode tops out at ~52 Hz on
these boards, so the rate stays at 50.

**Two cameras on one hub: the second won't start ("USB can't fit another camera")**
USB 2.0 bandwidth. Two U20CAMs in their 120 fps mode reserve ~6 KB per 125 µs each and *just* fit on one USB 2.0 hub
(tested through the phone's hub). Another busy device on the same hub can push it over.
→ Nothing else busy on that hub; on a laptop, put the cameras on different USB ports.

**"Camera ... no pictures. Is its trigger wire on the Nano?"**
In triggered mode a camera only takes a picture when the Nano pulses its FSIN pin.
→ Check the D9/D10 → FSIN+ and GND → FSIN- wires.

## Arduino (Nano)

**Upload fails**
Most clones use the old bootloader.
→ IDE: Processor *ATmega328P (Old Bootloader)*. CLI: `-b arduino:avr:nano:cpu=atmega328old`.

**"No Nano (answers, but isn't running trigger_nano)"**
It's running some other sketch.
→ Flash `firmware/trigger_nano`.

**Laptop: "No Nano (not plugged in)" but it is**
Usually permissions on `/dev/ttyUSB0`.
→ `sudo usermod -aG dialout $USER`, log out and in. (Or check `dmesg` for the CH340 showing up at all.)

## Phone

**The phone doesn't react to the hub / cameras at all**
Normal: Android's own camera and file apps ignore USB cameras like these. The Linux kernel underneath still sees them,
and that's what the scanner uses (with root).
→ Check with `adb shell su -c 'ls /dev/video*'` or `cat /sys/bus/usb/devices/*/product`.

**"Could not start" in the app**
Root wasn't granted.
→ Magisk → Superuser → allow **3D Scanner**. Then try again.

**Battery drains even when I'm not scanning**
While plugged in, the phone powers the rig over USB. The program puts the rig to sleep 20 s after you leave the scan
page, but a rig that's plugged in while the program has never run stays awake (the Nano's USB chip is "always on").
→ Unplug the rig when done, or power the hub from a power bank (USB-C power-in), which also charges the phone.

**Waking up takes a couple of seconds when I open the scan page**
That's the rig coming out of sleep: cameras restarting, settings re-sent. ~2.5 s.

**Frames skipped / everything stutters with the screen off**
Android suspends the phone. The program holds a wake lock while scanning; if you see this, the program isn't running as
root.

**Wireless debugging: adb can't find the phone**
The port changes every time wireless debugging is toggled.
→ `adb mdns services` lists the current one; or re-pair.

**Each scan is huge**
Every raw camera image is kept (0.5-1 GB per scan) so scans can be re-processed later.
→ Delete old ones in **Past scans**, or copy them off: `adb pull /sdcard/Scans`.

## Laptop

**"No USB cameras found"**
→ Your user needs the `video` group: `sudo usermod -aG video,dialout $USER`, log out and in. Check `ls /dev/video*`.

**Page doesn't load from my tablet**
The page is only served to the laptop itself unless you start with `--lan`.
→ `native/laptop.sh --lan`, then `http://<laptop ip>:8765`. (Anyone on that network can then use it.)

**Build fails on first run**
The first build downloads its compiler (zig) and libjpeg-turbo, so it needs internet and the Python venv.
→ `python3 -m venv .venv && .venv/bin/pip install -r requirements.txt`, then try again.

## Calibration

**Stereo error above ~0.5 px, or some captures 3-6 px off**
Almost always the frame: the two cameras moved relative to each other between captures (a printed frame flexes ~0.2°
when handled). Timing isn't it (captures are synced).
→ Stiffer frame (metal bar, 4 screws per board, glued lenses). `tools/rigtest.py` shows how much your frame moves without
needing a calibration.

**Everything was fine, now scans are worse**
A lens turned, or the frame got bumped or re-tightened.
→ Recalibrate (`tools/stereocal.py`), then laptop: just run `native/laptop.sh` (it picks up the new calibration);
phone: re-run `native/phone/install.sh`.

**First minute after power-on is a bit off**
The camera boards warm up and settle (~0.5 px over ~90 s).
→ Plug in a minute before scanning (the calibration tool waits 2 minutes for the same reason).

## Round parts (rods, tubes) come out as half-shells in the mesh

The mesh only has surface where the scan has points, and a spot needs **both cameras and the laser** to see it at the
same time. Around rods close to a plate or to each other, one of the three is usually blocked, so the back stays
empty even after many passes over the front. Sweep along the rod from both sides at roughly 45° (not just from above),
and look at it in **Past scans → View** before stopping: gaps you can see there will be gaps in the mesh.

## Focusing the lasers (Laser check)

Menu → **Laser check** (laptop: Past scans → Laser check). Point the rig square at a flat, light wall about 40 cm
away. One laser shines at a time; the screen shows the line's width (at half its brightness) in both cameras, how
noisy the wall measures, and a graph with the best width so far. Turn the laser's focus slowly until the width
bottoms out, then do the other laser. A sharper line puts each point more precisely. Warnings appear if the line
clips (too bright: it looks wider than it is) or you're not at about 40 cm. On the 24 Dec scans the lines were about
7.5 px (laser A) and 9.5 px (laser B) wide, roughly 1.4-1.8 mm at 40 cm: there is room.
