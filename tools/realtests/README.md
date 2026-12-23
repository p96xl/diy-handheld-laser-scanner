One-off real-rig tests from 2026-12-08 (run from the repo root with .venv/bin/python; Nano + both cams plugged in).
- trigger_rate_sweep.py   Nano rate/pulse sweep -> fps per cam + A/B pairing. Found: U20CAM trigger mode max ~52 Hz.
- exposure_sweep.py       triggered frames at 2-15 ms exposure -> runs/real/expsweep/.
- still_pair_triangulate.py PREFIX   rectify a still A/B pair (PREFIX_A.png, PREFIX_B.png), Hessian ridge laser
                          peaks split by line slope, triangulate, floor-plane fit (RT env = ridge threshold).
Sample frames/results of the first test: runs/real/first_test/.
