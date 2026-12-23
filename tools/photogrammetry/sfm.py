# Turntable photos (Canon T6, 50 mm) -> COLMAP sparse model.  Run with the sim venv python.
import sys, os, glob
from pathlib import Path
from multiprocessing import Pool
import numpy as np, rawpy, cv2, pycolmap
pycolmap.logging.minloglevel = 0; pycolmap.logging.alsologtostderr = True

D = Path("/mnt/llm/scan-data/turntable-2025-10-19")
LO, HI = int(sys.argv[1]), int(sys.argv[2])          # _MG_ number range to use
IMG = D / "img"; IMG.mkdir(exist_ok=True)

def conv(f):
    out = IMG / (Path(f).stem + ".jpg")
    if out.exists(): return
    with rawpy.imread(f) as r:
        im = r.postprocess(half_size=True, use_camera_wb=True, output_bps=8)
    cv2.imwrite(str(out), im[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])

raws = [f for f in sorted(glob.glob(str(D / "raw/*.CR2"))) if LO <= int(Path(f).stem[4:]) <= HI]
with Pool(12) as p: p.map(conv, raws)
names = [Path(f).stem + ".jpg" for f in raws]
h, w = cv2.imread(str(IMG / names[0])).shape[:2]
f = 55 / 22.3 * w        # EF-S 18-55 at 55 mm for _MG_1260..1739
print(len(names), "images", w, "x", h, "f prior", round(f))

W = D / f"sfm_{LO}_{HI}"; W.mkdir(exist_ok=True)
db = W / "db.db"
if not db.exists():
    ro = pycolmap.ImageReaderOptions(); ro.camera_model = "RADIAL"; ro.camera_params = f"{f},{w/2},{h/2},0,0"; ro.mask_path = str(D / "mask")
    eo = pycolmap.FeatureExtractionOptions(); eo.sift.max_num_features = 12000; eo.num_threads = 16
    pycolmap.extract_features(db, IMG, image_names=names, camera_mode=pycolmap.CameraMode.SINGLE,
                              reader_options=ro, extraction_options=eo, device=pycolmap.Device.cpu)
    mo = pycolmap.FeatureMatchingOptions(); mo.num_threads = 16
    pycolmap.match_exhaustive(db, matching_options=mo, device=pycolmap.Device.cpu)
# Narrow telephoto views: letting BA refine the focal length during mapping makes registration collapse,
# so map with the EXIF focal fixed, then refine the intrinsics once in a final global BA.
opts = pycolmap.IncrementalPipelineOptions(); opts.num_threads = 16
opts.ba_refine_focal_length = opts.ba_refine_extra_params = opts.ba_refine_principal_point = False
opts.mapper.init_min_tri_angle = 4; opts.min_model_size = 20
recs = pycolmap.incremental_mapping(db, IMG, W / "sparse", options=opts)
r = max(recs.values(), key=lambda r: r.num_reg_images())
print("registered", r.num_reg_images(), "of", len(names), "| points", len(r.points3D), "| reproj", round(r.compute_mean_reprojection_error(), 3))
pycolmap.bundle_adjustment(r)
print("after intrinsics BA: reproj", round(r.compute_mean_reprojection_error(), 3), "camera", r.cameras[next(iter(r.cameras))].params)
(W / "final").mkdir(exist_ok=True); r.write(W / "final")
pycolmap.undistort_images(W / "und", W / "final", IMG)
print("undistorted ->", W / "und", "   next:  python gpu_mvs.py", W / "und", W / "mvs")
