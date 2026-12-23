"""./sim <command>   (see README.md)"""
import argparse
import csv
import json
import shutil
import time
from pathlib import Path

from . import config as cfgmod
from .config import ROOT

RUNS = ROOT / "runs"


def _common(p):
    p.add_argument("--config", help="partial YAML merged over config/default.yaml")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VAL", help="override, repeatable")


def cmd_rig(a):
    from .rigreport import rig_report
    print(rig_report(cfgmod.load(a.config, a.set)))


def _render(cfg, out, a):
    from .simulate import run_render
    return run_render(cfg, out, frames=a.frames, workers=a.workers)


def cmd_render(a):
    out = Path(a.out) if a.out else RUNS / time.strftime("%Y%m%d-%H%M%S")
    _render(cfgmod.load(a.config, a.set), out, a)
    print(f"-> {out}")


def cmd_recon(a):
    from .recon import run_recon
    run_recon(a.run, sets=a.set, out_name=a.name)


def cmd_compare(a):
    from .compare import compare, format_compare
    print(format_compare(compare(a.run, recon_dir=a.name)))


def cmd_run(a):
    from .recon import run_recon
    out = Path(a.out) if a.out else RUNS / time.strftime("%Y%m%d-%H%M%S")
    cfg = cfgmod.load(a.config, a.set)
    _render(cfg, out, a)
    run_recon(out)
    if getattr(a, "drop_frames", False):
        import shutil
        shutil.rmtree(out / "frames", ignore_errors=True)
        (out / "_frames_cache.pkl").unlink(missing_ok=True)
        print("  frames deleted (--drop-frames)")
    print(f"-> {out}")


def cmd_sweep(a):
    """Vary one key over values. pipeline.* keys reuse one render; anything else re-renders."""
    from .recon import run_recon
    key, _, vals = a.param.partition("=")
    values = [v for v in vals.split(";" if ";" in vals else ",")]
    base = cfgmod.load(a.config, a.set)
    cfgmod.apply_set(base, f"{key}={values[0]}")  # validates the key
    out = Path(a.out) if a.out else RUNS / f"sweep-{key.replace('.', '_')}-{time.strftime('%m%d-%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    shared = None
    if key.startswith("pipeline."):
        shared = out / "render"
        _render(cfgmod.load(a.config, a.set), shared, a)
    for v in values:
        print(f"\n=== {key} = {v}")
        if shared:
            rep = run_recon(shared, sets=[f"{key}={v}"])
            shutil.copytree(shared / "recon", out / f"recon_{_safe(v)}", dirs_exist_ok=True)
        else:
            cfg = cfgmod.load(a.config, a.set + [f"{key}={v}"])
            d = out / _safe(v)
            _render(cfg, d, a)
            rep = run_recon(d)
        rows.append(_row(key, v, rep))
    with open(out / "sweep.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("\n" + _table(rows))
    (out / "sweep.txt").write_text(_table(rows) + "\n")
    print(f"-> {out}")


def _safe(v):
    return "".join(c if c.isalnum() or c in "-_." else "_" for c in str(v))[:40]


def _row(key, v, r):
    e, g = r["error_mm"], r["error_mm_gtpose"]
    f = lambda x: round(x, 3) if isinstance(x, float) else x
    return {key: v, "track%": f(100 * r["tracking_ok"]), "pose_mm": f(r["pose_trans_mm"]["mean"]),
            "err_mean": f(e.get("mean")), "err_p95": f(e.get("p95")), "err_p99": f(e.get("p99")),
            "p95_truepose": f(g.get("p95")), "pts": e.get("n", 0),
            "accepted%": f(100 * r["accepted_frac"]), "ambig%": f(100 * r["ambiguous_frac"]),
            "coverage%": f(100 * r["part_coverage_1mm"]["est"])}


def _table(rows):
    cols = list(rows[0])
    w = {c: max(len(c), *(len(str(r[c])) for r in rows)) for c in cols}
    line = "  ".join(c.rjust(w[c]) for c in cols)
    return "\n".join([line] + ["  ".join(str(r[c]).rjust(w[c]) for c in cols) for r in rows])


def cmd_view(a):
    import open3d as o3d
    run = Path(a.run)
    d = run / a.name
    print(f"{d}: {(d / 'report.txt').read_text().splitlines()[0] if (d / 'report.txt').exists() else 'no report'}")
    if a.plain or a.surface:   # what real hardware would show: no STL, no error colours
        from .scanview import load_scan, surface
        pc = load_scan(d)
        if a.surface:
            print("building surface from the cloud (Poisson)...")
            m = surface(pc)
            o3d.io.write_triangle_mesh(str(d / "surface.ply"), m)
            print(f"saved {d / 'surface.ply'} (opens in MeshLab / Blender too)")
            o3d.visualization.draw_geometries([m], window_name=f"{run.name}  surface from scan only", mesh_show_back_face=True)
        else:
            o3d.visualization.draw_geometries([pc], window_name=f"{run.name}  scan only")
        return
    geoms = [o3d.io.read_point_cloud(str(d / ("cloud_gtpose.ply" if a.true_pose else "cloud.ply")))]
    if a.mesh:
        m = o3d.io.read_triangle_mesh(str(run / "part.ply"))
        m.compute_vertex_normals()
        geoms.append(m)
    o3d.visualization.draw_geometries(geoms, window_name=f"{run.name}  (blue = on surface, red >= 1 mm off)")


def main(argv=None):
    ap = argparse.ArgumentParser(prog="sim", description="Handheld laser-line scanner simulator")
    sp = ap.add_subparsers(dest="cmd", required=True)

    p = sp.add_parser("rig", help="instant geometry report for a rig design")
    _common(p)
    p.set_defaults(fn=cmd_rig)

    for name, fn, hlp in (("render", cmd_render, "render frames + ground truth"),
                          ("run", cmd_run, "render then reconstruct + score")):
        p = sp.add_parser(name, help=hlp)
        _common(p)
        p.add_argument("--out")
        p.add_argument("--frames", type=int)
        p.add_argument("--workers", type=int)
        if name == "run":
            p.add_argument("--drop-frames", action="store_true",
                           help="delete the rendered frames after reconstruction (saves ~1 GB per 2700 frames; "
                                "recon can't be re-run on this run afterwards)")
        p.set_defaults(fn=fn)

    p = sp.add_parser("recon", help="reconstruct + score an existing render (pipeline.* overrides only)")
    p.add_argument("run")
    p.add_argument("--set", action="append", default=[])
    p.add_argument("--name", default="recon", help="output subfolder (keep several recons side by side)")
    p.set_defaults(fn=cmd_recon)

    p = sp.add_parser("compare", help="fit the scan to the STL: shape error, scale + skew")
    p.add_argument("run")
    p.add_argument("--name", default="recon", help="which recon subfolder")
    p.set_defaults(fn=cmd_compare)

    p = sp.add_parser("sweep", help="vary one parameter, e.g. rig.baseline_mm=100,140,180")
    _common(p)
    p.add_argument("param", metavar="KEY=V1,V2,...", help="use ; to separate values containing commas")
    p.add_argument("--out")
    p.add_argument("--frames", type=int)
    p.add_argument("--workers", type=int)
    p.set_defaults(fn=cmd_sweep)

    p = sp.add_parser("view", help="3D view of a reconstruction coloured by error")
    p.add_argument("run")
    p.add_argument("--mesh", action="store_true", help="overlay the true part")
    p.add_argument("--true-pose", action="store_true", help="show the cloud built with true poses")
    p.add_argument("--name", default="recon", help="which recon folder (e.g. recon_plane03)")
    p.add_argument("--plain", action="store_true", help="scan only: grey, shaded by its own normals, no STL")
    p.add_argument("--surface", action="store_true", help="scan only: Poisson mesh from the cloud (saved as surface.ply)")
    p.set_defaults(fn=cmd_view)

    p = sp.add_parser("merge", help="stitch scans of the same part (turned between scans) into one cloud")
    p.add_argument("runs", nargs="+", help="run folders; the first is the reference frame")
    p.add_argument("--out", required=True)
    p.add_argument("--method", choices=["dots", "surface"], default="dots",
                   help="dots = shared stickers (falls back to surface per scan); surface = shape features only")
    p.add_argument("--no-icp", action="store_true")
    p.add_argument("--recon", default="recon", help="which recon folder of each run to use (recon --name)")
    p.set_defaults(fn=lambda a: print(__import__("scansim.merge", fromlist=["merge"]).merge(
        a.runs, a.out, method=a.method, use_icp=not a.no_icp, recon=a.recon)[1]))

    p = sp.add_parser("convert", help="STEP/IGES -> STL (gmsh): sim convert in.step out.stl [--max mm] [--info]",
                      add_help=False)
    p.add_argument("rest", nargs=argparse.REMAINDER)
    p.set_defaults(fn=lambda a: __import__("scansim.stepconv", fromlist=["main"]).main(a.rest))

    p = sp.add_parser("shapes", help="hot-detected planes / cylinders: list, keep or go (--keep/--drop/--auto), --snap, --png",
                      add_help=False)
    p.add_argument("rest", nargs=argparse.REMAINDER)
    p.set_defaults(fn=lambda a: __import__("scansim.shapes", fromlist=["main"]).main(a.rest))

    p = sp.add_parser("live", help="live view in a browser (phone/iPad): replay a run's frames through the live pipeline",
                      add_help=False)
    p.add_argument("rest", nargs=argparse.REMAINDER)
    p.set_defaults(fn=lambda a: __import__("scansim.live", fromlist=["main"]).main(a.rest))

    p = sp.add_parser("prims", help="planes + cylinders/pipes from the scan cloud (CGAL RANSAC), FreeCAD macro",
                      add_help=False)
    p.add_argument("rest", nargs=argparse.REMAINDER)
    p.set_defaults(fn=lambda a: __import__("scansim.prims", fromlist=["main"]).main(a.rest))

    p = sp.add_parser("autosurf", help="exact flats/cylinders from the scan, split, regularised, sharp edges (after prims)",
                      add_help=False)
    p.add_argument("rest", nargs=argparse.REMAINDER)
    p.set_defaults(fn=lambda a: __import__("scansim.autosurf", fromlist=["main"]).main(a.rest))

    p = sp.add_parser("shots", help="scan-only images (no STL): shaded cloud + Poisson surface, GPU-rendered")
    p.add_argument("run")
    p.add_argument("--name", default="recon")
    p.add_argument("--depth", type=int, default=10, help="Poisson depth (more = finer, noisier)")
    p.set_defaults(fn=lambda a: __import__("scansim.scanview", fromlist=["main"]).main(
        [a.run, "--name", a.name, "--depth", str(a.depth)]))

    a = ap.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()
