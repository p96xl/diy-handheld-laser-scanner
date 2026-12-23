"""STEP / IGES -> STL with gmsh (OpenCASCADE inside): `sim convert in.step out.stl`.

Surfaces only (a scanner sees surfaces). Element size follows curvature so small holes and fillets keep
their shape, capped by --max (mm). Prints the model's size first so a wrong unit (m vs mm) is obvious.
"""
import argparse
import sys
import time


def convert(src, dst, max_mm=None, per_circle=24, info_only=False, log=print):
    import gmsh
    gmsh.initialize(["-noenv"])
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("General.NumThreads", 0)
    t = time.time()
    gmsh.model.occ.importShapes(str(src))
    gmsh.model.occ.synchronize()
    x0, y0, z0, x1, y1, z1 = gmsh.model.getBoundingBox(-1, -1)
    n_vol, n_surf = len(gmsh.model.getEntities(3)), len(gmsh.model.getEntities(2))
    ext = (x1 - x0, y1 - y0, z1 - z0)
    log(f"  {src}: {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} (file units, normally mm), "
        f"{n_vol} solids, {n_surf} faces  ({time.time() - t:.0f}s to load)")
    if info_only:
        gmsh.finalize()
        return ext
    big = max(ext)
    mx = max_mm or max(big / 150, 0.5)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", per_circle)
    gmsh.option.setNumber("Mesh.MeshSizeMax", mx)
    gmsh.option.setNumber("Mesh.MeshSizeMin", mx / 50)
    gmsh.option.setNumber("Mesh.Algorithm", 6)
    gmsh.option.setNumber("Mesh.StlOneSolidPerSurface", 0)
    gmsh.option.setNumber("Mesh.Binary", 1)
    gmsh.model.mesh.generate(2)
    gmsh.write(str(dst))
    gmsh.finalize()
    log(f"  meshed (max element {mx:.2f}) -> {dst}  ({time.time() - t:.0f}s)")
    return ext


def main(argv=None):
    ap = argparse.ArgumentParser(prog="sim convert", description=__doc__)
    ap.add_argument("src")
    ap.add_argument("dst", nargs="?")
    ap.add_argument("--max", type=float, help="largest triangle edge, mm (default: part size / 150)")
    ap.add_argument("--info", action="store_true", help="just print size and counts")
    a = ap.parse_args(argv)
    convert(a.src, a.dst, a.max, info_only=a.info or not a.dst)


if __name__ == "__main__":
    main(sys.argv[1:])
