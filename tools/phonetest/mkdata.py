"""tools/camprobe_out/ipadtest/bundle.json -> plain text the C benchmark can fscanf.   mkdata.py OUT.txt"""
import json, sys
from pathlib import Path
M = json.load(open(Path(__file__).resolve().parents[1] / "camprobe_out/ipadtest/bundle.json"))
o = [M["W"], M["H"]] + [M["maps"][k][i][0] for k in "AB" for i in (0, 1)] + [x for r in M["Q"] for x in r]
o += [M["f"], M["base"], M["sign"], *M["z"], M["thresh"], M["seg"], M["peak"], *M["area"], *M["ring"], M["ring_max"], M["pc_ms"]]
o.append(len(M["frames"]))
for f in M["frames"]:
    o += [*f["a"], *f["b"], *f["dots"], int(f["kind"] == "laser"), f["delta"], f.get("pts", 0), *(f.get("mean") or [0, 0, 0])]
open(sys.argv[1], "w").write("\n".join(map(repr, o)) + "\n")
