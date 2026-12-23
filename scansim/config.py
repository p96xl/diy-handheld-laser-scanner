"""Config loading: default.yaml <- optional --config file <- --set overrides."""
import copy
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
DEFAULT = ROOT / "config" / "default.yaml"


def deep_merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = v
    return out


def apply_set(cfg, expr):
    """'rig.baseline_mm=150' -> cfg['rig']['baseline_mm'] = 150 (value parsed as YAML)."""
    key, _, raw = expr.partition("=")
    if not _:
        raise SystemExit(f"--set needs key=value, got {expr!r}")
    parts = key.strip().split(".")
    node = cfg
    for p in parts[:-1]:
        if p not in node or not isinstance(node[p], dict):
            raise SystemExit(f"--set: unknown section {p!r} in {key!r}")
        node = node[p]
    if parts[-1] not in node:
        raise SystemExit(f"--set: unknown key {key!r}")
    node[parts[-1]] = yaml.safe_load(raw)
    return cfg


def load(config_path=None, sets=()):
    cfg = yaml.safe_load(DEFAULT.read_text())
    if config_path:
        cfg = deep_merge(cfg, yaml.safe_load(Path(config_path).read_text()))
    for s in sets or ():
        apply_set(cfg, s)
    return cfg


def save(cfg, path):
    Path(path).write_text(yaml.safe_dump(cfg, sort_keys=False))
