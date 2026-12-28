"""Generate orchards and optional moving scans in tree-disjoint dataset splits.

Every orchard gets its own seed and independent tree seeds, so no tree occurs
twice. Completed items are skipped, which makes an interrupted run resumable.
"""
import argparse
import hashlib
import json
import shlex
import shutil
import subprocess
import sys
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path
import numpy as np
from treemaker.architecture.statistical import STATS

HERE = Path(__file__).resolve().parent
SPLITS = ("train", "val", "test")
CONTROLLED = {"--preset", "--seed", "--output", "--no-show", "--independent-tree-seeds", "--load", "--scene"}


def plan(presets, counts, seed):
    """Deterministic orchard list. Raising a count keeps existing entries."""
    known, items = list(STATS), []
    for preset in presets:
        for split, count in zip(SPLITS, counts):
            for index in range(count):
                key = [seed, known.index(preset), SPLITS.index(split), index]
                value = int(np.random.SeedSequence(key).generate_state(1)[0] >> 1)
                items.append(dict(name=f"{preset}_{index:04d}", preset=preset, split=split, seed=value))
    seeds = [item["seed"] for item in items]
    if len(set(seeds)) != len(seeds):
        raise ValueError("orchard seed collision; choose another master seed")
    return items


def check_disjoint(items):
    """Raise if any tree occurs in more than one place. Returns tree counts."""
    seen, counts = {}, dict.fromkeys(SPLITS, 0)
    for item in items:
        for tree in item["tree_seeds"]:
            identity = (item["preset"], tree)
            if identity in seen:
                raise ValueError(f"tree shared by {seen[identity]} and {item['name']}")
            seen[identity] = item["name"]
            counts[item["split"]] += 1
    return counts


def fingerprint():
    """Hash of generator sources and presets, recorded for provenance."""
    digest = hashlib.sha256()
    root = Path(sys.modules["treemaker"].__file__).parent
    for path in sorted([*root.rglob("*.py"), *root.rglob("*.yaml")]):
        digest.update(path.relative_to(root).as_posix().encode())
        digest.update(path.read_bytes().replace(b"\r\n", b"\n"))
    return digest.hexdigest()[:16]


def run(script, arguments):
    subprocess.run([sys.executable, str(HERE/script), *map(str, arguments)], check=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("output", type=Path)
    p.add_argument("--presets", nargs="+", choices=STATS, default=list(STATS))
    p.add_argument("--orchards", type=int, nargs=3, default=(8, 2, 2), metavar=("TRAIN", "VAL", "TEST"), help="Orchards per preset and split")
    p.add_argument("--seed", type=int, default=2026)
    p.add_argument("--orchard-args", default="--rows 4 --count 8", help="Extra statistical_orchard.py options, quoted")
    p.add_argument("--scan-args", help="Also run multisensor_scan.py with these options, quoted; use --scan-args=\"...\"")
    p.add_argument("--dry-run", action="store_true", help="Print the plan only")
    args = p.parse_args()
    if min(args.orchards) < 0 or not sum(args.orchards) or args.seed < 0:
        p.error("orchard counts and seed must be nonnegative, with at least one orchard")
    orchard_args = shlex.split(args.orchard_args)
    scan_args = shlex.split(args.scan_args) if args.scan_args is not None else None
    used = {a.split("=")[0] for a in [*orchard_args, *(scan_args or [])]}
    if used & CONTROLLED:
        p.error("set by this script: "+", ".join(sorted(used & CONTROLLED)))
    items = plan(dict.fromkeys(args.presets), args.orchards, args.seed)
    for item in items:
        print(f"{item['split']:5s} {item['name']:18s} seed {item['seed']}")
    if args.dry_run:
        return
    settings = dict(seed=args.seed, orchard_args=orchard_args, scan_args=scan_args, generator=fingerprint())
    manifest = args.output/"manifest.json"
    if manifest.exists():
        old = json.loads(manifest.read_text())["settings"]
        changed = [k for k in settings if old.get(k) != settings[k]]
        if changed:
            p.error(f"existing dataset used other settings ({', '.join(changed)}); choose a new output folder")
    elif args.output.exists() and any(args.output.iterdir()):
        p.error("output folder is not empty and has no manifest")
    args.output.mkdir(parents=True, exist_ok=True)
    try:
        package = version("treemaker")
    except PackageNotFoundError:
        package = None

    def save(done):
        previous = json.loads(manifest.read_text())["orchards"] if manifest.exists() else []
        merged = {(x["split"], x["name"]): x for x in [*previous, *done]}
        orchards = [merged[k] for k in sorted(merged)]
        trees = check_disjoint(orchards)
        text = json.dumps(dict(settings=settings, treemaker=package, trees_per_split=trees,
            split_rule="independent tree seeds; no tree occurs in more than one orchard", orchards=orchards), indent=2)
        temporary = manifest.with_suffix(".tmp")
        temporary.write_text(text)
        temporary.replace(manifest)
        return trees

    trees = save([])
    for number, item in enumerate(items, 1):
        folder = args.output/item["split"]/item["name"]
        scene = folder/"orchard.vtp"
        print(f"[{number}/{len(items)}] {item['split']}/{item['name']}", flush=True)
        folder.mkdir(parents=True, exist_ok=True)
        # The generator writes the JSON sidecar last, so it marks completion.
        if not scene.with_suffix(".json").exists():
            run("statistical_orchard.py", ["--preset", item["preset"], "--seed", item["seed"],
                "--independent-tree-seeds", "--no-show", "--output", scene, *orchard_args])
        if scan_args is not None and not (folder/"scan"/"metadata.json").exists():
            if (folder/"scan").exists():
                shutil.rmtree(folder/"scan")  # incomplete output of an interrupted run
            run("multisensor_scan.py", ["--scene", scene, "--output", folder/"scan", "--seed", item["seed"], *scan_args])
        layout = json.loads(scene.with_suffix(".json").read_text())
        item.update(path=folder.relative_to(args.output).as_posix(), scan=scan_args is not None,
                    tree_seeds=[t["seed"] for t in layout["trees"]])
        trees = save([item])
    print("Trees per split:", trees)


if __name__ == "__main__":
    main()
