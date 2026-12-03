"""Score the frozen rolling contact prediction without affecting flight."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

from score_recontact_continuous import METHODS, capture, compare


def main(root):
    cases = sorted(p for p in root.glob("mission_*_*/challenge.json"))
    if len(cases) != 4:
        raise RuntimeError(f"Expected four mission challenge traces, found {len(cases)}")
    work = [("default", path, path) for path in cases]
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = list(pool.map(compare, work))
    for row, path in zip(rows, cases, strict=True):
        with (path.parent/"summary.json").open(encoding="utf-8") as stream:
            row["mission"] = json.load(stream)
        row["prediction"] = {}
        for method in METHODS:
            forces = [f["forecasts_N"][method] for f in row["frames"]]
            hit = capture(forces)
            row["prediction"][method] = dict(capture_frame=hit, unresolved=sum(f is None for f in forces))
        print(path.parent.name, row["mission"], row["prediction"], flush=True)
    with (root/"shadow_scores.json").open("x", encoding="utf-8") as stream:
        json.dump(rows, stream, indent=2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    main(parser.parse_args().root)
