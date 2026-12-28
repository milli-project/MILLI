"""Compare the same lid with and without a specified dry holding moment."""
import argparse
import json
from pathlib import Path

import numpy as np

from tools.study_furniture_opening import BRAKES, COLUMNS, run


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seeds", nargs="+", type=int, default=[4])
    p.add_argument("--factors", nargs="+", type=int, choices=(1, 2, 4), default=[1, 2])
    args = p.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    for seed in args.seeds:
        for factor in args.factors:
            for capacity in (.40, .54):
                for brake in (None, *BRAKES):
                    result, trace, q = run("chest-stocked", seed, False, width=0, factor=factor,
                                           brake=brake, capacity=capacity)
                    key = f"{seed}-{factor}-{capacity:.2f}-{brake or 'original'}"
                    with (out/(key+".npz")).open("xb") as data:
                        np.savez_compressed(data, trace=trace, columns=COLUMNS, q=q)
                    with (out/(key+".json")).open("x") as file:
                        json.dump(result, file, indent=2, allow_nan=False)
                    m = result["metrics"]
                    print(key, m["steady_deg"], m["released_deg"], m["max_depth_mm"], flush=True)


if __name__ == "__main__":
    main()
