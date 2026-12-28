"""Index real references and audit mounted camera evidence. Use bash milli python -m tools.realism."""
import argparse
import base64
import csv
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re
from urllib.parse import urlsplit

from PIL import Image

from engine.visual_profile import light_seed, revision
from milli_eval.life_dimensions import TASKS
from tools.build_visual_review import CELLS
from tools.realism_state import matched_reset, physics, reset_identity
from tools.visual_survey import STATIONS, reset_view, state_digest

ROOT = Path(__file__).resolve().parents[1]
SOURCES = ROOT / "docs/realism"
INDUSTRIAL = dict(zip(STATIONS, (
    "rj45 usb_c usb_a m3 icsp ffc m2 din spring bearing piston optics wire slide gauge"
).split(), strict=True))
KINDS = {"scene": "工位实景", "detail": "实物细节", "video": "操作视频", "procedure": "图文操作",
         "drawing": "图纸或 CAD", "spec": "规格", "measurement": "测量数据"}


def read(path):
    return json.loads(path.read_bytes())


def web_link(address):
    url = urlsplit(address)
    return (url.scheme in ("http", "https") and bool(url.hostname) and url.username is None
            and not re.search(r"\s", address))


def references(domain, names):
    sources = read(SOURCES / (domain + ".json"))
    if set(sources) != set(names):
        raise ValueError(f"{domain} sources differ from scenes: {set(sources) ^ set(names)}")
    for key, refs in sources.items():
        seen = set()
        for ref in refs:
            if (not web_link(ref["url"]) or ref["url"] in seen
                    or ("page" in ref and not web_link(ref["page"]))
                    or ref["kind"] not in KINDS or ref["provenance"] not in ("web", "repo")
                    or not ref["title"].strip() or not ref["scope"].strip()):
                raise ValueError(f"{key}: invalid or duplicate reference {ref}")
            seen.add(ref["url"])
    return sources


def catalog():
    rows = []
    with (ROOT / "runner/data/index.csv").open(encoding="utf-8-sig", newline="") as stream:
        seeds = {r["key"]: int(r["seed"]) for r in csv.DictReader(stream) if r["track"] == "base"}
    for domain in ("industrial", "everyday"):
        tables = {f.stem: read(f)["tasks"] for f in sorted((ROOT / "scenes" / domain).glob("*.json"))}
        refs = references(domain, tables)
        if domain == "industrial":
            if set(INDUSTRIAL.values()) != tables.keys():
                raise ValueError("Update the industrial entry case map")
            entries = INDUSTRIAL
        else:
            entries = {tasks[0]: slug for slug, tasks in tables.items()}
        for cell, slug in entries.items():
            industrial = domain == "industrial"
            key = f"base/{cell}-ac-n00" if industrial else "life/" + cell
            title = CELLS[cell][0] if industrial else TASKS[key][0]
            rows.append(dict(id=cell, domain=domain, scene=slug, key=key, title=title,
                             registered_seed=seeds[key] if industrial else None,
                             tasks=tables[slug], sources=refs[slug]))
    tasks = read(ROOT / "engine/milli_scientific/tasks.json")
    refs = references("scientific", [f"S{t['id']:02}" for t in tasks])
    for task in tasks:
        cell = f"S{task['id']:02}"
        extra = refs[cell]
        # Original records mix catalogues, designs and licences. Do not
        # silently count a repository entry as a photograph or a video.
        urls = {x["url"] for x in extra}
        existing = [dict(title=s["label"], url=s["url"], kind="source", provenance="repo",
                         scope=s["scope"]) for s in task["sources"] if s["url"] not in urls]
        rows.append(dict(id=cell, domain="scientific", scene=cell, key=cell, title=task["name"],
                         tasks=[task["slug"]], sources=extra + existing))
    if len({r["id"] for r in rows}) != len(rows):
        raise ValueError("Duplicate capture ID")
    return rows


def scientific_view(row, folder):
    """Capture the actual robot head sensor on a seeded engineering reset."""
    from milli_sim import environment
    with environment(task_id=row["key"], observation="proprio", command="joint", hz=50,
                     cycles=0) as (case, env):
        obs, _ = env.reset(seed=0)
        identity = reset_identity(*physics(env))
        rgb, _ = env.image("head")
        dest = folder / row["id"] / "mujoco"
        dest.mkdir(parents=True, exist_ok=False)
        path = dest / "head.png"
        Image.fromarray(rgb).save(path)
        info = dict(key=case.key, robot=case.arm, seed=0, width=rgb.shape[1], height=rgb.shape[0],
                    samples=0, profile="mujoco", cameras={"head": sha256(path.read_bytes()).hexdigest()},
                    state_sha256=state_digest(obs), physical_reset_sha256=identity)
        (dest / "metadata.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")


def verify(row, folder, profile, args):
    path = folder / row["id"] / profile
    info = read(path / "metadata.json")
    science = row["domain"] == "scientific"
    names = {"head"} if science else {"head", "left_wrist", "right_wrist"}
    if science:
        w, h, samples = 640, 480, 0 if profile == "mujoco" else args.lab_samples
    else:
        w, h, samples = args.width, args.width * 3 // 4, args.samples
    if (info["key"] != row["key"] or info["profile"] != profile or info["width"] != w
            or info.get("height", h) != h or info["samples"] != samples or set(info["cameras"]) != names
            or not re.fullmatch("[0-9a-f]{64}", info["state_sha256"])):
        raise ValueError(f"Wrong case, profile, budget or camera set at {path}")
    if science:
        if info["seed"] != 0 or not info["robot"]:
            raise ValueError(f"Invalid Scientific reset at {path}")
        if profile != "mujoco":
            from engine.milli_scientific.workcells.sensor import studio_appearance
            expected = studio_appearance(row["key"], profile).get("visual_profile", "studio")
            if (info["visual_revision"] != expected or info["lens"]["name"] != "head"
                    or not 0 <= info["max_projection_error_px"] < .002):
                raise ValueError(f"Invalid Scientific Cycles frame at {path}")
    else:
        if info["visual_revision"] != (revision(profile, light_seed(), cell=row["id"]) or "legacy"):
            raise ValueError(f"Unexpected lighting or profile at {path}")
        if info["seed"] != (args.seed if row["domain"] == "everyday" else row["registered_seed"]):
            raise ValueError(f"Unexpected seed at {path}")
    for name, digest in info["cameras"].items():
        photo = path / (name + ".png")
        if sha256(photo.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Changed image {photo}")
        with Image.open(photo) as im:
            if im.format != "PNG" or im.size != (w, h) or im.mode != "RGB":
                raise ValueError(f"Unexpected frame {photo}")
            im.verify()
    return info


def audit(row, folder, profiles, args):
    folder = folder.resolve()
    records = []
    for profile in (["mujoco"] if row["domain"] == "scientific" else profiles):
        dest = folder / row["id"] / profile
        if args.capture and not dest.exists():
            if row["domain"] == "scientific":
                scientific_view(row, folder)
            else:
                reset_view(row["id"], profile, args, folder)
        info = verify(row, folder, profile, args)
        if records and any(info[k] != records[0][k] for k in ("key", "seed", "state_sha256")):
            raise ValueError(f"Changed reset at {dest}")
        records.append(info)
    matched_reset(records)
    return records


def build(rows, out):
    counts = dict(cells=len(rows), tasks=sum(len(r["tasks"]) for r in rows),
                  sources=sum(len(r["sources"]) for r in rows),
                  urls=len({s["url"] for r in rows for s in r["sources"]}),
                  web_cells=sum(any(s["provenance"] == "web" for s in r["sources"]) for r in rows),
                  kinds=dict(Counter(s["kind"] for r in rows for s in r["sources"])),
                  verified=sum(bool(r.get("renders")) for r in rows),
                  frames=sum(len(m["cameras"]) for r in rows for m in r.get("renders", [])))
    data = dict(counts=counts, kinds=dict(KINDS, source="原库资料"), rows=rows)
    (out / "index.json").write_text(json.dumps(data, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    for row in rows:
        for meta in row.get("renders", []):
            root = out / row["id"] / meta["profile"]
            meta["png"] = {cam: "data:image/png;base64," + base64.b64encode(
                (root / (cam + ".png")).read_bytes()).decode("ascii") for cam in meta["cameras"]}
    encoded = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    template = Path(__file__).with_name("realism.html").read_text(encoding="utf-8")
    (out / "index.html").write_text(template.replace("/*DATA*/", encoded), encoding="utf-8")
    print(json.dumps(counts))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--cells", nargs="+", help="Entry IDs such as 04 keycap S26")
    p.add_argument("--domain", choices=["industrial", "everyday", "scientific"])
    p.add_argument("--profiles", choices=["legacy", "realistic", "reference-r1", "reference"], nargs="+", default=["realistic"])
    p.add_argument("--capture", action="store_true", help="Render missing cells. Existing evidence is verified.")
    p.add_argument("--catalog-only", action="store_true")
    p.add_argument("--width", type=int, default=384)
    p.add_argument("--samples", type=int, default=4)
    p.add_argument("--threads", type=int, default=4)
    p.add_argument("--seed", type=int, default=4, help="Everyday only. Industrial uses case seeds, Scientific uses 0.")
    args = p.parse_args()
    rows = catalog()
    if args.domain:
        rows = [r for r in rows if r["domain"] == args.domain]
    if args.cells:
        missing = set(args.cells) - {r["id"] for r in rows}
        if missing:
            p.error(f"Unknown IDs {sorted(missing)}")
        rows = [r for r in rows if r["id"] in args.cells]
    if len(set(args.profiles)) != len(args.profiles) or (args.capture and args.catalog_only):
        p.error("Duplicate profiles or incompatible capture flags")
    args.out.mkdir(parents=True, exist_ok=True)
    failures = 0
    if not args.catalog_only:
        for row in rows:
            try:
                row["renders"] = audit(row, args.out, args.profiles, args)
            except Exception as error:
                failures += 1
                row["error"] = f"{type(error).__name__}: {error}"
                print(row["id"], row["error"], flush=True)
    build(rows, args.out)
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
