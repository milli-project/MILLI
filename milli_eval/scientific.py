"""Scientific 1.0 scorecard. Separate from the public 63-task scorecard.

Plans and aggregation use only the standard library and the robot manifests.
Only review() imports the simulator. A certified failure is distinct from a
missing run, an invalid record, and an inspection without a physics replay.
"""

from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
import multiprocessing
from pathlib import Path
import sys

from engine.milli_robots import robot_digest
from . import domains
from .common import ROOT, dumps, fingerprint, load, local, require, sha

VERSION = domains.SCIENTIFIC_PROTOCOL
PLAN = VERSION + "/plan"
REPORT = VERSION + "/report"
LANES = ("single", "paired")


def rubric_digest():
    """Bind scoring and native source in addition to task specs and robot digests."""
    tree = ROOT / "engine/milli_scientific"
    files = [p for p in tree.rglob("*") if p.suffix in (".json", ".py", ".npz") and p.is_file()]
    files.extend([Path(__file__).resolve(), ROOT / "milli_eval/domains.py"])
    return fingerprint({p.relative_to(ROOT).as_posix(): sha(p) for p in files})


def _selection(values, allowed, name):
    if values is None:
        return list(allowed)
    require(isinstance(values, (list, tuple)) and values and
            all(isinstance(x, str) and x in allowed for x in values),
            "empty or unknown " + name)
    result = list(dict.fromkeys(values))
    require(len(values) == len(result), "duplicate " + name)
    return result


def _seed(seed):
    require(type(seed) is int and 0 <= seed < 2**32, "expected a uint32 seed")
    return seed


def build_plan(tasks=None, robots=None, seeds=(0,), *, paired=False, spatial=None, defaults=False):
    """Freeze a robot × task × seed product. Pairs occupy their own score table."""
    require(type(paired) is bool and (spatial is None or type(spatial) is bool), "expected boolean setup flags")
    require(isinstance(seeds, (list, tuple)) and seeds, "specify at least one seed")
    seeds = [_seed(n) for n in seeds]
    require(len(set(seeds)) == len(seeds), "duplicate seed")
    catalog = list(domains.scientific().values())
    by_key = {v["workcell"]: v for v in catalog}
    aliases = {v["task"]: v["workcell"] for v in catalog}
    if tasks is not None:
        require(isinstance(tasks, (tuple, list)), "expected a task list")
        tasks = [aliases.get(t, t) for t in tasks]
    tasks = _selection(tasks, by_key, "task")
    require(type(defaults) is bool and not (defaults and (paired or robots is not None)),
            "defaults selects the registered robot per task. Omit --robot and --paired")
    if defaults:
        robots = list(dict.fromkeys(by_key[k]["default_robot"] for k in tasks))
    else:
        robots = _selection(robots, domains.scientific_robots(), "robot")
    selection = dict(tasks=tasks, robots=None if defaults else robots, seeds=seeds,
                     paired=paired, spatial=spatial, defaults=defaults)
    cases, excluded = [], []
    for task in tasks:
        spec = by_key[task]
        for robot in ([spec["default_robot"]] if defaults else robots):
            twin = robot not in spec["robots"]
            if twin and not paired:
                excluded.append(dict(key=task, robot=robot, reason="requires_two_robots"))
                continue
            lane = "paired" if twin else "single"
            for seed in seeds:
                cases.append(dict(
                    id=f"{task}-{robot}-{lane}-{seed}", key=task, task=spec["task"],
                    name=spec["zh"], robot=robot, seed=seed, paired=twin,
                    spatial=(seed != 0 if spatial is None else spatial), lane=lane,
                    spec_sha256=spec["spec_sha256"],
                ))
    require(cases, "no eligible cases. Use --paired for two single-arm robots")
    plan = dict(format=PLAN, selection=selection, control_hz=50, physics_hz=2000,
                source_sha256=rubric_digest(), robot_sha256={r: robot_digest(r) for r in robots},
                excluded=excluded, cases=cases)
    plan["plan_sha256"] = fingerprint(plan)
    return plan


def verify_plan(plan):
    """Rebuild the complete grid, rejecting changed cases, filters, assets or source."""
    require(isinstance(plan, dict) and plan.get("format") == PLAN, "expected " + PLAN)
    rebuilt = build_plan(**plan["selection"])
    require(dumps(plan) == dumps(rebuilt), "plan, source code or registered assets changed")
    return rebuilt


def _label(ep):
    """Parse a native episode. Never infer identity from folder names."""
    key = ep["key"]
    robot = ep["identity"]["robot"]
    seed = _seed(ep["seed"])
    options = ep.get("setup_options") or {}
    require(isinstance(options, dict), "invalid setup options")
    paired = options.get("paired", False)
    spatial = options.get("spatial", False)
    require(type(paired) is bool and (spatial is None or type(spatial) is bool), "invalid setup flags")
    require(options.get("robot", robot) == robot, "setup and identity disagree")
    require(isinstance(key, str) and isinstance(robot, str), "invalid episode identity")
    lane = "paired" if paired else "single"
    return dict(id=f"{key}-{robot}-{lane}-{seed}", key=key, robot=robot, seed=seed,
                paired=paired, spatial=spatial, lane=lane)


def _native(path, destination):
    # The score command normally has no engine-local imports. Use the same
    # local source layout as 'milli scientific' only for actual re-evaluation.
    engine = str(ROOT / "engine")
    if engine not in sys.path:
        sys.path.append(engine)
    from engine.milli_scientific.workcells import cli
    with redirect_stdout(sys.stderr):
        if destination is None:
            return cli.existing(path)
        return cli.certify(path, Path(destination))


def _evidence(path, ep):
    names = ["episode.json", "episode.npz", "dense.npz", "measure.npz",
             "surfaces-50-0.1.json"]
    for name in ("engineering.json", "live.json", "controller.json"):
        if (path / name).exists():
            names.append(name)
    names.extend(c["file"] for c in ep["captures"])
    for folder in ("observations", "optics"):
        names.extend(f.relative_to(path).as_posix() for f in (path / folder).rglob("*")
                     if f.is_file())
    return {name: sha(local(path, name)) for name in names}


def _policy(path, ep, default_robot):
    """Label how commands were obtained. A declaration is not proof of autonomy."""
    reports = [name for name in ("live.json", "controller.json") if (path / name).is_file()]
    if not reports:
        if (path / "engineering.json").is_file():
            return "sdk", "engineering.json"
        return "unspecified", "no_controller"
    labels, provenance = set(), []
    robot = ep["identity"]["robot"]
    for name in reports:
        report = load(local(path, name))
        require(report["state"] == ep["state_hash"] and
                report.get("action", ep["action_hash"]) == ep["action_hash"],
                "controller belongs to a different episode")
        data = report["controller"]
        instruction = data.get("instruction", {})
        require(instruction.get("key", ep["key"]) == ep["key"] and
                instruction.get("robot", robot) == robot, "controller instruction mismatch")
        policy = data.get("policy")
        legacy = (policy is None and instruction.get("key") == ep["key"] and
                  instruction.get("robot") == robot == default_robot and
                  isinstance(data.get("events"), list))
        if legacy:
            policy = "native"
        elif policy is None:
            policy = "unspecified"
        require(policy in ("native", "joint_reference", "unspecified"), "unknown reference policy")
        require(policy != "native" or robot == default_robot,
                "only the registered default robot can declare the native controller")
        labels.add(policy)
        provenance.append(name + ("/legacy" if legacy else "/controller"))
    require(len(labels) == 1, "conflicting controller declarations")
    return labels.pop(), ",".join(provenance)


def review(path, destination=None, *, case=None):
    """Regrade one episode. A destination requests fresh native certification.

    Returns a machine-readable record plus the native measurements. No scores
    are derived from a user-supplied status, JSON certificate, or directory name.
    """
    path = Path(path).resolve()
    ep = load(local(path, "episode.json"))
    label = _label(ep)
    spec = domains.design(label["key"])
    require(spec["workcell"] == label["key"], "not a native workcell key")
    require(label["robot"] in domains.scientific_robots() and
            label["paired"] == (label["robot"] not in spec["robots"]),
            "ineligible robot/paired configuration")
    require(ep["observation_backend"] != "controls", "a replay is not a submitted episode")
    if case is not None:
        require(all(case[k] == v for k, v in label.items()), "episode differs from planned setup")
        require(ep["variant"] in ({}, None), "custom variant cannot enter a standard plan")
    identity = ep["identity"]
    require(identity["hz"] == 50 and identity["dt_ns"] == 500000, "unexpected integration clock")
    require(0 < ep["geometry"]["steps"] <= 240000, "outside the 120 s protocol budget")
    evidence = _evidence(path, ep)
    policy, policy_source = _policy(path, ep, spec["default_robot"])
    fresh = _native(path, destination)
    require(evidence == _evidence(path, ep), "evidence changed during evaluation")
    for key in ("key", "robot", "seed"):
        require(fresh.get(key, label[key]) == label[key], "native identity mismatch")
    require(fresh["model"] == identity["compiled"] and fresh["positions"] == ep["state_hash"]
            and fresh["action"] == ep["action_hash"] and fresh["steps"] == ep["geometry"]["steps"],
            "native result belongs to another episode")
    require(ep["geometry"]["valid"] is True and ep["mesh"]["valid"] is True,
            "invalid physical or mesh evidence")
    if destination is not None:
        require(fresh["coherent"] is True and fresh["mesh_hz"] == 2000 and fresh["exact_fields"] == 13,
                "incomplete native certification")
    grade, primary = fresh["evaluation"], fresh["measurement"]
    require(type(grade["pass_task"]) is bool and isinstance(grade["failures"], list)
            and grade["pass_task"] == (not grade["failures"]), "inconsistent task verdict")
    require(all(primary[k] == v for k, v in spec["spec"]["primary"].items()),
            "different design measurement or threshold")
    within = primary["within_bound"]
    value = primary["value"]
    expected = None if value is None else value <= primary["upper_inclusive"]
    require(within is expected, "inconsistent dimensional verdict")
    passed = grade["pass_task"] and within is True
    reasons = list(grade["failures"])
    if within is not True:
        reasons.append("measurement_missing" if within is None else "measurement_out_of_bound")
    row = dict(label, task=spec["task"], name=spec["zh"], protocol=VERSION,
               policy=policy, policy_source=policy_source,
               mode="certify" if destination is not None else "inspect",
               status="pass" if passed else "fail", failures=reasons,
               task_pass=grade["pass_task"], within_bound=within,
               value=value, unit=primary["unit"], limit=primary["upper_inclusive"],
               measurement=primary["label"], steps=fresh["steps"], model=fresh["model"],
               action=fresh["action"], positions=fresh["positions"],
               evidence_sha256=fingerprint(evidence), files=evidence, native=fresh)
    dumps(row)  # Reject non-finite or non-serializable verdicts before aggregation.
    return row


def _summary(rows, certified):
    counts = Counter(r["status"] for r in rows)
    n = len(rows)
    passed = counts["pass"]
    reviewed = passed + counts["fail"]
    complete = reviewed == n
    policies = {r["policy"] for r in rows if r["policy"] != "unassigned"}
    policy = "mixed" if len(policies) > 1 else next(iter(policies), "unassigned")
    certified = certified and policy != "mixed"
    return dict(policy=policy, planned=n, passed=passed, failed=counts["fail"], invalid=counts["invalid"],
                missing=counts["missing"], complete=complete,
                score_pct=round(100 * passed / n, 6) if certified and complete else None,
                lower_pct=round(100 * passed / n, 6) if certified else None,
                upper_pct=round(100 * (passed + n - reviewed) / n, 6) if certified else None)


def _groups(rows, fields, certified):
    groups = defaultdict(list)
    for r in rows:
        groups[tuple(r[f] for f in fields)].append(r)
    return [dict(zip(fields, key), **_summary(group, certified)) for key, group in groups.items()]


def aggregate(plan, rows, mode):
    """Retain every declared case, and never blend the paired and single tables."""
    require(mode in ("certify", "inspect"), "unknown review mode")
    require(len(rows) == len(plan["cases"]), "case count changed")
    for case, row in zip(plan["cases"], rows):
        require(all(row.get(k) == v for k, v in case.items()) and row["mode"] == mode and
                row["status"] in ("pass", "fail", "invalid", "missing"),
                "plan order, mode or verdict changed")
    rows = [dict(row, policy=row.get("policy", "unassigned")) for row in rows]
    tables = {}
    certified = mode == "certify"
    for lane in LANES:
        batch = [r for r in rows if r["lane"] == lane]
        if not batch:
            continue
        table = dict(coverage=_summary(batch, certified))
        for name, fields in (("by_policy", ("policy",)), ("by_robot_policy", ("robot", "policy")),
                             ("by_robot", ("robot",)), ("by_seed", ("seed",)),
                             ("by_task", ("key", "name")), ("by_robot_seed", ("robot", "seed")),
                             ("by_robot_task", ("robot", "key", "name"))):
            table[name] = _groups(batch, fields, certified)
        table["reasons"] = dict(Counter(f for r in batch for f in r["failures"]))
        tables[lane] = table
    return dict(format=REPORT, plan_sha256=plan["plan_sha256"], mode=mode,
                complete=all(t["coverage"]["complete"] for t in tables.values()),
                tables=tables, cases=rows, excluded=plan["excluded"])


def _one(job):
    case, path, destination = job
    mode = "inspect" if destination is None else "certify"
    try:
        return dict(case, **review(path, destination, case=case))
    except Exception as exc:
        # Native verifier rejects malformed archives and physical gate violations.
        # Neither condition can award points or shrink the score denominator.
        return dict(case, mode=mode, status="invalid", failures=["verification_error"],
                    error=f"{type(exc).__name__}: {exc}")


def evaluate(plan, runs, *, audit=None, jobs=1):
    """Check one tree of native episodes. If audit is given, replay into new folders."""
    plan = verify_plan(plan)
    runs = Path(runs).resolve()
    require(runs.is_dir(), "episode tree does not exist")
    require(type(jobs) is int and jobs >= 1, "jobs must be positive")
    mode = "inspect" if audit is None else "certify"
    if audit is not None:
        audit = Path(audit).resolve()
        require(not audit.is_relative_to(runs), "audit must be outside the source tree")
    expected = {r["id"] for r in plan["cases"]}
    found = {}
    for item in sorted(runs.rglob("episode.json")):
        ep = load(local(runs, item.relative_to(runs).as_posix()))
        if item.parent.name == "replay" and ep.get("observation_backend") == "controls":
            continue  # Native verifier output may be kept next to the source run.
        label = _label(ep)
        k = label["id"]
        require(k in expected, f"unplanned episode {k}: {item}")
        require(k not in found, f"duplicate episode {k}: {item}")
        found[k] = item.parent
    if audit is not None:
        audit.mkdir(parents=True, exist_ok=False)
    todo, rows = [], {}
    for case in plan["cases"]:
        k = case["id"]
        if k not in found:
            rows[k] = dict(case, status="missing", mode=mode, failures=["missing_episode"])
        else:
            todo.append((case, found[k], audit / k if audit is not None else None))

    def collect(result):
        for row in result:
            k = row["id"]
            row["source"] = found[k].relative_to(runs).as_posix()
            rows[k] = row

    if jobs == 1 or len(todo) < 2:
        collect(map(_one, todo))
    else:
        with ProcessPoolExecutor(max_workers=min(jobs, len(todo)),
                                 mp_context=multiprocessing.get_context("spawn")) as pool:
            collect(pool.map(_one, todo))
    # Prevent an in-place update during a long simulation audit from yielding
    # an apparently homogeneous cross-seed score.
    verify_plan(plan)
    return aggregate(plan, [rows[c["id"]] for c in plan["cases"]], mode)
