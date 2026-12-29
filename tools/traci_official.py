"""Select SUMO 1.28 TextTest TraCI cases by their Python calls and compare all expected streams.

Run offline with SUMO_HOME set. Each runner gets a private directory and its original
arguments. Run one case at a time. Store failures, including missing output files.
"""
import argparse
import ast
import collections
import difflib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile

from gen_support import ROOT, traci_methods

DOMAINS = set(("simulation vehicle lane edge trafficlight person junction route vehicletype inductionloop lanearea "
               "multientryexit poi polygon gui busstop parkingarea chargingstation calibrator routeprobe "
               "variablespeedsign meandata rerouter overheadwire vehicletransformer").split())
CLIENT = set("start init connect switch getConnection isLoaded isLibsumo isLibtraci hasGUI StepListener addStepListener removeStepListener".split())


def path_parts(node):
    if isinstance(node, ast.Name):
        return [node.id]
    if isinstance(node, ast.Attribute):
        return path_parts(node.value) + [node.attr]
    return []


def calls(script):
    tree = ast.parse(script.read_text(encoding="utf8"))
    aliases = {"traci": ["traci"]}
    for n in ast.walk(tree):
        if isinstance(n, ast.Import):
            for a in n.names:
                if a.name == "traci":
                    aliases[a.asname or a.name] = ["traci"]
        elif isinstance(n, ast.ImportFrom) and n.module == "traci":
            for a in n.names:
                aliases[a.asname or a.name] = ["traci", a.name]
    for n in ast.walk(tree):
        if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name):
            parts = path_parts(n.value)
            if parts[:1] == ["traci"] and len(parts) == 2 and parts[1] in DOMAINS:
                aliases[n.targets[0].id] = parts
            if isinstance(n.value, ast.Call) and path_parts(n.value.func) in (["traci","getConnection"], ["traci","connect"]):
                aliases[n.targets[0].id] = ["traci"]
    result = set()
    wire = "".join((ROOT / "psim2" / f).read_text() for f in ("traci_domains.cpp", "traci_vehicle.cpp", "traci_stops.cpp"))
    for n in ast.walk(tree):
        if isinstance(n, ast.Attribute) and path_parts(n) == ["traci", "DOMAINS"]:
            result.add(("dynamic", "all TraCI domains"))
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute):
            method = n.func.attr
            if method in ("getParameter", "setParameter", "getParameterWithKey", "subscribeParameterWithKey",
                          "subscribeContext", "unsubscribeContext") and len(path_parts(n.func)) <= 2:
                result.add(("dynamic", method))
            if method == "subscribe":
                for arg in n.args:
                    for field in ast.walk(arg):
                        if isinstance(field, ast.Attribute) and field.attr.isupper() and "tc::" + field.attr not in wire:
                            result.add(("subscription", field.attr))
    for n in ast.walk(tree):
        if not isinstance(n, ast.Call):
            continue
        p = path_parts(n.func)
        if not p:
            continue
        p = aliases.get(p[0], [p[0]]) + p[1:]
        if len(p) >= 2 and p[-2] in DOMAINS:
            result.add((p[-2], p[-1]))
        elif len(p) == 2 and p[0] == "traci":
            result.add(("control", p[1]))
    return result


def config(paths):
    data = collections.defaultdict(list)
    for p in paths:
        if not p.is_file():
            continue
        section = ""
        for line in p.read_text().splitlines():
            line = line.strip()
            if line.startswith("["):
                section = line.strip("[]")
            elif line and not line.startswith("#") and ":" in line:
                key, value = line.split(":", 1)
                if value == "{CLEAR}":
                    data[section, key].clear()
                else:
                    data[section, key].append(value)
    return data


def case_files(tests, case):
    parents = list(reversed(case.relative_to(tests / "complex").parents))
    dirs = [tests / "complex" / p for p in parents] + [case]
    settings = config([tests / "config_all", *(d / "config.complex" for d in dirs)])
    args = []
    for d in dirs:
        f = d / "options.complex"
        if f.exists():
            for a in shlex.split(f.read_text(), comments=True):
                if a == "{CLEAR}":
                    args.clear()
                else:
                    args.append(a)
    script = next((a for a in args if a.endswith(".py")), None)
    if script:
        args.remove(script)
        # TextTest paths beginning in tests/ are rooted at the supplied
        # test suite, even when it was unpacked under a different name.
        ref = Path(script)
        candidate = tests.joinpath(*ref.parts[1:]) if ref.parts[:1] == ("tests",) else tests.parent / ref
        return (candidate if candidate.is_file() else None), args, settings, dirs
    return next((d / "runner.py" for d in reversed(dirs) if (d / "runner.py").exists()), None), args, settings, dirs


def normalize(text, key, settings, work):
    # Port/retry/timing and generated XML comment rules come from the suite configuration.
    text = text.replace(str(work), "<TEXTTEST_SANDBOX>")
    for rule in settings["run_dependent_text",key]:
        if "{LINES " in rule:
            pattern, count = rule.split("{LINES ", 1)
            text = re.sub(r"^.*" + pattern + r"[^\n]*(?:\n[^\n]*){" + str(int(count[:-1])-1) + "}", "", text, flags=re.M)
            continue
        if "{INTERNAL" in rule or rule == r"\r{REPLACE \n}":
            continue
        if "{[->]}" in rule or "{->}" in rule:
            inc = "{[->]}" in rule
            start, stop = rule.split("{[->]}" if inc else "{->}", 1)
            text = re.sub(start + r"[\s\S]*?" + (stop if inc else "(?=" + stop + ")"), "", text, flags=re.M)
        elif "{REPLACE " in rule:
            pattern, replacement = rule.split("{REPLACE ", 1)
            text = re.sub(pattern, replacement[:-1], text, flags=re.M)
        elif "{" not in rule:
            try:
                pat = re.compile(rule)
            except re.error:
                pat = re.compile(re.escape(rule))  # TextTest also accepts literal messages such as "***"
            text = "\n".join(l for l in text.splitlines() if not pat.search(l))
    lines = [l.rstrip() for l in text.splitlines() if l.strip()]
    for rule in settings["unordered_text", key]:
        pattern = re.compile(rule)
        selected = sorted(l for l in lines if pattern.search(l))
        lines = [l for l in lines if not pattern.search(l)] + selected
    return lines


def matches(expected, actual, tolerance):
    if expected == actual:
        return True
    if not tolerance or len(expected) != len(actual):
        return False
    number = re.compile(r"(?<![A-Za-z_])([-+]?[0-9]+(?:\.[0-9]*)?(?:[eE][-+]?[0-9]+)?)")
    for a, b in zip(expected, actual):
        x, y = number.split(a), number.split(b)
        if x[::2] != y[::2] or len(x) != len(y):
            return False
        if any(abs(float(i)-float(j)) > tolerance for i,j in zip(x[1::2], y[1::2])):
            return False
    return True


def execute(tests, case, script, args, settings, dirs, output, binary, timeout):
    name = case.relative_to(tests / "complex/traci").as_posix()
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        work = Path(tmp)
        for filename in settings["","copy_test_path"] + settings["","copy_test_path_merge"]:
            if "/" in filename or "$" in filename:
                continue
            for d in dirs:
                src = d / filename
                if src.is_dir():
                    shutil.copytree(src, work / filename, dirs_exist_ok=True)
                elif src.is_file():
                    shutil.copyfile(src, work / filename)
        shutil.copyfile(script, work / "runner.py")
        env = dict(os.environ, SUMO_BINARY=str(binary), PYTHONDONTWRITEBYTECODE="1",
                   TEXTTEST_HOME=str(tests), PYTHONUNBUFFERED="1")
        proc = subprocess.Popen([sys.executable, "-Wd", str(work / "runner.py"), *args], cwd=work,
                                env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True)
        timed_out = False
        try:
            stdout, stderr = proc.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
            os.killpg(proc.pid, signal.SIGKILL)
            stdout, stderr = proc.communicate()
        actual = {"output": stdout.decode(errors="replace"), "errors": stderr.decode(errors="replace")}
        errors = []
        warnings_only = True
        for key, paths in settings.items():
            group, field = key
            if group != "collate_file" or not (case / (field + ".complex")).exists():
                continue
            f = work / paths[-1]
            if not f.is_file():
                errors.append("missing " + paths[-1])
                warnings_only = False
            else:
                actual[field] = f.read_text(errors="replace")
        for field, txt in actual.items():
            f = case / (field + ".complex")
            expected = normalize(f.read_text(errors="replace") if f.is_file() else "", field, settings, work)
            got = normalize(txt, field, settings, work)
            if not matches(expected, got, float((settings["floating_point_tolerance", field] or [0])[-1])):
                cleaned = [line for line in got if not re.fullmatch(r"Warning: psim2 ignores --[^ ]+\.", line)]
                warnings_only = warnings_only and field == "errors" and expected == cleaned
                errors.append("\n".join(list(difflib.unified_diff(expected, got, field + ".complex", "actual", n=1))[:20]))
        diagnostics = [l for l in actual["errors"].splitlines() if "Error" in l or "Warning:" in l]
        return dict(case=name, passed=not (errors or proc.returncode or timed_out), code=proc.returncode,
                    timeout=timed_out, only_ignored_option_warnings=bool(errors and warnings_only and proc.returncode == 0), diagnostics=list(dict.fromkeys(diagnostics))[:6], diffs=errors)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("tests", type=Path, help="SUMO source tests directory containing complex/traci")
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--binary", type=Path, default=ROOT / "tools/psim2-sumo")
    p.add_argument("--timeout", type=int, default=10)
    p.add_argument("--list", action="store_true")
    p.add_argument("--case", help="only run case paths matching this regular expression")
    p.add_argument("--expect-count", type=int, help="require this many runnable cases after filtering")
    a = p.parse_args()
    tests, output = a.tests.resolve(), a.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    suite = tests / "complex/traci"
    support = traci_methods()
    support["control"].update(CLIENT)
    support["simulation"].add("step")  # Python client alias for the simulationStep control command
    support["trafficlight"].update(["Phase", "Logic"])
    names, skipped, selected = set(), {}, []
    for case in sorted({p.parent for p in suite.rglob("*.complex") if p.stem in ("output", "errors")}):
        script, args, settings, dirs = case_files(tests, case)
        name = case.relative_to(suite).as_posix()
        if not script:
            skipped[name] = ["missing runner"]
            continue
        names.add(script)
        used = calls(script)
        reasons = sorted(d + "." + m for d, m in used if m not in support.get(d, set()))
        if not used:
            reasons.append("no statically identifiable TraCI calls")
        if not any(k in used for k in (("control","start"), ("control","init"), ("control","connect"))):
            reasons.append("no identifiable client launch")
        if "parallelConnection" in name or "multipleConnections" in name or "multiClient" in name or "sumo-gui" in args or name.startswith("gui/"):
            reasons.append("requires multiple connections or GUI")
        if reasons:
            skipped[name] = reasons
        else:
            selected.append((case, script, args, settings, dirs))
    manifest = dict(scripts=len(list(suite.rglob("runner.py"))), referenced_scripts=len(names), excluded=skipped,
                    selected=[c.relative_to(suite).as_posix() for c, *_ in selected])
    (output / "selection.json").write_text(json.dumps(manifest, indent=2))
    if a.case:
        selected = [entry for entry in selected if re.search(a.case, entry[0].relative_to(suite).as_posix())]
    if a.expect_count is not None and len(selected) != a.expect_count:
        p.error(f"expected {a.expect_count} runnable cases, selected {len(selected)}")
    if a.list:
        print("\n".join(entry[0].relative_to(suite).as_posix() for entry in selected))
        return 0
    rows = []
    with (output / "results.jsonl").open("w") as receipt:
        for case, script, args, settings, dirs in selected:
            timeout = a.timeout
            if case.parent.name == "repeatedConnection":
                timeout = max(timeout, 60)  # twenty client/server restarts
            elif case.parent.name == "clientCloses":
                timeout = max(timeout, 30)  # six separately started servers
            if case.parent.name == "busySocket" and sys.platform == "darwin":
                # Six TCP attempts on a bound, unlistened wildcard port can each wait for the
                # kernel connection timeout on macOS, even after the simulator has exited.
                timeout = max(timeout, 90)
            row = execute(tests, case, script, args, settings, dirs, output, a.binary.resolve(), timeout)
            receipt.write(json.dumps(row) + "\n")
            receipt.flush()
            rows.append(row)
            print("PASS" if row["passed"] else "FAIL", row["case"], flush=True)
    matched = sum(r["passed"] for r in rows)
    print(matched, "/", len(rows), "matched all expected streams")
    return 0 if rows and matched == len(rows) else 1


if __name__ == "__main__":
    sys.exit(main())
