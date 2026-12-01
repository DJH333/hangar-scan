"""Rule 07 / Rule 08 guard: the pipeline must not touch object geometry or true poses.

Static checks (run with `python -m pytest tests/` or `python tests/test_isolation.py`):
  1. No module in hangarscan/autonomy/ imports the simulator (hangarscan.sim) or
     the scorer (hangarscan.eval).
  2. The only modules that load an STL other than the hangar are
     sim/truth.py (ray casting + collision audit) and eval/score.py (scoring).
  3. In run.py, the object path is passed only to TruthScene.
"""
import ast
import os
import re

ROOT = os.path.join(os.path.dirname(__file__), "..", "hangarscan")


def _py(dirpath):
    for d, _, fs in os.walk(dirpath):
        for f in fs:
            if f.endswith(".py"):
                yield os.path.join(d, f)


def test_autonomy_does_not_import_simulator_or_scorer():
    for p in _py(os.path.join(ROOT, "autonomy")):
        tree = ast.parse(open(p).read())
        for node in ast.walk(tree):
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                mod = getattr(node, "module", "") or ""
                names = [a.name for a in node.names]
                bad = ("sim" in mod.split(".")) or ("eval" in mod.split(".")) or \
                      any(n.startswith("hangarscan.sim") or n.startswith("hangarscan.eval") for n in names)
                assert not bad, f"{p} imports {mod or names}"


def test_only_truth_and_scorer_load_meshes():
    allowed = {os.path.normpath(os.path.join(ROOT, "sim", "truth.py")),
               os.path.normpath(os.path.join(ROOT, "eval", "score.py")),
               os.path.normpath(os.path.join(ROOT, "autonomy", "hangar_map.py"))}  # hangar STL only
    for p in _py(ROOT):
        src = open(p).read()
        if re.search(r"trimesh\.load\(", src):
            assert os.path.normpath(p) in allowed, f"{p} loads a mesh"


def test_object_path_only_reaches_truthscene():
    src = open(os.path.join(ROOT, "run.py")).read()
    uses = [m.start() for m in re.finditer(r"\bobject_stl\b", src)]
    lines = [src[:u].count("\n") + 1 for u in uses]
    text = src.splitlines()
    for ln in lines:
        line = text[ln - 1]
        assert ("def __init__" in line) or ("TruthScene(" in line) or ("Run(" in line), \
            f"run.py line {ln} uses object_stl: {line.strip()}"


if __name__ == "__main__":
    test_autonomy_does_not_import_simulator_or_scorer()
    test_only_truth_and_scorer_load_meshes()
    test_object_path_only_reaches_truthscene()
    print("isolation tests passed")
