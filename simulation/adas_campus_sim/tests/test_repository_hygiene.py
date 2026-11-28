"""Repository hygiene guards added during the GitHub migration (run: python -m pytest tests).

* every third-party Python import in a ROS package is declared in its package.xml
  (otherwise `rosdep install` on a clean machine misses it);
* committed text files contain no machine-specific absolute home paths.
"""
import ast
import re
import subprocess
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[1]
SRC = WS / "src"

# Python module -> rosdep key. Modules provided by the build tooling or optional pip installs are exempt.
ROSDEP = {"numpy": "python3-numpy", "yaml": "python3-yaml", "cv2": "python3-opencv", "pytest": "python3-pytest"}
EXEMPT = {"setuptools", "ultralytics"}   # setuptools: ament_python build tooling; ultralytics: optional, imported lazily


def _third_party_imports(pkg: Path) -> set[str]:
    used = set()
    for py in pkg.rglob("*.py"):
        for node in ast.walk(ast.parse(py.read_text(), filename=str(py))):
            if isinstance(node, ast.Import):
                mods = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
                mods = [node.module]
            else:
                continue
            for m in mods:
                top = m.split(".")[0]
                if top not in sys.stdlib_module_names and not top.startswith("adas_") and top not in EXEMPT:
                    used.add(top)
    return used


def test_python_imports_are_declared_in_package_xml():
    problems = {}
    for pkg in sorted(p for p in SRC.iterdir() if (p / "package.xml").exists()):
        deps = set(re.findall(r"<(?:exec_|test_|build_)?depend>([^<]+)</", (pkg / "package.xml").read_text()))
        missing = sorted(m for m in _third_party_imports(pkg) if ROSDEP.get(m, m) not in deps)
        if missing:
            problems[pkg.name] = missing
    assert not problems, f"undeclared dependencies: {problems}"


def _committable_files() -> list[Path]:
    """Files git would commit (tracked + untracked-not-ignored). Falls back to a filtered walk without git."""
    try:
        out = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z", "."],
                             cwd=WS, check=True, capture_output=True).stdout.decode()
        return [WS / f for f in out.split("\0") if f and (WS / f).is_file()]
    except (OSError, subprocess.CalledProcessError):
        skip = {"build", "install", "log", "logs", ".git", "__pycache__", ".pytest_cache"}
        return [f for f in WS.rglob("*") if f.is_file() and not skip & set(f.relative_to(WS).parts)]


def test_no_machine_specific_absolute_paths_committed():
    pattern = re.compile(r"(/Users/[A-Za-z0-9_.-]+/|/home/[A-Za-z0-9_.-]+/|[A-Z]:[\\/]Users[\\/])")
    offenders = []
    for f in _committable_files():
        if f.suffix.lower() in {".pt", ".png", ".jpg", ".pgm", ".pyc"} or f.name == "test_repository_hygiene.py":
            continue
        try:
            text = f.read_text()
        except UnicodeDecodeError:
            continue
        if pattern.search(text):
            offenders.append(str(f.relative_to(WS)))
    assert not offenders, f"absolute home paths found in: {offenders}"


def test_cmake_installed_directories_contain_committed_files():
    """Regression (found by CI): an empty, untracked `config/` dir existed locally but not in a fresh
    checkout, so `install(DIRECTORY ...)` failed on Ubuntu. Every installed directory must contain
    committable files."""
    committable = {str(f.relative_to(WS)) for f in _committable_files()}
    problems = []
    for cm in SRC.glob("*/CMakeLists.txt"):
        pkg = cm.parent
        for args in re.findall(r"install\(\s*DIRECTORY\s+(.*?)\s+DESTINATION", cm.read_text(), re.S):
            for d in args.split():
                d = d.replace("${WS_ROOT}", str(WS)).replace("${CMAKE_CURRENT_SOURCE_DIR}", str(pkg)).rstrip("/")
                path = Path(d) if Path(d).is_absolute() else pkg / d
                path = path.resolve()
                rel = str(path.relative_to(WS)) if path.is_relative_to(WS) else str(path)
                if not any(c == rel or c.startswith(rel + "/") for c in committable):
                    problems.append(f"{cm.relative_to(WS)}: {d}")
    assert not problems, f"installed directories with no committed files: {problems}"
