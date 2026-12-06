"""Refresh the implementation snapshot in phase4-package/src/ from the repository's bteleop/ folder.

    python tools/sync_src.py

Copies bteleop/ (source, tests, tools, docs/studies, README, pyproject) to src/bteleop/, without caches or run outputs,
and writes src/SNAPSHOT.md with the revision it was taken from. Only src/bteleop/ is ever deleted (and recreated).
Run it, then `make assets` if the studies changed, and commit.
"""
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC, DST = ROOT.parent / "bteleop", ROOT / "src" / "bteleop"
IGNORE = shutil.ignore_patterns("__pycache__", "*.egg-info", ".pytest_cache", ".venv", "*.pyc")


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT.parent, text=True).strip()


def main():
    assert DST.parent == ROOT / "src" and DST.name == "bteleop", DST       # the only directory this script deletes
    if DST.exists():
        shutil.rmtree(DST)
    shutil.copytree(SRC, DST, ignore=IGNORE)
    for p in (DST / "results").glob("*"):                                    # keep the folder, drop run outputs
        if p.name != ".gitkeep":
            shutil.rmtree(p) if p.is_dir() else p.unlink()
    rev = git("log", "-1", "--format=%h %s", "--", "bteleop")
    dirty = bool(git("status", "--porcelain", "--", "bteleop"))
    (ROOT / "src" / "SNAPSHOT.md").write_text(
        "# Snapshot\n\n"
        f"`src/bteleop/` is a copy of the repository's `bteleop/` folder at its last commit: `{rev}`"
        f"{' (plus uncommitted changes at the time of copying)' if dirty else ''}.\n\n"
        "The original stays the place to develop; refresh this copy with `python tools/sync_src.py` "
        "(or `make sync-src` in `phase4-package/`).\n", encoding="utf-8")
    print("copied", SRC, "->", DST, "| source revision:", rev, "| uncommitted changes:", dirty)


if __name__ == "__main__":
    main()
