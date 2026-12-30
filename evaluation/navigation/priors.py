"""Named drawing and survey generations shared by all evaluation entry points."""

from pathlib import Path

WORK = Path(__file__).resolve().parents[2] / ".work"


def names(work=WORK, *, reference=False):
    saved = sorted(p.name for pattern in ("learned-*", "slam-*") for p in work.glob(pattern) if p.is_dir()
                   and not p.is_symlink() and (p/"terrain.json").is_file())
    return (["map"] if reference else []) + ["coarse", "drawing", "adapted", "updated", *saved]


def default_prior(survey, work=WORK):
    """Ideal geometry requires an explicit comparator request."""
    if not survey:
        for key in ("updated", "adapted"):
            if (work/key/"terrain.json").is_file():
                return key
    return "drawing" if (work/"drawing"/"terrain.json").is_file() else "coarse"
