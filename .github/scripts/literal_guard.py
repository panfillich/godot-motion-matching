#!/usr/bin/env python3
"""Fork CI literal guard (change `dehardcode-addon-names`, design D3).

Fails when a project-convention scene-name or role-name literal appears in
`src/` outside the explicit allowlist file
(`.github/literal-guard-allowlist.txt`, initially empty). Phase 1 bans the
scene-name literal; phase 2 (`bake-clip-roles`, TD_0014) adds the role-name
literals because clip roles are authored data, never compiled-in names.
"""

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "src"
ALLOWLIST_PATH = ROOT / ".github" / "literal-guard-allowlist.txt"
BANNED_LITERALS = (
    '"MotionMatching"',
    '"idle"',
    '"start"',
    '"stop"',
    '"turn"',
    '"pivot"',
    '"spin"',
    '"reface"',
    '"gait"',
)
SOURCE_SUFFIXES = {".c", ".cc", ".cpp", ".h", ".hpp"}


def load_allowlist() -> set[str]:
    allowed: set[str] = set()
    if not ALLOWLIST_PATH.exists():
        return allowed
    for raw_line in ALLOWLIST_PATH.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        allowed.add(line.replace("\\", "/"))
    return allowed


def main() -> int:
    allowed = load_allowlist()
    violations: list[str] = []
    for path in sorted(SRC_DIR.rglob("*")):
        if not path.is_file() or path.suffix not in SOURCE_SUFFIXES:
            continue
        relative = path.relative_to(ROOT).as_posix()
        if relative in allowed:
            continue
        for line_number, line in enumerate(
            path.read_text(encoding="utf-8", errors="replace").splitlines(), start=1
        ):
            for literal in BANNED_LITERALS:
                if literal in line:
                    violations.append(f"{relative}:{line_number}: banned literal {literal}: {line.strip()}")
    if violations:
        for violation in violations:
            print(f"literal guard: FAIL: {violation}", file=sys.stderr)
        return 1
    print("literal guard: OK (no banned scene-name or role-name literals in src/)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
