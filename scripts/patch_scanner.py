import re
from pathlib import Path

Import("env")

project_dir = Path(env["PROJECT_DIR"])
src_dir = project_dir / "src"

def patch_scanner():
    target = src_dir / "modules" / "ble" / "scanner_detect.cpp"
    if not target.exists():
        matches = list(src_dir.rglob("scanner_detect.cpp"))
        target = matches[0] if matches else None

    if not target:
        print("[patch_scanner] WAARSCHUWING: scanner_detect.cpp niet gevonden")
        return

    original = target.read_text(encoding="utf-8", errors="ignore")
    updated, count = re.subn(
        r"\bmin\s*\(\s*availH\s*,\s*tftWidth\s*\)",
        "min((int)availH, (int)tftWidth)",
        original,
    )

    if count > 0 and updated != original:
        target.write_text(updated, encoding="utf-8")
        print(f"[patch_scanner] {count}x gepatcht in {target.relative_to(project_dir)}")
    else:
        print(f"[patch_scanner] Geen match (of al gepatcht) in {target.relative_to(project_dir)}")

patch_scanner()
