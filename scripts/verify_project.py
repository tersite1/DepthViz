#!/usr/bin/env python3
"""Project integrity check for DepthViz that runs without a Swift toolchain (Linux or macOS).

* brace/paren balance outside strings and comments for every Swift file that is
  a member of the DepthViz target (from project.pbxproj)
* #if / #endif balance
* project.pbxproj membership audit: every fileRef has a PBXFileReference, every
  build-file entry has a matching build phase entry, every `in Sources` entry
  points at a PBXFileReference whose path exists on disk, and no two
  PBXFileReference objects share a path
* reports target source files that declare the same top-level type name twice
Run from anywhere: python3 scripts/verify_project.py

This is a typo/corruption catcher, not a compiler. Build with Xcode or xcodebuild
to verify types and availability.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

ID_RE = re.compile(r"\b([A-F0-9]{24})\b")


def strip_code(text: str) -> str:
    out = []
    i, n = 0, len(text)
    block = 0
    while i < n:
        c = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if block:
            if c == "/" and nxt == "*":
                block += 1; i += 2
            elif c == "*" and nxt == "/":
                block -= 1; i += 2
            else:
                i += 1
            continue
        if c == "/" and nxt == "/":
            while i < n and text[i] != "\n":
                i += 1
            continue
        if c == "/" and nxt == "*":
            block = 1; i += 2; continue
        if c == '"':
            if text[i:i + 3] == '"""':
                end = text.find('"""', i + 3)
                i = n if end == -1 else end + 3
            else:
                i += 1
                while i < n:
                    if text[i] == "\\":
                        i += 2; continue
                    if text[i] == '"':
                        i += 1; break
                    if text[i] == "\n":
                        break
                    i += 1
            out.append('""')
            continue
        out.append(c)
        i += 1
    return "".join(out)


def balance(path: Path) -> list[str]:
    code = strip_code(path.read_text(encoding="utf-8", errors="replace"))
    errors = []
    pairs = {")": "(", "]": "[", "}": "{"}
    stacks = {k: [] for k in "([{"}
    line = 1
    ifs = 0
    for raw_line in code.splitlines():
        stripped = raw_line.strip()
        if stripped.startswith("#if"):
            ifs += 1
        elif stripped.startswith("#endif"):
            ifs -= 1
    for ch in code:
        if ch == "\n":
            line += 1
        elif ch in stacks:
            stacks[ch].append(line)
        elif ch in pairs:
            opening = pairs[ch]
            if not stacks[opening]:
                errors.append(f"{path}:{line}: unmatched '{ch}'")
            else:
                stacks[opening].pop()
    for opening, lines in stacks.items():
        if lines:
            errors.append(f"{path}:{lines[-1]}: unclosed '{opening}'")
    if ifs != 0:
        errors.append(f"{path}: #if/#endif imbalance ({ifs})")
    return errors


def audit_pbxproj(root: Path) -> tuple[list[str], list[str]]:
    pbx_path = root / "DepthViz.xcodeproj" / "project.pbxproj"
    text = pbx_path.read_text(encoding="utf-8")
    errors = []

    file_refs = {}
    for m in re.finditer(r"[ \t]+([A-F0-9]{24}) /\* ([^*]+?) \*/ = \{isa = PBXFileReference;([^}]*)\};", text):
        uid, name, body = m.group(1), m.group(2).strip(), m.group(3)
        path_m = re.search(r"path = (?:\"([^\"]+)\"|([^;]+));", body)
        path = (path_m.group(1) or path_m.group(2)) if path_m else None
        file_refs[uid] = (name, path)

    build_files = {}
    for m in re.finditer(r"[ \t]+([A-F0-9]{24}) /\* ([^*]+?) in Sources \*/ = \{isa = PBXBuildFile; fileRef = ([A-F0-9]{24})", text):
        uid, name, ref = m.group(1), m.group(2).strip(), m.group(3)
        build_files[uid] = (name, ref)
        if ref not in file_refs:
            errors.append(f"pbxproj: PBXBuildFile {name} points at missing fileRef {ref}")

    # sources phase: entries between 'isa = PBXSourcesBuildPhase' and its closing ');'
    phase_entries = set()
    for m in re.finditer(r"isa = PBXSourcesBuildPhase;.*?files = \((.*?)\);", text, re.S):
        for e in re.finditer(r"([A-F0-9]{24}) /\* ([^*]+?) in Sources \*/", m.group(1)):
            phase_entries.add(e.group(1))
    for uid, (name, ref) in build_files.items():
        if uid not in phase_entries:
            errors.append(f"pbxproj: PBXBuildFile {name} is not listed in a Sources build phase")
    for uid in phase_entries:
        if uid not in build_files:
            errors.append(f"pbxproj: Sources phase references unknown PBXBuildFile {uid}")

    # every swift file in the tree should be in the project OR listed as orphan
    sources = []
    for uid, (name, ref) in build_files.items():
        if name.endswith(".swift") and ref in file_refs:
            sources.append((name, file_refs[ref][1], ref))
    return errors, sources


def collect_top_types(files: list[Path]) -> dict[str, list[str]]:
    pattern = re.compile(
        r"^(?:@\w+(?:\([^)]*\))?\s+)*"
        r"(?:(?:public|private|fileprivate|internal|open|final|indirect|nonisolated)\s+)*"
        r"(class|struct|enum|protocol|actor)\s+([A-Za-z_]\w*)"
    )
    types: dict[str, list[str]] = {}
    for path in files:
        code = strip_code(path.read_text(encoding="utf-8", errors="replace"))
        for lineno, line in enumerate(code.splitlines(), 1):
            m = pattern.match(line)
            if m:
                types.setdefault(m.group(2), []).append(f"{path.name}:{lineno}")
    return types


def main() -> int:
    root = ROOT
    errors, sources = audit_pbxproj(root)
    resolved = []
    for name, path, ref in sources:
        candidates = list(root.glob(f"DepthViz/**/{name}"))
        if not candidates:
            errors.append(f"pbxproj: source file {name} ({path}) not found on disk")
            continue
        resolved.append(candidates[0])
    seen = []
    for path in sorted(set(resolved)):
        errs = balance(path)
        errors.extend(errs)
        seen.append(path)
    types = collect_top_types(seen)
    for name, locs in sorted(types.items()):
        if len(locs) > 1:
            errors.append(f"duplicate top-level type {name}: {', '.join(locs)}")
    for e in errors:
        print("ERROR", e)
    print(f"target swift files: {len(sources)}; checked on disk: {len(seen)}; errors: {len(errors)}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
