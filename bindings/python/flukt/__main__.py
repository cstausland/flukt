"""python -m flukt: helpers that come with the Python package.

    python -m flukt examples [folder]   copies the examples into a folder (default: flukt_examples)
    python -m flukt skill               prints the skill for AI agents (SKILL.md)
    python -m flukt skill --zip <file>  writes the skill into a zip, to upload it (as on claude.ai)
    python -m flukt version             prints the version

The command-line program that runs configurations is `flukt` (flukt run, flukt check, ...),
installed with the package; `flukt-mcp` is the MCP server for AI agents (pip install
"flukt[mcp]"; docs/agents.md).
"""

import pathlib
import shutil
import sys
import zipfile

import flukt


def skill_file():
    """The skill for AI agents that comes with this version of the package."""
    return pathlib.Path(flukt.__file__).resolve().parent / "skill" / "SKILL.md"


def main(argv):
    if len(argv) >= 1 and argv[0] == "examples" and len(argv) <= 2:
        target = argv[1] if len(argv) == 2 else "flukt_examples"
        shutil.copytree(flukt.example(), target, dirs_exist_ok=True,
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        print(f"copied the examples into {target}; try: flukt run {target}/flat_earth_rocket.jsonc")
        return 0
    if argv == ["skill"]:
        sys.stdout.write(skill_file().read_text(encoding="utf-8"))
        return 0
    if len(argv) == 3 and argv[:2] == ["skill", "--zip"]:
        # A folder named after the skill, with SKILL.md in it.
        with zipfile.ZipFile(argv[2], "w", zipfile.ZIP_DEFLATED) as z:
            z.writestr("flukt/SKILL.md", skill_file().read_text(encoding="utf-8"))
        print(f"wrote the skill into {argv[2]}")
        return 0
    if argv == ["version"]:
        print(f"{flukt.__version__} ({flukt.git_revision})")
        return 0
    print(__doc__)
    return 0 if argv in ([], ["help"], ["--help"], ["-h"]) else 64


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
