"""python -m flukt: helpers that come with the Python package.

    python -m flukt examples [folder]   copies the examples into a folder (default: flukt_examples)
    python -m flukt version             prints the version

The command-line program that runs configurations is `flukt` (flukt run, flukt check, ...),
installed with the package.
"""

import shutil
import sys

import flukt


def main(argv):
    if len(argv) >= 1 and argv[0] == "examples" and len(argv) <= 2:
        target = argv[1] if len(argv) == 2 else "flukt_examples"
        shutil.copytree(flukt.example(), target, dirs_exist_ok=True,
                        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        print(f"copied the examples into {target}; try: flukt run {target}/flat_earth_rocket.jsonc")
        return 0
    if argv == ["version"]:
        print(f"{flukt.__version__} ({flukt.git_revision})")
        return 0
    print(__doc__)
    return 0 if argv in ([], ["help"], ["--help"], ["-h"]) else 64


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
