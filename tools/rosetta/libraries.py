"""Prepare the Intel system libraries for a Pi that already runs pectin. See docs/rosetta.md."""
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "tools/prepare")]
import progress
import restore
from rosetta import adapt


def main():
    if len(sys.argv) != 3:
        sys.exit("Usage: python3 -B tools/rosetta/libraries.py IPSW OUTPUT")
    ipsw, output = map(Path, sys.argv[1:])
    usr = ROOT / "build/output/Library/Apple/usr"
    if not adapt.translators(usr):
        sys.exit("Build pectin with Rosetta first")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.mkdir()
    dyld = output / "System/Library/dyld"
    with tempfile.TemporaryDirectory(dir=output.parent) as directory:
        with zipfile.ZipFile(ipsw) as archive:
            manifest = restore.identity(archive.read("BuildManifest.plist"), "26B131")
            restore.unpack_system(archive, manifest, Path(directory))
            restore.unpack_intel(archive, manifest, Path(directory))
        with adapt.mounted(Path(directory) / "intel.raw") as intel, adapt.mounted(Path(directory) / "system.raw") as system:
            with progress.activity("Copying the Intel system libraries"):
                adapt.copy_libraries(intel, output)
            with progress.activity("Translating the Intel system libraries"):
                adapt.translate(intel / "System/Library/dyld", system, usr, Path(directory) / "translations")
        for translation in (Path(directory) / "translations").iterdir():
            translation.rename(dyld / translation.name)
    subprocess.run(["du", "-sh", output], check=True)


if __name__ == "__main__":
    main()
