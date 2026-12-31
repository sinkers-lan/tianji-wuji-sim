"""One-time per-user install of the six private, offline Tianji math modules."""
import argparse
from pathlib import Path
import tempfile
import zipfile

from coffee_joint_impedance import FORCE_HOME, FORCE_MODULES, verify_joint_force


def read_sources(source):
    if source.is_dir():
        files = {n: (source / (n + ".py")).read_bytes() for n in FORCE_MODULES}
    else:
        with zipfile.ZipFile(source) as archive:
            folders = {Path(p).parent for p in archive.namelist() if Path(p).name == "joint_force.py"}
            candidates = [p for p in folders if all((p / (n + ".py")).as_posix() in archive.namelist()
                                                    for n in FORCE_MODULES)]
            if len(candidates) != 1:
                raise ValueError("Supply the directory containing the six section 03 Python files")
            files = {n: archive.read((candidates[0] / (n + ".py")).as_posix()) for n in FORCE_MODULES}
    files = {n: data.replace(b"\r\n", b"\n") for n, data in files.items()}
    verify_joint_force(files)
    return files


def install(source, dest=FORCE_HOME):
    files = read_sources(source)
    if dest.exists():
        read_sources(dest)  # never overwrite a different controller
        return
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as folder:
        package = Path(folder) / dest.name
        package.mkdir()
        for name, code in files.items():
            (package / (name + ".py")).write_bytes(code)
        package.rename(dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Section 03 Python directory or original ZIP")
    install(parser.parse_args().source)
    print("Verified Tianji offline math modules in", FORCE_HOME)
