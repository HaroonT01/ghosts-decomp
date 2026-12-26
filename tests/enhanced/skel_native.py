"""Check the enhanced skeleton walk against a separately compiled faithful object."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    root = Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "skel"
        obj = Path(tmp) / "reference.o"
        extra = list(sys.argv[1:])
        driver = "tests/enhanced/skel_native.cpp"
        if "--guard" in extra:
            extra.remove("--guard")
            driver = "tests/enhanced/skel_guard.cpp"
        flags = [os.environ.get("CXX", "g++"), "-std=c++17", "-O2", "-ffp-contract=off",
                 "-fno-strict-aliasing", "-fwrapv", "-I.", "-Ienhanced/include", "-Iinclude", *extra]
        subprocess.run([*flags, "-DCalcSkelNonRootBones=Original",
                        "-DCalcSkelRootBonesNoParentOrDuplicate=RootOriginal", "-c", "src/xanim/dobj_skel.cpp",
                        "-o", obj], cwd=root, check=True)
        subprocess.run([*flags, driver, obj, "-o", exe], cwd=root, check=True)
        return subprocess.run([exe]).returncode


if __name__ == "__main__":
    sys.exit(main())
