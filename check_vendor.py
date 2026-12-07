"""Checks that vendor/ holds three.js exactly as npm publishes it. viewer.html embeds these files, so a file that differs from
the published one would go out with every release. Downloads the package from the npm registry, checks the tarball against
the integrity hash below and compares each file in vendor/ with its file in the package byte for byte.
Needs a network connection. Exits with status 1 if a file differs or vendor/ has a file this script does not check.

    python check_vendor.py
"""
import base64, hashlib, io, os, sys, tarfile, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE, VERSION = "three", "0.128.0"   # three.js r128
# The registry's integrity hash of that tarball (npm view three@0.128.0 dist.integrity). A published version never changes, so
# a tarball that does not match it is not the one npm published
INTEGRITY = "sha512-i0ap/E+OaSfzw7bD1TtYnPo3VEplkl70WX5fZqZnfZsE3k3aSFudqrrC9ldFZfYFkn1zwDmBcdGfiIm/hnbyZA=="
TARBALL = f"https://registry.npmjs.org/{PACKAGE}/-/{PACKAGE}-{VERSION}.tgz"
# File in vendor/ -> the file of the npm package it is a copy of
FILES = {"three.min.js": "build/three.min.js",
         "OrbitControls.js": "examples/js/controls/OrbitControls.js",
         "LICENSE-three.txt": "LICENSE"}


def main():
    vendor = os.path.join(HERE, "vendor")
    problems = [f"vendor/{name} is not checked against npm: add it to FILES in check_vendor.py"
                for name in sorted(set(os.listdir(vendor)) - set(FILES))]
    with urllib.request.urlopen(TARBALL, timeout=60) as r:
        tarball = r.read()
    algo, digest = INTEGRITY.split("-", 1)
    if base64.b64encode(hashlib.new(algo, tarball).digest()).decode() != digest:
        sys.exit(f"{TARBALL} does not match the integrity hash of {PACKAGE}@{VERSION} in check_vendor.py")
    with tarfile.open(fileobj=io.BytesIO(tarball)) as tar:
        for name, upstream in FILES.items():
            with open(os.path.join(vendor, name), "rb") as f:
                if f.read() != tar.extractfile(f"package/{upstream}").read():
                    problems.append(f"vendor/{name} is not {upstream} of {PACKAGE}@{VERSION} as npm publishes it")
    if problems:
        sys.exit("\n".join(problems))
    print(f"vendor/ is byte for byte {PACKAGE}@{VERSION} from npm: " + ", ".join(f"{n} = {u}" for n, u in FILES.items()))


if __name__ == "__main__":
    main()
