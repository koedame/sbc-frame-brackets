"""Checks that vendor/ holds three.js exactly as npm publishes it. viewer.html embeds these files, so a file that differs from
the published one would go out with every release. Downloads the package from the npm registry, checks the tarball against
the integrity hash the registry gives for it, and compares each file in vendor/ with its file in the package byte for byte.
Needs a network connection. Exits with status 1 if a file differs or vendor/ has a file this script does not check.

    python check_vendor.py
"""
import base64, hashlib, io, json, os, sys, tarfile, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE, VERSION = "three", "0.128.0"   # three.js r128
# File in vendor/ -> the file of the npm package it is a copy of
FILES = {"three.min.js": "build/three.min.js",
         "OrbitControls.js": "examples/js/controls/OrbitControls.js",
         "LICENSE-three.txt": "LICENSE"}


def fetch(url):
    with urllib.request.urlopen(url, timeout=60) as r:
        return r.read()


def main():
    vendor = os.path.join(HERE, "vendor")
    problems = [f"vendor/{name} is not checked against npm: add it to FILES in check_vendor.py"
                for name in sorted(set(os.listdir(vendor)) - set(FILES))]
    dist = json.loads(fetch(f"https://registry.npmjs.org/{PACKAGE}/{VERSION}"))["dist"]
    tarball = fetch(dist["tarball"])
    algo, digest = dist["integrity"].split("-", 1)
    if base64.b64encode(hashlib.new(algo, tarball).digest()).decode() != digest:
        sys.exit(f"{dist['tarball']} does not match the integrity hash the registry gives for {PACKAGE}@{VERSION}")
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
