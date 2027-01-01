#!/usr/bin/env bash
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

tag=$(python3 - <<'PY'
import re
import tomllib
from pathlib import Path

def read(path):
    return tomllib.loads(Path(path).read_text(encoding="utf-8"))

ws = read("Cargo.toml")["workspace"]
version = ws["package"]["version"]
hc = ws["metadata"]["hc"]
if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+(?:-[0-9A-Za-z.-]+)?", version):
    raise SystemExit(f"Invalid release version: {version}")
release, _, stage = version.partition("-")
if release != hc["release"] or (stage or "stable") != hc["stage"]:
    raise SystemExit("Check workspace.metadata.hc release and stage")

locked = {p["name"]: p["version"] for p in read("Cargo.lock")["package"]
          if "source" not in p}
for member in ws["members"]:
    for manifest in Path(".").glob(member + "/Cargo.toml"):
        package = read(manifest)["package"]
        if package["version"] != {"workspace": True}:
            raise SystemExit(f"{manifest}: expected version.workspace = true")
        if locked.get(package["name"]) != version:
            raise SystemExit(f"{manifest}: refresh Cargo.lock for {version}")
print("v" + version)
PY
)

git check-ref-format "refs/tags/$tag"
if [[ ${1:-} == --check ]]; then
    echo "$tag"
    exit 0
fi
if [[ ${1:-} != --push ]]; then
    echo "Usage: $0 --check | --push" >&2
    exit 2
fi

git diff --quiet HEAD -- || { echo "Commit tracked changes first" >&2; exit 1; }
head=$(git rev-parse HEAD)
main=$(git ls-remote --exit-code origin refs/heads/main | cut -f1)
[[ "$head" == "$main" ]] || { echo "HEAD must match origin/main" >&2; exit 1; }
existing=$(git ls-remote --refs origin "refs/tags/$tag")
if [[ -n "$existing" ]]; then
    echo "Keeping existing tag: $existing"
    exit 0
fi
git push origin "$head:refs/tags/$tag"
