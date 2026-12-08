#!/usr/bin/env bash
# Fetch the pinned reference sources into $MJF_CACHE (default .cache/):
#   mj_assembly at the pinned commit, its Python environment and its pinned NIST/Panda assets;
#   Eigen at the pinned tarball digest.
# Refuses a checkout at any other commit or with tracked changes. Idempotent.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
CACHE=${MJF_CACHE:-$ROOT/.cache}
pin() { python3 -c "import json,sys;d=json.load(open('$ROOT/reference/pin.json'));print(d$1)"; }
# MJF_ASSEMBLY_URL overrides the clone source (e.g. a git bundle on a host without GitHub
# access); the pinned commit is still required.
ASM_URL=${MJF_ASSEMBLY_URL:-$(pin "['mj_assembly']['url']")}
ASM_COMMIT=$(pin "['mj_assembly']['commit']")
EIGEN_URL=$(pin "['eigen']['url']")
EIGEN_SHA=$(pin "['eigen']['sha256']")
EIGEN_VERSION=$(pin "['eigen']['version']")
mkdir -p "$CACHE"

ASM=$CACHE/mj_assembly
if [ ! -d "$ASM/.git" ]; then
  git clone --quiet "$ASM_URL" "$ASM"
fi
if [ "$(git -C "$ASM" rev-parse HEAD)" != "$ASM_COMMIT" ]; then
  git -C "$ASM" fetch --quiet origin
  git -C "$ASM" checkout --quiet --detach "$ASM_COMMIT"
fi
if [ "$(git -C "$ASM" rev-parse HEAD)" != "$ASM_COMMIT" ] ||
   [ -n "$(git -C "$ASM" status --porcelain --untracked-files=no)" ]; then
  echo "mj_assembly at $ASM is not a clean checkout of $ASM_COMMIT" >&2
  exit 1
fi
(cd "$ASM" && uv sync --quiet --frozen --group assets)
# The upstream USDs and the Panda are digest-pinned downloads. assets/nist.json is derived from
# them, and the derivation is platform-dependent (pin.json, nist_json_note): it is pinned by
# digest, derived here or supplied as MJF_NIST_JSON, and refused on any other digest.
NIST_SHA=$(pin "['mj_assembly']['nist_json_sha256']")
sha() { python3 -c "import hashlib,sys;print(hashlib.sha256(open(sys.argv[1],'rb').read()).hexdigest())" "$1"; }
if [ ! -f "$ASM/assets/nist.json" ]; then
  if [ -n "${MJF_NIST_JSON:-}" ]; then
    (cd "$ASM" && uv run --frozen --group assets python -c \
      "import nist_assets as n; n.fetch(); n.fetch_panda()")
    cp "$MJF_NIST_JSON" "$ASM/assets/nist.json.part"
    mv "$ASM/assets/nist.json.part" "$ASM/assets/nist.json"
  else
    (cd "$ASM" && uv run --frozen --group assets python nist_assets.py)
  fi
fi
got=$(sha "$ASM/assets/nist.json")
if [ "$got" != "$NIST_SHA" ]; then
  echo "assets/nist.json digest $got, pinned $NIST_SHA (see reference/pin.json)" >&2
  exit 1
fi

EIGEN=$CACHE/eigen-$EIGEN_VERSION
if [ ! -f "$EIGEN/Eigen/Dense" ]; then
  tarball=$CACHE/eigen-$EIGEN_VERSION.tar.gz
  if [ ! -f "$tarball" ]; then
    curl -fsSL -o "$tarball.part" "$EIGEN_URL"
    mv "$tarball.part" "$tarball"
  fi
  got=$(sha "$tarball")
  if [ "$got" != "$EIGEN_SHA" ]; then
    echo "Eigen tarball digest $got, pinned $EIGEN_SHA" >&2
    exit 1
  fi
  tar -xzf "$tarball" -C "$CACHE"
fi
echo "mj_assembly $ASM_COMMIT at $ASM; Eigen $EIGEN_VERSION at $EIGEN"
