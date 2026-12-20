#!/usr/bin/env bash
# Fetch the pinned third-party source snapshots into third_party/src.
# (third_party/src is intentionally excluded from git; run this after cloning.)
# Then build them with: bash scripts/build_thirdparty.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/third_party/src"
mkdir -p "$SRC"

clone_tag() { # <dir> <url> <tag> [extra git clone args...]
  local dir="$1" url="$2" tag="$3"; shift 3
  if [ ! -d "$SRC/$dir" ]; then
    echo "[fetch] $dir ($tag)"
    git clone --depth 1 --branch "$tag" "$@" "$url" "$SRC/$dir"
  fi
}

clone_commit() { # <dir> <url> <commit>
  local dir="$1" url="$2" commit="$3"
  if [ ! -d "$SRC/$dir" ]; then
    echo "[fetch] $dir ($commit)"
    mkdir -p "$SRC/$dir"
    git -C "$SRC/$dir" init -q
    git -C "$SRC/$dir" remote add origin "$url"
    git -C "$SRC/$dir" fetch --depth 1 origin "$commit"
    git -C "$SRC/$dir" checkout -q FETCH_HEAD
  fi
}

# --- main third-party dependencies (same versions as docs/MIGRATION.md) ---
clone_tag eigen "https://gitlab.com/libeigen/eigen.git" "3.4.0"
clone_tag urdfdom_headers "https://github.com/ros/urdfdom_headers.git" "1.1.0"
clone_tag urdfdom "https://github.com/ros/urdfdom.git" "4.0.0"
clone_tag console_bridge "https://github.com/ros/console_bridge.git" "1.0.2"
clone_tag tinyxml2 "https://github.com/leethomason/tinyxml2.git" "9.0.0"
clone_tag assimp "https://github.com/assimp/assimp.git" "v5.2.2"
clone_tag coal "https://github.com/coal-library/coal.git" "v3.0.4" --recurse-submodules --shallow-submodules
clone_tag pinocchio "https://github.com/stack-of-tasks/pinocchio.git" "v4.1.0"
if [ -d "$SRC/pinocchio/.git" ] && [ ! -d "$SRC/pinocchio/cmake/base.cmake" ]; then
  git -C "$SRC/pinocchio" submodule update --init --depth 1 cmake
fi
clone_tag glfw "https://github.com/glfw/glfw.git" "3.4"
clone_tag mujoco "https://github.com/google-deepmind/mujoco.git" "4.2.0"
clone_commit qpOASES "https://github.com/coin-or/qpOASES.git" "268b2f2659604df27c82aa6e32aeddb8c1d5cc7f"
clone_commit blasfeo "https://github.com/giaf/blasfeo.git" "38f790e2d49bfe3321da78ab5eefcaf37c7e1ead"
clone_commit hpipm "https://github.com/giaf/hpipm.git" "196a8e6cbcb1378ce457003a3df5533cbb26d478"

# Boost 1.85.0 tarball (classic b2 build layout)
if [ ! -d "$SRC/boost_1_85_0" ]; then
  echo "[fetch] boost_1_85_0 (tarball)"
  tmp_tar="$SRC/boost_1_85_0.tar.bz2"
  curl -L -o "$tmp_tar" https://archives.boost.io/release/1.85.0/source/boost_1_85_0.tar.bz2
  tar xjf "$tmp_tar" -C "$SRC"
  rm -f "$tmp_tar"
fi

# --- MuJoCo 4.2.0 FetchContent dependency snapshots (pinned in MuJoCo's cmake) ---
MD="$SRC/mujoco_deps"
mkdir -p "$MD"
fetch_mj_dep() { # <name> <url> <commit>
  local name="$1" url="$2" commit="$3"
  if [ ! -d "$MD/$name" ]; then
    echo "[fetch] mujoco_deps/$name ($commit)"
    mkdir -p "$MD/$name"
    git -C "$MD/$name" init -q
    git -C "$MD/$name" remote add origin "$url"
    git -C "$MD/$name" fetch --depth 1 origin "$commit"
    git -C "$MD/$name" checkout -q FETCH_HEAD
  fi
}
fetch_mj_dep ccd            "https://github.com/danfis/libccd.git"             "7931e764a19ef6b21b443376c699bbc9c6d4fba8"
fetch_mj_dep lodepng        "https://github.com/lvandeve/lodepng.git"           "7b2893e35891c0c85bee5595caafaf3c2044b409"
fetch_mj_dep marchingcubecpp "https://github.com/aparis69/MarchingCubeCpp.git"  "f03a1b3ec29b1d7d865691ca8aea4f1eb2c2873d"
fetch_mj_dep miniz          "https://github.com/richgel999/miniz.git"           "77d0dce8627735138c51770d1799a1ef48f2117d"
fetch_mj_dep qhull          "https://github.com/qhull/qhull.git"                "d1c2fc0caa5f644f3a0f220290d4a868c68ed4f6"
fetch_mj_dep tinyobjloader  "https://github.com/tinyobjloader/tinyobjloader.git" "2945a967c5303b2c8c14174117c45f3302591150"
fetch_mj_dep tinyxml2       "https://github.com/leethomason/tinyxml2.git"       "e6caeae85799003f4ca74ff26ee16a789bc2af48"

echo "[fetch] done. Next: bash scripts/build_thirdparty.sh"
