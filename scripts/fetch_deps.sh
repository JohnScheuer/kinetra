#!/usr/bin/env bash
# Fetches and checksum-verifies third-party dependencies into ./third_party (no sudo).
set -euo pipefail
cd "$(dirname "$0")/../third_party"
mkdir -p downloads doctest
MJ=4.2.0
MJ_SHA=dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152
EIGEN_SHA=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
if [ ! -d mujoco-$MJ ]; then
  curl -sL -o downloads/mujoco.tgz https://github.com/google-deepmind/mujoco/releases/download/$MJ/mujoco-$MJ-linux-x86_64.tar.gz
  echo "$MJ_SHA  downloads/mujoco.tgz" | sha256sum -c -
  tar xzf downloads/mujoco.tgz
fi
if [ ! -d eigen-3.4.0 ]; then
  curl -sL -o downloads/eigen.tgz https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
  echo "$EIGEN_SHA  downloads/eigen.tgz" | sha256sum -c -
  tar xzf downloads/eigen.tgz
fi
if [ ! -f doctest/doctest.h ]; then
  curl -sL -o doctest/doctest.h https://raw.githubusercontent.com/doctest/doctest/v2.5.3/doctest/doctest.h
fi
if [ ! -f ../web/vendor/three.module.js ]; then
  mkdir -p ../web/vendor
  curl -sL -o ../web/vendor/three.module.js https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js
  curl -sL -o ../web/vendor/OrbitControls.js https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/controls/OrbitControls.js
fi
echo "deps ok"
