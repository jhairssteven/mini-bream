#!/usr/bin/env bash
# MPC Python packages for molo_wpt_follower (H0 boat experiments).
# Baked into images via install_ros2_ws_deps.sh; this file can also be run standalone.
set -euo pipefail

install_mpc_python_deps() {
  # Ubuntu 22.04 ships SciPy 1.8, built for NumPy 1.x (needs numpy<1.25).
  # An unpinned matplotlib install otherwise upgrades NumPy to 2.x and the
  # apt SciPy extension fails to import (_ARRAY_API / numpy.core.multiarray).
  # matplotlib 3.10 (newest on Python 3.10) needs numpy>=1.23, so stay on 1.24.
  pip3 install --no-cache-dir 'numpy>=1.23,<1.25' utm 'transforms3d>=0.4.2' osqp scipy matplotlib \
    'git+https://github.com/rdesc/pydubins.git@58c4b68d9ddf972dfd32afea295c3195da648cf2'
  python3 -c '
import dubins, osqp, scipy, numpy, matplotlib, utm, transforms3d
assert numpy.__version__.startswith("1.24."), numpy.__version__
print("mpc deps ok (numpy", numpy.__version__ + ")")
'
}

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  apt-get update
  apt-get install -y --no-install-recommends gcc g++ git python3-pip
  rm -rf /var/lib/apt/lists/*
  install_mpc_python_deps
fi
