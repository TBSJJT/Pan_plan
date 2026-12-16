#!/usr/bin/env bash
# Run in WSL Ubuntu 22.04. Uses the external USB Camera via DirectShow.
set -eo pipefail
cd "$HOME/projects/Pan_plan"
source tools/p1/env.sh
export OPENCV_FOR_THREADS_NUM=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec python3 -u tools/p1/overhead_preview.py "$@"
