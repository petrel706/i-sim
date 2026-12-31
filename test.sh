#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh"
cd "$root"
.venv/bin/python -m pip --no-cache-dir check
exec .venv/bin/python -m tests.smoke "$@"
