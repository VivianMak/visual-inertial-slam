#!/usr/bin/env bash
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$script_dir")"
cmake -S "$project_dir" -B "$project_dir/build-wsl" -DCMAKE_PREFIX_PATH="$HOME/.local"
cmake --build "$project_dir/build-wsl" --target slam -j2
exec "$project_dir/build-wsl/slam" "$@"
