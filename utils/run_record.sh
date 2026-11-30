#!/usr/bin/env bash
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$script_dir")"
recording="${1:-$project_dir/data/recording_20261116_112700/recording_2026-11-16_11-27-23}"
if (( $# )); then shift; fi
if [[ ! -d "$recording" ]]; then printf 'Recording directory not found: %s\n' "$recording" >&2; exit 1; fi
cmake -S "$project_dir" -B "$project_dir/build-wsl" -DCMAKE_PREFIX_PATH="$HOME/.local"
cmake --build "$project_dir/build-wsl" --target recording_cloudpeek -j2
exec "$project_dir/build-wsl/recording_cloudpeek" "$recording" "$@"
