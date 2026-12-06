#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
output="$(realpath -m -- "${1:?Usage: build-docs.sh OUTPUT_DIRECTORY}")"
source_dir="$(mktemp -d)"
trap 'rm -rf -- "$source_dir"' EXIT

git -c advice.detachedHead=false clone --depth 1 --branch v0.25 \
    https://github.com/CopterExpress/clover.git "$source_dir"
cp "$repo_root/image_builder/docs/"{package.json,package-lock.json} "$source_dir/"
(
    cd "$source_dir"
    npm ci --ignore-scripts --no-audit --no-fund
    python3 "$repo_root/image_builder/docs/prepare.py" "$source_dir"
    ./node_modules/.bin/honkit build . "$output"
)
python3 "$repo_root/image_builder/docs/verify.py" "$output"
node "$repo_root/image_builder/docs/verify-search.cjs" "$output"
