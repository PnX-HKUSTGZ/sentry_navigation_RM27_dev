#!/usr/bin/env bash
# A portable workspace for the field laptop. No simulator or recorded runs.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/../.."
name=sentry_navigation_RM27_real_slam
mkdir -p dist
tmp=$(mktemp -d "$PWD/dist/.export-XXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
core="../src/sentry_navigation"
if [[ -f shared/sentry_navigation/src/planner.cpp ]]; then core="shared/sentry_navigation"; fi
target="$tmp/$name"
mkdir -p "$target/shared/sentry_navigation/"{src,include/sentry}
cp -a real slam .gitignore COLCON_IGNORE src tests tools docs README.md SLAM.md "$target/"
cp "$core"/include/sentry/{common,correlation,crossing_queue,localizer,planner,scan_pair,world}.hpp "$target/shared/sentry_navigation/include/sentry/"
cp "$core/embed.cmake" "$target/shared/sentry_navigation/"
cp "$core"/src/{correlation.cpp,crossing_queue.cpp,localizer.cpp,planner.cpp,scan_pair.cpp,search.cu,upright.cpp,world.cpp} "$target/shared/sentry_navigation/src/"
tar --sort=name --owner=0 --group=0 --numeric-owner --mtime='2026-12-30 00:00:00 UTC' \
  --exclude='__pycache__' --exclude='*.pyc' --exclude='.pytest_cache' --exclude='.git' --exclude='.vscode' --exclude='.idea' \
  --exclude='*.log' --exclude='*.bag' --exclude='*.mcap' --exclude='*.db3' --exclude='*.jsonl' \
  --exclude='*.bak' --exclude='*.swp' --exclude='Log' --exclude='*.pcd' --exclude='*.npz' \
  -C "$tmp" -cf - "$name" | gzip -n > "$tmp/archive"
mv "$tmp/archive" "dist/$name.tar.gz"
cd dist
sha256sum "$name.tar.gz" > "$name.tar.gz.sha256"
sha256sum -c "$name.tar.gz.sha256"
ls -lh "$name.tar.gz"
