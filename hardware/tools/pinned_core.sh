#!/usr/bin/env bash
# Populate the standalone field layout from the pinned release when
# simulation development has diverged from the field manifest.
set -euo pipefail
cd "$(dirname "$0")/.."
manifest="$PWD/src/sentry_real/core/V313.sha256"
if [[ -d shared/sentry_navigation ]]; then
  (cd shared/sentry_navigation && sha256sum --strict --quiet -c "$manifest")
  exit 0
fi
# Public V313 snapshot and its development equivalent share this manifest.
base=5a59f7a589897a837572d6be08224aca91425eaf
if ! git cat-file -e "$base^{commit}" 2>/dev/null; then
  base=844c438
  if ! git cat-file -e "$base^{commit}" 2>/dev/null; then
    echo "缺少 V313 历史。浅克隆请先执行 git fetch --unshallow，或使用完整克隆。" >&2
    exit 1
  fi
fi
mkdir -p shared
tmp=$(mktemp -d shared/.pin-XXXXXXXX)
trap 'rm -rf -- "$tmp"' EXIT
while read -r digest path; do
  mkdir -p "$tmp/$(dirname "$path")"
  git show "$base:src/sentry_navigation/$path" >"$tmp/$path"
done <"$manifest"
(cd "$tmp" && sha256sum --strict --quiet -c "$manifest")
mv -T "$tmp" shared/sentry_navigation
