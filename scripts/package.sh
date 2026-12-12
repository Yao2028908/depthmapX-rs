#!/usr/bin/env bash
# Build the release binaries and stage them into dist/ as a tar.gz archive.
#
# usage: scripts/package.sh [label] [target]
#
#   label   platform label used in the archive name (default: os-arch)
#   target  rust target triple; empty means the host default target
#
# environment:
#   DMX_CLI_ONLY=1    ship only the dmx command line tool
#   DMX_BIN_DIR=DIR   use pre-built binaries from DIR, skip cargo build
set -euo pipefail

label="${1:-$(uname -s | tr '[:upper:]' '[:lower:]')-$(uname -m)}"
target="${2:-}"

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"

version="$(sed -n 's/^version *= *"\([^"]*\)".*/\1/p' crates/dmx-cli/Cargo.toml | head -n1)"
if [ -z "$version" ]; then
  echo "cannot read version from crates/dmx-cli/Cargo.toml" >&2
  exit 1
fi
name="dmx-$version-$label"

bins=(dmx)
if [ "${DMX_CLI_ONLY:-0}" != "1" ]; then
  bins+=(dmx-gui)
fi

bindir="${DMX_BIN_DIR:-}"
if [ -z "$bindir" ]; then
  args=(build --release -p dmx-cli)
  if [ "${DMX_CLI_ONLY:-0}" != "1" ]; then
    args+=(-p dmx-gui)
  fi
  if [ -n "$target" ]; then
    args+=(--target "$target")
  fi
  echo "cargo ${args[*]}"
  cargo "${args[@]}"
  if [ -n "$target" ]; then
    bindir="target/$target/release"
  else
    bindir="target/release"
  fi
fi

dist="$root/dist"
stage="$dist/$name"
rm -rf "$stage"
mkdir -p "$stage"

for b in "${bins[@]}"; do
  if [ ! -f "$bindir/$b" ]; then
    echo "missing binary $bindir/$b" >&2
    exit 1
  fi
  cp "$bindir/$b" "$stage/$b"
done

cp README.md "$stage/README.md"
if [ -f docs/VALIDATION.md ]; then
  cp docs/VALIDATION.md "$stage/VALIDATION.md"
fi

tar -C "$dist" -czf "$dist/$name.tar.gz" "$name"
echo "wrote $dist/$name.tar.gz"
