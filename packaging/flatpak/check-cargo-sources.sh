#!/usr/bin/env bash
# MeshForge — Flatpak package-source consistency check | v1.0.0 | Thursday 31 December 2026
#
# Audit finding F06: a confirmed source that is missing part of the offline
# packaging input cannot reproduce the offline Flatpak build. Every registry
# crate in Cargo.lock must have its checksum vendored in
# packaging/flatpak/cargo-sources.json, or `flatpak-builder` with networking
# disabled fails for the missing crates.
#
# This check compares the two: every `checksum` in Cargo.lock must appear as a
# `sha256` in cargo-sources.json. It exits non-zero (and lists what is missing)
# if any is absent, so the mismatch cannot pass a local release check silently.
# Extra sha256 entries in the sources file (crates no longer in the lock) are
# reported as a note only; they do not fail the build.
#
# Run it as part of the local release checks:
#   packaging/flatpak/check-cargo-sources.sh
# Regenerate the sources file first whenever Cargo.lock changed:
#   python3 flatpak-cargo-generator.py Cargo.lock -o packaging/flatpak/cargo-sources.json
#
# No network and no dependencies beyond coreutils (grep, sed, sort, comm).

set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root_dir="$(cd "$script_dir/../.." && pwd)"

lock="$root_dir/Cargo.lock"
sources="$script_dir/cargo-sources.json"

for f in "$lock" "$sources"; do
    if [[ ! -f "$f" ]]; then
        echo "check-cargo-sources: not found: $f" >&2
        exit 2
    fi
done

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

# Registry crate checksums in the lock (git and path deps carry none).
sed -n 's/^checksum = "\([0-9a-f]\{64\}\)"/\1/p' "$lock" | sort -u >"$work/lock"
# Vendored archive hashes in the sources file.
sed -n 's/.*"sha256": "\([0-9a-f]\{64\}\)".*/\1/p' "$sources" | sort -u >"$work/sources"

lock_n="$(wc -l <"$work/lock" | tr -d ' ')"
sources_n="$(wc -l <"$work/sources" | tr -d ' ')"

# In the lock but not vendored: these break the offline build.
missing="$(comm -23 "$work/lock" "$work/sources")"
# Vendored but no longer in the lock: harmless, reported only.
extra="$(comm -13 "$work/lock" "$work/sources")"

missing_n=0
[[ -n "$missing" ]] && missing_n="$(printf '%s\n' "$missing" | wc -l | tr -d ' ')"
extra_n=0
[[ -n "$extra" ]] && extra_n="$(printf '%s\n' "$extra" | wc -l | tr -d ' ')"

echo "Cargo.lock registry checksums:        $lock_n"
echo "cargo-sources.json vendored hashes:   $sources_n"

if [[ "$extra_n" -gt 0 ]]; then
    echo "note: $extra_n vendored hash(es) are not in Cargo.lock (unused, harmless)."
fi

if [[ "$missing_n" -gt 0 ]]; then
    echo "FAIL: $missing_n lock checksum(s) are not vendored in cargo-sources.json." >&2
    echo "The offline Flatpak build will fail for these crates. Regenerate the sources file." >&2
    echo "Missing (first 20):" >&2
    printf '%s\n' "$missing" | head -20 >&2
    exit 1
fi

echo "OK: every Cargo.lock checksum is vendored in cargo-sources.json."
