#!/usr/bin/env bash
# W15: pobiera siatki H2 (unitree_rl_mjlab, Apache-2.0, © Unitree Robotics) do sim/scene/assets,
# żeby h2_sim mógł wczytać dołączoną scenę sim/scene/scene.xml bez własnego treningu.
# Commit przypięty: ten sam, na którym trenowaliśmy politykę (9a8e131, 2026-12-10).
set -euo pipefail
COMMIT=9a8e1313c762e7f21ca9543950c8323a7d24e230
DEST="$(cd "$(dirname "$0")/.." && pwd)/sim/scene/assets"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
git init -q "$TMP/m"
git -C "$TMP/m" remote add origin https://github.com/unitreerobotics/unitree_rl_mjlab.git
git -C "$TMP/m" sparse-checkout set src/assets/robots/unitree_h2/xmls/assets
git -C "$TMP/m" fetch -q --depth 1 --filter=blob:none origin "$COMMIT"
git -C "$TMP/m" checkout -q FETCH_HEAD
mkdir -p "$DEST"
cp "$TMP/m/src/assets/robots/unitree_h2/xmls/assets/"* "$DEST/"
echo "siatki H2: $(ls "$DEST" | wc -l) plików w $DEST"
