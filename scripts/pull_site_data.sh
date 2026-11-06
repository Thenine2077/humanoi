#!/usr/bin/env bash
# Bring the site data (scripts/site_data.txt: taught poses, zero trims, hand + camera calibration, routes...) from the Pi
# back into the PC repos (Humanoi + ../ar4), so it can be committed and the next sync won't hold it back.
# Run in Git Bash or WSL on the PC:  bash scripts/pull_site_data.sh [--dry-run] [--force] [user@host]
#
#   A PC file that has uncommitted edits is left alone (listed) — commit / discard them first, or --force
#   (the PC copy is then saved next to it as <file>.pc-local)
#   Afterwards: git -C ../Humanoi diff · git -C ../ar4 diff → commit
set -euo pipefail

DRY=0; FORCE=""; PI=eitlaser@EIT-Raspberry-Pi-5.local
for a in "$@"; do
  case "$a" in
    -n|--dry-run) DRY=1 ;;
    --force) FORCE=--force ;;
    -h|--help) sed -n 2,9p "$0"; exit 0 ;;
    -*) echo "✗ unknown option $a (see --help)"; exit 1 ;;
    *) PI=$a ;;
  esac
done
cd "$(dirname "$0")/.."
HUM=$(pwd)
AR4_SRC="${AR4_SRC:-$(cd .. && pwd)/ar4/ar4_ws/src}"
[ -d "$AR4_SRC/ar_program" ] || { echo "✗ arm packages not found: $AR4_SRC"; exit 1; }
SSH=(ssh -o BatchMode=yes "$PI")
if command -v cygpath >/dev/null; then PY=python; conv() { cygpath -m "$1"; }; else PY=python3; conv() { echo "$1"; }; fi

mapfile -t SITE < <(grep -vE '^[[:space:]]*(#|$)' scripts/site_data.txt | tr -d '\r')
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
"${SSH[@]}" "cd ~/Humanoi && tar -cf - --ignore-failed-read ${SITE[*]} 2>/dev/null; true" | tar -C "$TMP" -xf - 2>/dev/null || true

PLAN=$(printf '%s\n' "${SITE[@]}" | $PY scripts/site_data.py pull --humanoi "$(conv "$HUM")" \
         --ar4-src "$(conv "$AR4_SRC")" --pi "$(conv "$TMP")" $FORCE | tr -d '\r')
GOT=(); SAME=(); KEEP=()
while IFS=$'\t' read -r action path note; do
  case "$action" in
    pull) GOT+=("$path"); echo "  ← $path  ($note)" ;;
    same) SAME+=("$path") ;;
    keep) KEEP+=("$path"); echo "  ! $path  left alone — $note" ;;
  esac
done <<< "$PLAN"
echo "Site data: ${#GOT[@]} to bring back · ${#SAME[@]} already the same · ${#KEEP[@]} left alone"
[ "$DRY" = 1 ] && { echo "(dry run — nothing copied)"; exit 0; }

for p in "${GOT[@]}"; do
  if [[ "$p" == ros2_ws/src/ar_* ]]; then dst="$AR4_SRC/${p#ros2_ws/src/}"; else dst="$HUM/$p"; fi
  mkdir -p "$(dirname "$dst")"
  [ -n "$FORCE" ] && [ -f "$dst" ] && cp "$dst" "$dst.pc-local"
  cp "$TMP/$p" "$dst"
done

# PC and Pi now match for these -> record them, so the next sync can update them from the PC again
REC=("${GOT[@]}" "${SAME[@]}")
if [ ${#REC[@]} -gt 0 ]; then
  "${SSH[@]}" "cd ~/Humanoi && touch .site_data_synced && md5sum ${REC[*]} > .site_data_new 2>/dev/null; \
    awk 'NR==FNR { new[\$2] = \$0; next } !(\$2 in new) { print } END { for (k in new) print new[k] }' \
      .site_data_new .site_data_synced | sort -k2 > .site_data_tmp && mv .site_data_tmp .site_data_synced && rm -f .site_data_new"
fi
echo
echo "Changes to commit:"
git -C "$HUM" status --short -- $(printf '%s ' "${SITE[@]}" | tr ' ' '\n' | grep -v '^ros2_ws/src/ar_' | tr '\n' ' ') | sed 's/^/  Humanoi /'
git -C "$AR4_SRC/../.." status --short -- ar4_ws/src | grep -E 'config/' | sed 's/^/  ar4     /' || true
