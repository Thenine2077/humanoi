#!/usr/bin/env bash
# Send the Humanoi code from the PC to the Raspberry Pi (~/Humanoi) — source only, no build/install/log
# Run in Git Bash or WSL on the PC:  bash scripts/sync_to_pi.sh [--dry-run] [--push-data] [user@host]
# Needs an SSH key (log in to the Pi without a password)
#
# Site data (scripts/site_data.txt: taught poses, zero trims, hand + camera calibration, routes...) is protected:
#   same on both / unchanged on the Pi since the last sync / only comments differ -> updated from the PC
#   changed on the Pi (taught or calibrated there)                              -> KEPT and listed — bring it back first:
#       bash scripts/pull_site_data.sh → commit → sync again
#   --push-data   overwrite those too (the Pi copies are saved in ~/Humanoi/backups/sync-<time>/ first)
#   --dry-run     only show what would happen
# Writes ~/Humanoi/DEPLOYED_VERSION (commit of both repos) — shown by arm status / arm check
set -euo pipefail

DRY=0; FORCE=""; PI=eitlaser@EIT-Raspberry-Pi-5.local
for a in "$@"; do
  case "$a" in
    -n|--dry-run) DRY=1 ;;
    --push-data) FORCE=--force ;;
    -h|--help) sed -n 2,12p "$0"; exit 0 ;;
    -*) echo "✗ unknown option $a (see --help)"; exit 1 ;;
    *) PI=$a ;;
  esac
done
cd "$(dirname "$0")/.."
HUM=$(pwd)
# AR4 arm: on the PC it's a separate workspace (Desktop/ar4/ar4_ws) but on the Pi it lives in the same ros2_ws
AR4_SRC="${AR4_SRC:-$(cd .. && pwd)/ar4/ar4_ws/src}"
AR4_PKGS="ar_description ar_hardware_interface ar_program ar_moveit_config ar_gz_bringup ar_dual"  # not ar_mirror
SSH=(ssh -o BatchMode=yes "$PI")

# Git Bash runs Windows Python (needs C:/ paths) · WSL runs Linux python3
if command -v cygpath >/dev/null; then PY=python; conv() { cygpath -m "$1"; }; else PY=python3; conv() { echo "$1"; }; fi

mapfile -t SITE < <(grep -vE '^[[:space:]]*(#|$)' scripts/site_data.txt | tr -d '\r')
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
mkdir -p "$TMP/pi" "$TMP/push"

# 1. The Pi's site data + the md5 record the last sync left there
"${SSH[@]}" "cd ~/Humanoi 2>/dev/null && tar -cf - --ignore-failed-read ${SITE[*]} .site_data_synced 2>/dev/null; true" \
  | tar -C "$TMP/pi" -xf - 2>/dev/null || true

# 2. Decide per site-data file
[ -d "$AR4_SRC/ar_program" ] || { echo "✗ arm packages not found: $AR4_SRC (clone humanoi-ar4-arm next to Humanoi as 'ar4')"; exit 1; }
PLAN=$(printf '%s\n' "${SITE[@]}" | $PY scripts/site_data.py push --humanoi "$(conv "$HUM")" \
         --ar4-src "$(conv "$AR4_SRC")" --pi "$(conv "$TMP/pi")" $FORCE | tr -d '\r')
PUSH=(); KEEP=(); RECORD=()
while IFS=$'\t' read -r action path note; do
  case "$action" in
    push) PUSH+=("$path"); RECORD+=("$path"); echo "  → $path  ($note)" ;;
    same) RECORD+=("$path") ;;
    keep) KEEP+=("$path"); echo "  ! $path  KEPT on the Pi — $note" ;;
  esac
done <<< "$PLAN"
echo "Site data: ${#PUSH[@]} to update · ${#KEEP[@]} kept on the Pi · $(grep -c '^same' <<< "$PLAN" || true) already the same"

if [ "$DRY" = 1 ]; then
  echo "(dry run — nothing sent)"; exit 0
fi

# 3. Code (site data excluded — handled in step 4)
EX=(--exclude='*/build' --exclude='*/install' --exclude='*/log' --exclude='__pycache__' --exclude='*.tmp')
EX_AR4=("${EX[@]}")
for p in "${SITE[@]}"; do
  if [[ "$p" == ros2_ws/src/ar_* ]]; then EX_AR4+=(--exclude="${p#ros2_ws/src/}"); else EX+=(--exclude="$p"); fi
done
# Files the container wrote (teach, calibrate...) belong to root on the Pi and can't be replaced over SSH —
# hand them back to the Pi user first (the container is root, so it can; no sudo needed)
"${SSH[@]}" 'docker exec humanoi_ros chown -R "$(id -u):$(id -g)" /humanoi_ws/src 2>/dev/null \
  || sudo -n chown -R "$(id -u):$(id -g)" ~/Humanoi/ros2_ws/src 2>/dev/null; true'
# --no-overwrite-dir: leave existing folders' owner/permissions/times alone
tar "${EX[@]}" -cf - docker docker-compose.yml scripts ros2_ws/src \
  | "${SSH[@]}" 'mkdir -p ~/Humanoi && tar -C ~/Humanoi --no-overwrite-dir -xf -'
# shellcheck disable=SC2086
tar -C "$AR4_SRC" "${EX_AR4[@]}" -cf - $AR4_PKGS \
  | "${SSH[@]}" 'mkdir -p ~/Humanoi/ros2_ws/src && tar -C ~/Humanoi/ros2_ws/src --no-overwrite-dir -xf -'
echo "✓ code sent (Humanoi + arm packages: $AR4_PKGS)"

# 4. Site data allowed to go — the Pi copies being replaced are saved first
STAMP=$(date +%Y%m%d-%H%M%S)
if [ ${#PUSH[@]} -gt 0 ]; then
  for p in "${PUSH[@]}"; do
    if [[ "$p" == ros2_ws/src/ar_* ]]; then src="$AR4_SRC/${p#ros2_ws/src/}"; else src="$HUM/$p"; fi
    mkdir -p "$TMP/push/$(dirname "$p")" && cp "$src" "$TMP/push/$p"
  done
  tar -C "$TMP/push" -cf - "${PUSH[@]}" | "${SSH[@]}" "cd ~/Humanoi && B=backups/sync-$STAMP && \
    for f in ${PUSH[*]}; do [ -f \"\$f\" ] && mkdir -p \"\$B/\$(dirname \$f)\" && cp -p \"\$f\" \"\$B/\$f\"; done; \
    tar --no-overwrite-dir -xf - && { [ -d \"\$B\" ] && echo \"  Pi copies saved in ~/Humanoi/\$B\" || true; }"
  echo "✓ site data updated: ${PUSH[*]}"
fi

# 5. Record what the Pi now has (next sync knows whether the Pi changed it) + which commits are deployed
dirty() { local n; n=$(git -C "$1" status --porcelain --untracked-files=no | wc -l | tr -d ' '); [ "$n" = 0 ] || echo " +$n uncommitted"; }
VERSION="humanoi $(git -C "$HUM" log -1 --format='%h %cs %s')$(dirty "$HUM")
ar4     $(git -C "$AR4_SRC" log -1 --format='%h %cs %s')$(dirty "$AR4_SRC")
synced  $(date '+%Y-%m-%d %H:%M') from $(hostname)"
"${SSH[@]}" "cd ~/Humanoi && touch .site_data_synced && \
  { [ -z '${RECORD[*]}' ] || md5sum ${RECORD[*]} 2>/dev/null; } > .site_data_new; \
  awk 'NR==FNR { new[\$2] = \$0; next } !(\$2 in new) { print } END { for (k in new) print new[k] }' \
    .site_data_new .site_data_synced | sort -k2 > .site_data_tmp && mv .site_data_tmp .site_data_synced && rm -f .site_data_new; \
  cat > DEPLOYED_VERSION" <<< "$VERSION"
echo "✓ deployed version recorded:"; sed 's/^/    /' <<< "$VERSION"

if [ ${#KEEP[@]} -gt 0 ]; then
  echo
  echo "! ${#KEEP[@]} site-data file(s) were changed on the Pi and NOT overwritten:"
  printf '    %s\n' "${KEEP[@]}"
  echo "  Bring them back:  bash scripts/pull_site_data.sh   → check git diff → commit"
  echo "  (or overwrite them from the PC: bash scripts/sync_to_pi.sh --push-data)"
fi
echo
echo "Build in the container:"
echo "  ssh $PI 'docker exec humanoi_ros /entrypoint.sh bash -c \"cd /humanoi_ws && colcon build --symlink-install\"'"
