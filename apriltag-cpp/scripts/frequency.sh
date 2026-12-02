#!/bin/sh
set -eu
state=${APTAG_FREQUENCY_STATE:-/run/apriltag-cpp/frequency}
case "${1:-}" in
apply)
    [ "${APTAG_LOCK_FREQUENCY:-1}" = 1 ] || exit 0
    mkdir -p "$state"
    chmod 700 "$state"
    found=0
    for policy in /sys/devices/system/cpu/cpufreq/policy*; do
        [ -d "$policy" ] || continue
        found=1
        name=${policy##*/}
        if [ ! -f "$state/$name" ]; then
            umask 077
            { cat "$policy/scaling_governor"; cat "$policy/scaling_min_freq"; cat "$policy/scaling_max_freq"; } > "$state/$name.tmp"
            mv "$state/$name.tmp" "$state/$name"
        fi
        grep -qw performance "$policy/scaling_available_governors"
        target=$(cat "$policy/cpuinfo_max_freq")
        printf '%s\n' performance > "$policy/scaling_governor"
        printf '%s\n' "$target" > "$policy/scaling_max_freq"
        printf '%s\n' "$target" > "$policy/scaling_min_freq"
        printf '%s: locked requested frequency to %s kHz\n' "$name" "$target"
    done
    [ "$found" = 1 ] || { echo 'No cpufreq policy found' >&2; exit 1; }
    ;;
restore)
    [ -d "$state" ] || exit 0
    for saved in "$state"/policy*; do
        [ -f "$saved" ] || continue
        name=${saved##*/}
        policy=/sys/devices/system/cpu/cpufreq/$name
        [ -d "$policy" ] || continue
        { read -r governor; read -r minimum; read -r maximum; } < "$saved"
        printf '%s\n' "$(cat "$policy/cpuinfo_min_freq")" > "$policy/scaling_min_freq"
        printf '%s\n' "$maximum" > "$policy/scaling_max_freq"
        printf '%s\n' "$minimum" > "$policy/scaling_min_freq"
        printf '%s\n' "$governor" > "$policy/scaling_governor"
        rm -f "$saved"
        printf '%s: restored %s, %s..%s kHz\n' "$name" "$governor" "$minimum" "$maximum"
    done
    ;;
*) echo 'Usage: frequency.sh apply|restore' >&2; exit 2;;
esac
