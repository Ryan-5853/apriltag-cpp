#!/bin/sh
# Scope the latency-oriented governor choice to this service's lifetime.
set -eu
state=/run/apriltag-web
case "${1:-}" in
apply)
    test "${APRTAG_CPU_PERFORMANCE:-1}" = 1 || exit 0
    mkdir -p "$state"
    for policy in /sys/devices/system/cpu/cpufreq/policy*; do
        test -d "$policy" || continue
        file="$policy/scaling_governor"
        test -w "$file" || continue
        case " $(cat "$policy/scaling_available_governors") " in
            *" performance "*) ;;
            *) continue ;;
        esac
        saved="$state/governor-${policy##*/}"
        test -e "$saved" || cat "$file" > "$saved"
        printf '%s' performance > "$file"
    done
    ;;
restore)
    for saved in "$state"/governor-policy*; do
        test -f "$saved" || continue
        name=${saved##*/governor-}
        policy="/sys/devices/system/cpu/cpufreq/$name"
        test -w "$policy/scaling_governor" || continue
        previous=$(cat "$saved")
        current=$(cat "$policy/scaling_governor")
        if test "$current" = performance; then
            case " $(cat "$policy/scaling_available_governors") " in
                *" $previous "*) printf '%s' "$previous" > "$policy/scaling_governor" ;;
            esac
        fi
        # Retain no stale choice across another activation.
        unlink "$saved"
    done
    ;;
*) echo 'Usage: cpu-performance.sh apply|restore' >&2; exit 2 ;;
esac
