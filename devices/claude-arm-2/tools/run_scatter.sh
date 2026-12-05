#!/usr/bin/env bash
# P=1 LAYOUTS=a bash tools/run_scatter.sh nominal ak-backlash-hi
# bash tools/run_scatter.sh   # все наборы на раскладках a, b и c
set -euo pipefail

arm=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$arm"
export PYTHONDONTWRITEBYTECODE=1
export LC_ALL=C.UTF-8
campaign=scatter
jobs=4
case "${1:-}" in
    --water|--bending) campaign=${1#--}; jobs=3 ;;
esac
out=${SCATTER_OUT:-"$arm/../../../sim-work/scatter"}
if [[ $campaign != scatter ]]; then
    out=${SCATTER_OUT:-"$arm/variants/results-$campaign"}
fi
mkdir -p -- "$out"
out=$(realpath -- "$out")
export out campaign

read -r -a layouts <<< "${LAYOUTS:-a b c}"
declare -A seen_layouts=()
for layout in "${layouts[@]}"; do
    case "$layout" in
        a|b|c) seen_layouts[$layout]=1 ;;
        *) printf 'Неизвестная раскладка: %s\n' "$layout" >&2; exit 2 ;;
    esac
done

variants=$(python3 tools/make_variants.py --list "$@")
python3 tools/make_variants.py "$@"

run_one() (
    local variant=$1 layout=$2 suffix='' status=0
    if [[ $layout != a ]]; then suffix="-$layout"; fi
    local prefix="$out/$variant-$layout" folder="variants/$variant"
    local json_tmp log_tmp csv_dir csv_tmp
    local -a journal=()
    json_tmp=$(mktemp -- "$prefix.json.XXXXXX") || return
    log_tmp=$(mktemp -- "$prefix.log.XXXXXX") || { rm -- "$json_tmp"; return 1; }
    if [[ $campaign != scatter ]]; then
        csv_dir=$(mktemp -d -- "$prefix.csv.XXXXXX") || return
        csv_tmp="$csv_dir/journal.csv"
        trap 'rm -f -- "$csv_tmp"; rmdir -- "$csv_dir"' EXIT
        journal=(--csv "$csv_tmp")
    fi
    printf 'Запуск %s-%s\n' "$variant" "$layout" >&2
    ../../target/debug/sim-run "$folder/world$suffix.toml" \
        --task "$folder/acceptance$suffix.toml" --case налив --path плечо --json "${journal[@]}" \
        >"$json_tmp" 2>"$log_tmp" || status=$?
    printf '\nsim-run exit: %s\n' "$status" >>"$log_tmp"
    mv -f -- "$log_tmp" "$prefix.log" || return
    mv -f -- "$json_tmp" "$prefix.json" || return
    if [[ $campaign != scatter && -f $csv_tmp ]]; then
        python3 tools/scatter_report.py --extract "$campaign" "$csv_tmp" "$prefix" || return
    elif [[ $campaign != scatter ]]; then
        rm -f -- "$prefix.csv"
        return 1
    fi
    printf 'Завершён %s-%s (код %s)\n' "$variant" "$layout" "$status" >&2
    return "$status"
)
export -f run_one

# В номинале все семь путей дали побитово одинаковый журнал контроллера.
status=0
while IFS= read -r variant; do
    for layout in a b c; do
        if [[ ${seen_layouts[$layout]:-} ]]; then
            printf '%s\0%s\0' "$variant" "$layout"
        fi
    done
done <<< "$variants" | xargs -0 -r -n 2 -P "${P:-$jobs}" bash -c 'run_one "$@"' _ || status=$?

case "$campaign" in
    water) python3 tools/scatter_report.py --water "$out" | tee "$out/report.md" ;;
    bending)
        for layout in "${layouts[@]}"; do
            prefix="$out/bending-nominal-$layout"
            python3 tools/link_bending.py --csv "$prefix.csv" --log "$prefix.log" | tee "$prefix.md" || status=1
        done ;;
esac
exit "$status"
