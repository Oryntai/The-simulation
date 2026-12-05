set -eu
out='/mnt/c/Projects/Claude Hands/sim-work/d-arm'
mkdir -p "$out"
for case_name in "$@"; do
    while [ "$(pgrep -c -x sim-run || true)" -gt 1 ] || [ "$(jobs -pr | wc -l)" -ge 2 ]; do
        sleep 3
    done
    count=$(pgrep -c -x sim-run || true)
    printf '%s запуск %s, sim-run=%s\n' "$(date -Is)" "$case_name" "$count"
    if [ "$case_name" = a ]; then
        ../../target/debug/sim-run world.toml --task acceptance.toml --case налив --path плечо --json \
            >"$out/$case_name.json" 2>"$out/$case_name.log" &
    else
        ../../target/debug/sim-run world-fault.toml --task acceptance-fault-series.toml --case "$case_name" \
            --path плечо --csv "$out/$case_name.csv" --json >"$out/$case_name.json" 2>"$out/$case_name.log" &
    fi
    sleep 1
done
wait
