#!/usr/bin/env bash
# Native paired Gazebo evaluation. Run from the host, outside the episode Docker containers.
set -euo pipefail
root="$HOME/osp-twin/home/classroom-twin"
dir="$root/mixed74-ab"
probe=/home/ubuntu/classroom-twin/mixed74-ab
suite=/home/ubuntu/classroom-twin/mixed73-suite
runner=/home/ubuntu/classroom-twin/code/twin/trial.sh
mode_hash=$1
shift
test -s "$dir/stage-r74/install/setup.bash"
test -s "$root/stage-mixed73-r20/install/setup.bash"
test -s "$dir/preflight.log"
test -s "$dir/observer_after_registration.py"
docker_args=(--network none --cpus 12 --cpu-shares 256 --shm-size 1g -u 1000:1000 -e HOME=/home/ubuntu -v "$HOME/osp-twin/home:/home/ubuntu")
slot_count() { docker ps --format '{{.Names}}' | awk '/^osp-/{n++} END{print n+0}'; }
refresh() {
    python3 "$dir/report.py" "$dir" "$mode_hash" --historical "$dir/historical.json" --markdown "$dir/report.md"
}
for seed in "$@"; do
    if [[ $seed -lt 10000 ]]; then
        fixture="/home/ubuntu/classroom-twin/random-room/seed-$seed"
    else
        fixture="$suite/fixtures/seed-$seed"
    fi
    test -s "$HOME/osp-twin/home/${fixture#/home/ubuntu/}/world/osp_studio.sdf"
    for key in guard baseline; do
        [[ $key == guard ]] && ws="$probe/stage-r74" || ws="/home/ubuntu/classroom-twin/stage-mixed73-r20"
        status="$dir/$key-$seed.status"
        [[ -s "$dir/$key-$seed-score.json" ]] && continue
        echo 'waiting for a Gazebo slot' > "$status"
        refresh
        while true; do
            if [[ $(slot_count) -lt 2 ]]; then
                systemctl --user stop mixed73-unique.service
                trap 'systemctl --user start mixed73-unique.service' EXIT
                if [[ $(slot_count) -lt 2 ]]; then break; fi
                systemctl --user start mixed73-unique.service
                trap - EXIT
            fi
            sleep 5
        done
        name="osp-m74-$key-$seed"
        run="$key-$seed-$(date -u +%Y%m%dT%H%M%SZ)"
        docker run "${docker_args[@]}" -d --name "$name" osp-twin:jazzy bash -c '
            export OSP_ORIGINAL_TRIAL="$1"
            exec bash "$2/with_costmap_capture.sh" "$2/run_recovery_probe.sh" "$3" "$4" "$2/runs/$5" 175 >"$2/$5.log" 2>&1
          ' _ "$runner" "$probe" "$fixture" "$ws" "$run"
        systemctl --user start mixed73-unique.service
        trap - EXIT
        echo running > "$status"
        refresh
        code=$(docker wait "$name")
        docker rm "$name" >/dev/null
        if [[ $code == 0 ]] && docker run --rm "${docker_args[@]}" osp-twin:jazzy \
                python3 "$suite/ops/evaluate.py" "$probe/runs/$run" --scorer "$suite/ops/score_episode.py" \
                > "$dir/$key-$seed-score.json.tmp"; then
            mv "$dir/$key-$seed-score.json.tmp" "$dir/$key-$seed-score.json"
            echo scored > "$status"
        else
            printf 'infrastructure or scoring exit %s (%s)\n' "$code" "$run" > "$status"
        fi
        refresh
    done
done
