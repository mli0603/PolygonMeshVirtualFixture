#!/bin/bash
# OSRR replication demo for dvrk_mesh_vf (Li et al., IROS 2020), headless, CPU only.
#   run_demo.bash [bench|sweep|teleop|dvrk|all]   (default: all)
# bench : mesh VF constrained motion on the skull (50 push-and-slide trials, VF on vs off)
# sweep : run time per control cycle vs mesh size (skull subdivided, icospheres; paper Fig. 7)
# teleop: upstream simpleTeleop executable driven over ROS (/simple_robot/servo_cp)
# dvrk  : dVRK console with simulated MTMR + derived PSM2 (KINEMATIC), VF via /PSM2/servo_cp
# Prints "[demo] RESULT: PASS|FAIL".
set -u
WHAT=${1:-all}
SRC=/ws/src/dvrk_mesh_vf
BENCH=/ws/bench_build/mesh_vf_bench
OUT=${OUT:-/tmp/osrr_out}
mkdir -p "$OUT"
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
ROS_PORT=${ROS_PORT:-11600}   # ROS 1 master port (11300 + ROS_DOMAIN_ID)
export ROS_MASTER_URI=http://localhost:$ROS_PORT
export QT_QPA_PLATFORM=offscreen
echo "[demo] host load: $(cat /proc/loadavg)  nproc(container)=$(nproc)"
FAIL=0
pyjson() { python3 -c "import json,sys; d=json.loads(sys.argv[1]); print(eval(sys.argv[2]))" "$1" "$2"; }

run_bench() {
    echo "[demo] === constrained motion on the skull mesh (simpleTeleop controller, Skull To PSM frame) ==="
    $BENCH $SRC/mesh/Skull.stl skull_vf_on 50 --skull-to-psm --seed 1 | tee $OUT/bench_on.txt
    $BENCH $SRC/mesh/Skull.stl skull_vf_off 50 --skull-to-psm --seed 1 --novf | tee $OUT/bench_off.txt
    ON=$(grep '^BENCH' $OUT/bench_on.txt | sed 's/^BENCH //'); OFF=$(grep '^BENCH' $OUT/bench_off.txt | sed 's/^BENCH //')
    [ -z "$ON" ] || [ -z "$OFF" ] && { echo "[demo] bench: no result"; FAIL=1; return; }
    local ok okoff
    # PASS: without VF every trial goes into the bone; with VF >= 90% of the trials stay outside (< 0.01 mm)
    ok=$(pyjson "$ON" "d['solver_fail']==0 and d['trials_penetrated']<=0.1*d['trials']")
    okoff=$(pyjson "$OFF" "d['trials_penetrated']==d['trials']")
    echo "[demo] skull VF on : trials with penetration > 0.01 mm: $(pyjson "$ON" "d['trials_penetrated']")/$(pyjson "$ON" "d['trials']"), max depth $(pyjson "$ON" "d['max_penetration_mm']") mm, mean cycle $(pyjson "$ON" "d['cycle_mean_us']") us ($(pyjson "$ON" "d['freq_mean_hz']") Hz), active constraints mean $(pyjson "$ON" "d['mean_active_constraints']") max $(pyjson "$ON" "d['max_active_constraints']")"
    echo "[demo] skull VF off: trials with penetration > 0.01 mm: $(pyjson "$OFF" "d['trials_penetrated']")/$(pyjson "$OFF" "d['trials']"), max depth $(pyjson "$OFF" "d['max_penetration_mm']") mm"
    [ "$ok" = "True" ] && [ "$okoff" = "True" ] || FAIL=1
}

run_sweep() {
    echo "[demo] === run time vs number of triangles (paper Fig. 7: 7.73 kHz @ 51,978 -> 180 Hz @ 989,376 tri.) ==="
    python3 $SRC/docker/make_meshes.py $SRC/mesh/Skull.stl $OUT/meshes ${SWEEP_MAX:-1250000}
    : > $OUT/sweep.txt
    for f in $SRC/mesh/Skull.stl $(ls $OUT/meshes/skull_sub*.stl | sort -V) $(ls $OUT/meshes/sphere_*.stl | sort -V); do
        $BENCH "$f" "$(basename $f .stl)" ${SWEEP_TRIALS:-10} --seed 2 | grep '^BENCH' | tee -a $OUT/sweep.txt
    done
    python3 - $OUT/sweep.txt <<'EOF'
import json, sys
rows = [json.loads(l[6:]) for l in open(sys.argv[1])]
print("[demo] %-16s %10s %10s %13s %12s %9s %8s %7s" % ("mesh", "triangles", "vertices", "cycle_mean_us", "cycle_p99_us", "freq_Hz", "pen.tri", "max_mm"))
for r in rows:
    print("[demo] %-16s %10d %10d %13.1f %12.1f %9.0f %5d/%-2d %7.3f" % (r['label'], r['triangles'], r['vertices'], r['cycle_mean_us'], r['cycle_p99_us'], r['freq_mean_hz'], r['trials_penetrated'], r['trials'], r['max_penetration_mm']))
print("[demo] sweep: %d meshes, trials with penetration > 0.01 mm: %d/%d, solver failures: %d" % (len(rows), sum(r['trials_penetrated'] for r in rows), sum(r['trials'] for r in rows), sum(r['solver_fail'] for r in rows)))
EOF
}

start_roscore() {
    roscore -p $ROS_PORT > $OUT/roscore.log 2>&1 &
    ROSCORE=$!
    for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
}
stop_roscore() { kill $ROSCORE 2>/dev/null; wait $ROSCORE 2>/dev/null; }

run_teleop() {
    echo "[demo] === upstream simpleTeleop (rosrun dvrk_mesh_vf simpleTeleop), headless ==="
    start_roscore
    # simpleTeleop waits for 'q' on stdin: keep stdin open with a fifo
    rm -f $OUT/teleop.fifo; mkfifo $OUT/teleop.fifo
    (rosrun dvrk_mesh_vf simpleTeleop < $OUT/teleop.fifo > $OUT/simpleTeleop.log 2>&1) &
    exec 7>$OUT/teleop.fifo
    sleep 5
    python3 $SRC/docker/simple_teleop_probe.py $SRC/mesh/Skull.stl 5 20 | tee $OUT/teleop.txt
    echo q >&7; exec 7>&-
    sleep 3; pkill -f simpleTeleop; sleep 1
    grep -E "Mesh Construction|IGTL|rror" $OUT/simpleTeleop.log | head -5
    grep -q '"ok": true' $OUT/teleop.txt || FAIL=1
    stop_roscore
}

run_dvrk() {
    echo "[demo] === dVRK console, simulated MTMR + derived PSM2 (KINEMATIC) ==="
    start_roscore
    cd $SRC/share
    rm -f $OUT/dvrk.fifo; mkfifo $OUT/dvrk.fifo
    (rosrun dvrk_robot dvrk_console_json -t -j console-MTMR_KIN_SIMULATED-PSM2Derived_KIN_SIMULATED-TeleopDerived.json \
        < $OUT/dvrk.fifo > $OUT/dvrk_console.log 2>&1) &
    exec 8>$OUT/dvrk.fifo
    sleep 8
    timeout 600 python3 $SRC/docker/dvrk_sim_vf.py $SRC/mesh/Skull.stl ${DVRK_TRIALS:-5} | tee $OUT/dvrk.txt
    echo q >&8; exec 8>&-
    sleep 3; pkill -f dvrk_console_json; sleep 1
    S=$(grep '^DVRK_SUMMARY' $OUT/dvrk.txt | sed 's/^DVRK_SUMMARY //')
    if [ -z "$S" ]; then echo "[demo] dvrk: no result"; tail -20 $OUT/dvrk_console.log; FAIL=1
    else
        [ "$(pyjson "$S" "d['vf_on_trials_penetrated']==0 and d['vf_off_trials_penetrated']>0")" = "True" ] || FAIL=1
    fi
    stop_roscore
    cd - >/dev/null
}

case $WHAT in
    bench) run_bench ;;
    sweep) run_sweep ;;
    teleop) run_teleop ;;
    dvrk) run_dvrk ;;
    all) run_bench; run_sweep; run_teleop; run_dvrk ;;
    *) echo "unknown part $WHAT"; exit 2 ;;
esac
echo "[demo] host load: $(cat /proc/loadavg)"
if [ $FAIL -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $FAIL
