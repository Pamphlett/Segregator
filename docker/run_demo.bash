#!/usr/bin/env bash
# Headless Segregator demo on the KITTI 00 scans bundled in materials/.
# Each run registers one scan pair with segregator_example (headless launch, no RViz),
# then eval_pose.py compares the estimate with the KITTI 00 ground truth.
# A run succeeds when e_trans < 2 m and e_rot < 5 deg against the raw KITTI pose (success criterion
# of the paper, Sec. IV-B). Errors against an ICP-refined ground truth are printed for information.
# PASS = every run succeeds.
# Modes: "default" = shipped config/segregator_params.yaml (solving_w_cov: false), "gtrim" = solving_w_cov: true.
# All runs set USE_CERT=false: the shipped USE_CERT: true divides the semantic cluster centroids by the
# scan extent (~160 m) but keeps noise_level 0.2 and never rescales the solution, and its DRS certifier
# ran for more than 12 minutes on 0->30 (see docker/REPLICATION_LOG.md). DEMO_USE_CERT=true restores it.
# Environment: DEMO_OUT_DIR (default: new temporary directory), DEMO_TIMEOUT [300] s per run,
#              KITTI_GT_DIR [/opt/kitti_gt] (00.txt poses + calib_00.txt).
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${DEMO_OUT_DIR:-$(mktemp -d -t segregator_demo.XXXXXX)}"
TIMEOUT="${DEMO_TIMEOUT:-300}"
GT="${KITTI_GT_DIR:-/opt/kitti_gt}"
USE_CERT="${DEMO_USE_CERT:-false}"
mkdir -p "$OUT"
CSV="$OUT/results.csv"
echo "run,mode,src,tgt,yaw_rate_pi,label_deter,e_trans_m,e_rot_deg,e_trans_icp_gt_m,e_rot_icp_gt_deg,time_s,success" > "$CSV"
MAT="$(rospack find segregator)/materials"

# mode src tgt yaw_rate label_deter_rate
RUNS=(
  "default 000000 000020 0 0"
  "default 000000 000030 0 0"
  "default 000000 004413 0 0"
  "gtrim 000000 000020 0 0"
  "gtrim 000000 000030 0 0"
  "gtrim 000000 004413 0 0"
  "default 000000 000030 0.25 0"
  "default 000000 000030 0.5 0"
  "default 000000 000030 0.75 0"
  "default 000000 000030 1.0 0"
  "default 000000 000030 0 0.5"
  "default 000000 000030 0 0.9"
)

n=0; ok=0
for spec in "${RUNS[@]}"; do
  read -r mode src tgt yaw det <<< "$spec"
  n=$((n + 1))
  cov=false; [ "$mode" = gtrim ] && cov=true
  log="$OUT/run$(printf '%02d' "$n")_${mode}_${src}_${tgt}_yaw${yaw}_det${det}.log"
  t0=$(date +%s.%N)
  timeout --signal=INT --kill-after=20 "$TIMEOUT" \
    roslaunch --screen "$HERE/segregator_headless.launch" \
      src_name:="$src" tgt_name:="$tgt" solving_w_cov:="$cov" \
      inital_yaw_rate:="$yaw" label_deter_rate:="$det" use_cert:="$USE_CERT" > "$log" 2>&1
  t1=$(date +%s.%N)
  dt=$(python3 -c "print(f'{$t1 - $t0:.1f}')")
  read -r et er eti eri <<< "$(python3 -I "$HERE/eval_pose.py" "$log" "$((10#$src))" "$((10#$tgt))" "$yaw" "$GT" \
    "$MAT/$src.bin" "$MAT/$tgt.bin")"
  succ=$(python3 -c "import math,sys; e,r=float(sys.argv[1]),float(sys.argv[2]); print(int(math.isfinite(e) and e < 2.0 and r < 5.0))" "$et" "$er")
  [ "$succ" = 1 ] && ok=$((ok + 1))
  cert=$(grep -a -o 'The optimal result is [a-z]*' "$log" | tail -1 | awk '{print $NF}')
  tot=$(grep -a -o 'Total takes: [0-9.]*' "$log" | tail -1 | awk '{print $3}')
  printf '[demo] run %2d %-7s %s->%s yaw=%-4s*pi det=%-3s  e_trans=%s m  e_rot=%s deg  (vs ICP-refined GT: %s m %s deg)  cert=%s  algo=%ss wall=%ss  %s\n' \
    "$n" "$mode" "$src" "$tgt" "$yaw" "$det" "$et" "$er" "$eti" "$eri" "${cert:--}" "${tot:--}" "$dt" \
    "$([ "$succ" = 1 ] && echo OK || echo FAILED)"
  echo "$n,$mode,$src,$tgt,$yaw,$det,$et,$er,$eti,$eri,${tot:-},$succ" >> "$CSV"
done

echo "[demo] logs and results.csv in $OUT"
if [ "$ok" = "$n" ]; then
  echo "[demo] RESULT: PASS ($ok/$n registrations within 2 m / 5 deg of KITTI 00 ground truth)"
  exit 0
fi
echo "[demo] RESULT: FAIL ($ok/$n registrations within 2 m / 5 deg of KITTI 00 ground truth)"
exit 1
