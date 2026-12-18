#!/bin/bash
# Headless demo for Collaborative-Monte-Carlo-Localization (IROS 2024).
#  1. ncore GoogleTest unit tests (all compression schemes, DET, MCL, ...)
#  2. (only with CMCL_BENCH=1, takes tens of minutes) ncore/tst/BenchmarkClustering
#     on synthetic 10k-particle sets: compress/fuse timing of the 6 exchange
#     schemes, 100 iterations each (the naive O(N^2) fusion dominates)
#  3. two-robot global localization simulation (docker/sim/cmcl_sim.cpp) on a
#     bundled map for plain MCL and the 5 collaborative variants
# Ends with "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
set -u
NCORE=/ros_ws/src/cmcl/cmcl_ros/ncore
DOCKER_DIR=/ros_ws/docker
ENV_MAP=${CMCL_ENV:-Env3}
RUNS=${CMCL_RUNS:-3}
STEPS=${CMCL_STEPS:-300}
PARTICLES=${CMCL_PARTICLES:-2000}
OUT=${CMCL_OUT:-$(mktemp -d)}
mkdir -p "$OUT"
fail=0
echo "[demo] outputs in $OUT"

echo "[demo] === 1. ncore unit tests ==="
(cd "$NCORE/build" && ./bin/UnitTests) 2>&1 | tee "$OUT/unittests.log" | grep -E "^\[( +OK|  FAILED|  PASSED|==========)"
if ! grep -q "^\[  PASSED  \]" "$OUT/unittests.log" || grep -q "^\[  FAILED  \]" "$OUT/unittests.log"; then
  echo "[demo] unit tests failed"; fail=1
fi

if [ "${CMCL_BENCH:-0}" = "1" ]; then
echo "[demo] === 2. compression benchmark (BenchmarkClustering, 10000 particles) ==="
python3 -I "$DOCKER_DIR/make_inputs.py" benchmark "$OUT/benchdata" 10000 >/dev/null
# BenchmarkClustering reads from the hard-coded $NCORE/tst/data
ln -sfn "$OUT/benchdata" "$NCORE/tst/data"
if (cd "$NCORE/build" && ./bin/BenchmarkClustering) > "$OUT/benchmark.log" 2>&1; then
  cat "$OUT/benchmark.log"
else
  cat "$OUT/benchmark.log"; echo "[demo] benchmark failed"; fail=1
fi
rm -f "$NCORE/tst/data"
else
echo "[demo] === 2. compression benchmark skipped (set CMCL_BENCH=1 to run it) ==="
fi

echo "[demo] === 3. two-robot simulation on $ENV_MAP ($PARTICLES particles, $STEPS steps, $RUNS seeds) ==="
cfg=$(python3 -I "$DOCKER_DIR/make_inputs.py" config /ros_ws/data/cmcl_realA.config "$ENV_MAP" "$PARTICLES" "$OUT/cfg")
declare -A NAME=([-1]=MCL [0]=THIN_CMCL [1]=FOX_DET_CMCL [2]=KMEANS_CMCL [3]=PROROK_CMCL [4]=GOODPOINTS_CMCL)
: > "$OUT/summary.txt"
for dist in -1 0 1 2 3 4; do
  for seed in $(seq 1 "$RUNS"); do
    line=$("$DOCKER_DIR/sim/build/cmcl_sim" "$cfg" "$dist" "$seed" "$STEPS" "$OUT/sim_${NAME[$dist]}_$seed.csv" 2>"$OUT/sim_${NAME[$dist]}_$seed.err" | grep '^SUMMARY')
    if [ -z "$line" ]; then
      echo "[demo] simulation ${NAME[$dist]} seed $seed failed"; tail -3 "$OUT/sim_${NAME[$dist]}_$seed.err"; fail=1; continue
    fi
    echo "${NAME[$dist]} $line" | tee -a "$OUT/summary.txt"
  done
done

echo "[demo] === per-algorithm summary (robots localized in the last 25% of the run) ==="
awk '{
  algo=$1; for (i=2;i<=NF;i++){split($i,kv,"="); v[kv[1]]=kv[2]}
  split(v["localized"],l,"/"); loc[algo]+=l[1]; tot[algo]+=2; err[algo]+=v["final_err_m"]; n[algo]++
  if (v["exchanges"]>0){ex[algo]+=v["exchanges"]; by[algo]+=v["bytes_per_exchange"]; cm[algo]+=v["compress_ms"]; nx[algo]++}
  if (!(algo in seen)){seen[algo]=1; order[++k]=algo}
} END {
  printf "%-16s %10s %12s %10s %12s %12s\n","algorithm","localized","final_err_m","exchanges","bytes/exch","compress_ms"
  for (j=1;j<=k;j++){a=order[j]
    printf "%-16s %6d/%-3d %12.2f %10d %12.0f %12.2f\n",a,loc[a],tot[a],err[a]/n[a],ex[a],(nx[a]?by[a]/nx[a]:0),(nx[a]?cm[a]/nx[a]:0)}
}' "$OUT/summary.txt" | tee "$OUT/table.txt"

nalg=$(wc -l < "$OUT/summary.txt")
if [ "$nalg" -ne $((6 * RUNS)) ]; then fail=1; fi
if [ "$fail" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit "$fail"
