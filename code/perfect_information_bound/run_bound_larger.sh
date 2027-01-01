#!/bin/bash
# Branch and price with walking for some instances with 50 or 100 requests, several at the same time.
# Usage: ./run_bound_larger.sh <label> <runs at the same time, at most 5> <line of AllExperiments.txt> [more lines]
# Each run works in its own copy of the folder (build/copies/<label>/<line>). Results in runs/<label>/.
# Each run ends after 1 hour in any case. Peak memory of each run in runs.csv. Refuses a label that already exists.
# EXPERIMENTS=Experiments30.txt reads the lines of that file instead (instances with 30 requests).
# LIMIT=600 changes the limit, in seconds; HEAP=6g the memory of Java for each run. Run ./build.sh first.
set -euo pipefail
cd "$(dirname "$0")"

[ $# -ge 3 ] || { echo "Usage: ./run_bound_larger.sh <label> <runs at the same time> <line> [more lines]" >&2; exit 1; }
LABEL="$1"; JOBS="$2"; shift 2
[[ "$JOBS" =~ ^[1-5]$ ]] || { echo "At most 5 runs at the same time" >&2; exit 1; }
LIMIT="${LIMIT:-3600}"
EXPERIMENTS="${EXPERIMENTS:-AllExperiments.txt}"
[ -f "experiments/$EXPERIMENTS" ] || { echo "experiments/$EXPERIMENTS does not exist" >&2; exit 1; }
export HEAP="${HEAP:-6g}"
mkdir -p ../../runs
OUT="$(cd ../../runs && pwd)/$LABEL"
[ ! -e "$OUT" ] || { echo "$OUT already exists. Nothing was changed." >&2; exit 1; }
COPIES="$PWD/build/copies/$LABEL"
[ ! -e "$COPIES" ] || { echo "$COPIES already exists. Nothing was changed." >&2; exit 1; }
INSTANCES="$(cd ../../data && pwd)"
mkdir -p "$OUT/BPC" "$OUT/logs" "$COPIES"

# The code only checks its limit between two searches: it stops earlier, to have time to write its best plan before the alarm
sed -e "s#./results/test/#$OUT/#" -e 's#"PRINT_IN_CONSOLE">false#"PRINT_IN_CONSOLE">true#' \
	-e "s#\"BAP_TIME_LIMIT_SEC\">3600#\"BAP_TIME_LIMIT_SEC\">$((LIMIT * 11 / 12))#" config/bpc_30_walking.xml > "$OUT/config.xml"
{
	echo "started: $(date)"; echo "git: $(git rev-parse HEAD)"; git status --short .
	echo "runs at the same time: $JOBS, memory of Java: $HEAP, limit: $LIMIT s, instances: $EXPERIMENTS"
	java -version 2>&1; "${GUROBI_HOME:-/Library/gurobi1400/macos_universal2}/bin/gurobi_cl" --version
	sysctl -n machdep.cpu.brand_string; sw_vers
} > "$OUT/versions.txt"
git diff HEAD -- . > "$OUT/code_changes.diff"
echo "line,instance,status,seconds,peak_memory_gb" > "$OUT/runs.csv"

run_one() {
	local line="$1" name copy summary start seconds status memory
	name="$(sed -n "${line}p" "experiments/$EXPERIMENTS" | cut -d';' -f2)"; name="${name%.txt}"
	copy="$COPIES/$line"
	mkdir -p "$copy/build" "$copy/output" "$copy/config" "$copy/instances"
	cp -R build/classes "$copy/build/classes"
	cp -R lib experiments run.sh "$copy/"
	cp "$OUT/config.xml" "$copy/config/run.xml"
	ln -s "$INSTANCES" "$copy/instances/Cabrera_30"
	start=$(perl -MTime::HiRes=time -e 'print time')
	# The alarm stops Java itself: run.sh replaces its process with Java
	(cd "$copy" && caffeinate -i /usr/bin/time -l perl -e 'alarm shift; exec @ARGV' "$LIMIT" ./run.sh "$EXPERIMENTS" "$line" run.xml 2) \
		> "$OUT/logs/$name.log" 2>&1 < /dev/null || true
	seconds=$(perl -MTime::HiRes=time -e "printf '%.2f', time-$start")
	summary="$OUT/BPC/$name/Summary.txt"
	memory=$(awk '/maximum resident set size/{printf "%.1f", $1/1024^3}' "$OUT/logs/$name.log")
	status=stopped
	if [ -f "$summary" ] && ! grep -qi exception "$OUT/logs/$name.log" && grep -qx 'CheckBestSolution:ok' "$summary"; then
		if grep -qx 'Finished:true' "$summary"; then status=completed; else status=time_limit; fi
	fi
	echo "$line,$name,$status,$seconds,$memory" | tee -a "$OUT/runs.csv"
}

for line in "$@"; do
	while [ "$(jobs -rp | wc -l)" -ge "$JOBS" ]; do sleep 1; done
	run_one "$line" &
done
wait
echo "finished: $(date)" >> "$OUT/versions.txt"
