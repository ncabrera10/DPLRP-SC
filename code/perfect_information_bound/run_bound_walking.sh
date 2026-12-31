#!/bin/bash
# Bound with walking for the 45 instances with 30 requests and dynamism of 0.75 or more, one at a time.
# Usage: ./run_bound_walking.sh [label] [1: linear relaxation (default), 2: branch and price, the exact maximum] [high (default) or low]
# low: the other 45 instances with 30 requests (dynamism of 0.10, 0.25 and 0.50), each stopped after 1 hour in any case.
# Results in runs/<label>/ (default: bound-walking). Refuses a label that already exists.
# Run ./build.sh first.
set -euo pipefail
cd "$(dirname "$0")"

LABEL="${1:-bound-walking}"
TYPE="${2:-1}"
GROUP="${3:-high}"
case "$GROUP" in high|low) ;; *) echo "The third argument must be high or low" >&2; exit 1 ;; esac
case "$TYPE" in 1) FOLDER=CG ;; 2) FOLDER=BPC ;; *) echo "The type must be 1 or 2" >&2; exit 1 ;; esac
mkdir -p ../../runs
OUT="$(cd ../../runs && pwd)/$LABEL"
[ ! -e "$OUT" ] || { echo "$OUT already exists. Nothing was changed." >&2; exit 1; }
mkdir -p "$OUT/$FOLDER" "$OUT/logs"

# Console printing only adds the log, which shows whether the column generation finished
CONFIG=generated_bound_walking.xml
trap 'rm -f "config/$CONFIG"' EXIT
sed -e "s#./results/test/#$OUT/#" -e 's#"PRINT_IN_CONSOLE">false#"PRINT_IN_CONSOLE">true#' config/bpc_30_walking.xml > "config/$CONFIG"
# low: the code stops after 55 minutes, to have time to write its best plan before the alarm (1 hour, see below)
if [ "$GROUP" = low ]; then
	sed -i '' 's#"BAP_TIME_LIMIT_SEC">3600#"BAP_TIME_LIMIT_SEC">3300#' "config/$CONFIG"
fi
cp "config/$CONFIG" "$OUT/config.xml"
{
	echo "started: $(date)"; echo "git: $(git rev-parse HEAD)"; git status --short .
	java -version 2>&1; "${GUROBI_HOME:-/Library/gurobi1400/macos_universal2}/bin/gurobi_cl" --version
	sysctl -n machdep.cpu.brand_string; sw_vers
} > "$OUT/versions.txt"

echo "line,instance,status,seconds" > "$OUT/runs.csv"
n=0
while IFS=';' read -r file rest; do
	n=$((n+1)); name="${file%.txt}"
	case "$name" in *_0.75_*|*_0.9_*|*_0.95_*) this=high ;; *) this=low ;; esac
	[ "$this" = "$GROUP" ] || continue
	rm -f output/CG.log
	start=$(perl -MTime::HiRes=time -e 'print time')
	# The time limit of the code is only checked between two searches: for low, an alarm of the system also stops the run
	stop=(); [ "$GROUP" = high ] || stop=(perl -e 'alarm shift; exec @ARGV' 3600)
	caffeinate -i ${stop[@]+"${stop[@]}"} ./run.sh Experiments30.txt "$n" "$CONFIG" "$TYPE" > "$OUT/logs/$name.log" 2>&1 < /dev/null || true
	seconds=$(perl -MTime::HiRes=time -e "printf '%.2f', time-$start")
	status=failed
	summary="$OUT/$FOLDER/$name/Summary.txt"
	if [ "$TYPE" = 2 ]; then
		# Finished: the search ended, no error, and the best plan follows the rules
		if [ -f "$summary" ] && ! grep -qi exception "$OUT/logs/$name.log" && grep -qx 'Finished:true' "$summary" \
			&& grep -qx 'CheckBestSolution:ok' "$summary"; then status=completed; fi
		echo "$n,$name,$status,$seconds" | tee -a "$OUT/runs.csv"
		continue
	fi
	cp output/CG.log "$OUT/logs/$name.iterations.log" || true
	# Finished: there is a result, no error (reaching the time limit is an error), and the last search
	# found no new route or the bound cannot improve (for example, it already serves every request)
	if [ -f "$summary" ] && ! grep -qi exception "$OUT/logs/$name.log" \
		&& [ "$(awk -F'\t' 'NF>5{v=($7==0 || $2==$3)} END{print v}' output/CG.log)" = 1 ]; then status=completed; fi
	echo "$n,$name,$status,$seconds" | tee -a "$OUT/runs.csv"
done < <(sed 's/^[0-9]*;//' experiments/Experiments30.txt)
echo "finished: $(date)" >> "$OUT/versions.txt"
