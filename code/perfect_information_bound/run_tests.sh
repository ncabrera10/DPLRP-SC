#!/bin/bash
# Tests of the bound with walking, about 1 minute. Run ./build.sh first.
# 1. The pricing finds the same best route as a brute-force search (6000 small random cases)
# 2. The bound equals a linear program with all the routes (3000 cases)
# 3. The exact value of the branch and price equals an integer program with all the routes (1700 cases)
# 4. Only with POLICIES=<folder made by run_experiments.py>: every route of the 18 policies is allowed by the rules of the bound: 90 instances with 30 requests, 180 with 50 and 100
set -euo pipefail
cd "$(dirname "$0")"

GUROBI_HOME="${GUROBI_HOME:-/Library/gurobi1400/macos_universal2}"
JARS="$GUROBI_HOME/lib/gurobi.jar:lib/jorlib-core-1.1.1.jar:lib/slf4j-api-2.0.9.jar:lib/slf4j-jdk14-2.0.9.jar:lib/jorlib-demo-1.1.1-uber.jar"
POLICIES="${POLICIES:-}"

rm -rf build/test-classes build/test-work
mkdir -p build/test-classes build/test-work
javac --release 17 -encoding UTF-8 -d build/test-classes -cp "build/classes:$JARS" $(find test -name '*.java')

run() {
	java -Xmx2g --enable-native-access=ALL-UNNAMED -Djava.library.path="$GUROBI_HOME/lib" -cp "build/test-classes:build/classes:$JARS" "$@"
}
# Each test has its own instances and results. Few iterations of the heuristic for the initial routes, to save time.
bound_test() {
	local work="build/test-work/$1"; shift
	mkdir -p "$work"
	sed -e "s#./instances/Cabrera_30/#./$work/instances/#" -e "s#./results/test/#./$work/results/#" \
		-e 's#"MAX_WD_B2P">0.0#"MAX_WD_B2P">2.5#' -e 's#"MSH_NUM_ITERATIONS">2500#"MSH_NUM_ITERATIONS">80#' config/bpc_30.xml > "$work/config.xml"
	run columnGeneration.BoundTest "$work/config.xml" "$@" 2> "$work/errors.log"
}

pids=()
bound_test 1 pricing 1 3000 & pids+=($!)
bound_test 2 pricing 3001 3000 & pids+=($!)
bound_test 3 bound 1 1500 & pids+=($!)
bound_test 4 bound 1501 1500 & pids+=($!)
bound_test 7 integer 1 1200 WEIGHTS=true & pids+=($!)
bound_test 8 integer 9001 400 WEIGHTS=true REQUESTS=7 & pids+=($!)
bound_test 9 integer 1 100 WEIGHTS=true REQUESTS=8 & pids+=($!)
if [ -n "$POLICIES" ]; then
	for group in high low larger; do
		run columnGeneration.PolicyRoutesTest config/bpc_30.xml "$POLICIES" INSTANCES=$group & pids+=($!)
	done
fi

failed=0
for pid in "${pids[@]}"; do wait "$pid" || failed=1; done
[ $failed = 0 ] && echo "All tests pass" || { echo "SOME TESTS FAILED"; exit 1; }
