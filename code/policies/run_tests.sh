#!/bin/bash
# Runs the hand tests in test/ on the compiled code. Run ./build.sh first.
set -euo pipefail
cd "$(dirname "$0")"

GUROBI_HOME="${GUROBI_HOME:-/Library/gurobi1400/macos_universal2}"
CLASSPATH="build/classes:$GUROBI_HOME/lib/gurobi.jar"

rm -rf build/test-classes
mkdir -p build/test-classes
javac --release 17 -encoding UTF-8 -d build/test-classes -cp "$CLASSPATH" $(find test -name '*.java')
instance="$(cd instances/Cabrera && ls | head -1)"
for test in split.BestInsertorTest msh.RoutePotentialTest split.SplitTest simulation.MultiKnapsackTest; do
	echo "$test"
	java -cp "build/test-classes:$CLASSPATH" "$test" config/Cabrera/M-MI-G.xml "$instance"
done
echo msh.FutureRequestsTest
instance="$(cd instances/Cabrera && ls | grep '_0.75_.*_100_' | head -1)"
java -cp "build/test-classes:$CLASSPATH" msh.FutureRequestsTest config/Cabrera/M-MI-G.xml "$instance"
