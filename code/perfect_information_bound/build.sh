#!/bin/bash
# Compiles the code of the perfect information bound into build/classes, and creates its working folders.
# Uses the Gurobi jar of the installed version.
# For another Gurobi version: GUROBI_HOME=/path/to/gurobi ./build.sh
set -euo pipefail
cd "$(dirname "$0")"

GUROBI_HOME="${GUROBI_HOME:-/Library/gurobi1400/macos_universal2}"
[ -f "$GUROBI_HOME/lib/gurobi.jar" ] || { echo "No gurobi.jar in $GUROBI_HOME/lib" >&2; exit 1; }
JARS="$GUROBI_HOME/lib/gurobi.jar:lib/jorlib-core-1.1.1.jar:lib/slf4j-api-2.0.9.jar"

# The code only creates the last folder of its results (CG/<instance>)
mkdir -p output results/test/CG results/test/BPC

rm -rf build/classes
mkdir -p build/classes
find src -name '*.java' > build/sources.txt
javac --release 17 -encoding UTF-8 -nowarn -d build/classes -cp "$JARS" @build/sources.txt
echo "Compiled $(wc -l < build/sources.txt | tr -d ' ') source files into build/classes"
