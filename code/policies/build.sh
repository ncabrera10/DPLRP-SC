#!/bin/bash
# Compiles the policy code into build/classes, without Maven.
# Uses the Gurobi jar of the installed version.
# For another Gurobi version: GUROBI_HOME=/path/to/gurobi ./build.sh
set -euo pipefail
cd "$(dirname "$0")"

GUROBI_HOME="${GUROBI_HOME:-/Library/gurobi1400/macos_universal2}"
[ -f "$GUROBI_HOME/lib/gurobi.jar" ] || { echo "No gurobi.jar in $GUROBI_HOME/lib" >&2; exit 1; }

rm -rf build/classes
mkdir -p build/classes
find src -name '*.java' > build/sources.txt
javac --release 17 -encoding UTF-8 -nowarn -d build/classes -cp "$GUROBI_HOME/lib/gurobi.jar" @build/sources.txt
echo "Compiled $(wc -l < build/sources.txt | tr -d ' ') source files into build/classes"
