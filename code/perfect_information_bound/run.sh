#!/bin/bash
# Runs the bound for one instance: ./run.sh <experiments file> <line> <configuration> [1: linear relaxation (default), 2: branch and price]
# Example: ./run.sh Experiments30.txt 50 bpc_30.xml
# Memory of Java: HEAP=6g ./run.sh ... (default 10g)
# Run ./build.sh first. An error may still end with status 0: check that Summary.txt exists and is new.
set -euo pipefail
cd "$(dirname "$0")"

GUROBI_HOME="${GUROBI_HOME:-/Library/gurobi1400/macos_universal2}"
# The uber jar goes last: it is only needed for Guava, which jORLib uses.
JARS="$GUROBI_HOME/lib/gurobi.jar:lib/jorlib-core-1.1.1.jar:lib/slf4j-api-2.0.9.jar:lib/slf4j-jdk14-2.0.9.jar:lib/jorlib-demo-1.1.1-uber.jar"

exec java -Xmx"${HEAP:-10g}" --enable-native-access=ALL-UNNAMED -Djava.library.path="$GUROBI_HOME/lib" \
	-cp "build/classes:$JARS" main.Local_main "$1" "$2" "$3" "${4:-1}"
