#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C
: "${TMPDIR:?TMPDIR must be a task-local directory}"
compiler="$1"; include="$2"; source="$3"; production="$4"; test_library="$5"; spray="$6"; wire="$7"
scratch=$(mktemp -d "$TMPDIR/p6_boundary_XXXXXX")
"$compiler" -std=c++17 -I"$include" -c "$source" -o "$scratch/forged.o" >"$scratch/friend_compile.log" 2>&1
if "$compiler" "$scratch/forged.o" "$production" "$spray" "$wire" -o "$scratch/forged_prod" >"$scratch/prod_link.log" 2>&1; then
  echo 'FAIL: forged friend linked against the production library' >&2; exit 1
fi
grep -E 'undefined reference|undefined symbol' "$scratch/prod_link.log" >/dev/null
grep -F 'Session::Session' "$scratch/prod_link.log" >/dev/null
"$compiler" "$scratch/forged.o" "$test_library" "$spray" "$wire" -o "$scratch/forged_test" >"$scratch/test_link.log" 2>&1
"$scratch/forged_test"
if nm -C "$production" | grep -F 'Session::Session(' | grep -F 'Rule' >"$scratch/prod_symbols.log"; then
  echo 'FAIL: production library exposes a test rules constructor' >&2; exit 1
fi
nm -C "$test_library" | grep -F 'Session::Session(' | grep -F 'Rule' >"$scratch/test_symbols.log"
echo "PRODUCTION TEST-HOOK BOUNDARY PASS: friend compiled, production link rejected, separate test library linked; logs=$scratch"
