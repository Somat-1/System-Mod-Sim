#!/bin/bash
# Build the host simulation of longterm_v1 and run every scenario.
#   ./run_sims.sh [out_dir]      (default: test/out)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$HERE/out}"
PY="${PYTHON:-python3}"
mkdir -p "$OUT"
clang++ -std=c++17 -O2 -Wall -Wno-unused-function -I"$HERE/stubs" -o "$OUT/sim" "$HERE/sim.cpp"
CT="$HERE/../sequence/ctable_E5test.csv"
crc() { "$PY" -c "import sys,zlib;print('0x%08X'%zlib.crc32(open(sys.argv[1],'rb').read()))" "$1"; }
# deliberately broken tables with a correct CRC, so that the content checks are reached
"$PY" - "$CT" "$OUT" <<'PY'
import sys
from pathlib import Path
src, out = Path(sys.argv[1]), Path(sys.argv[2])
lines = src.read_text().splitlines()
first = next(i for i, l in enumerate(lines) if l[:1].isdigit())
def edit(name, row, fn):
    l = list(lines)
    f = l[first + row].split(",")
    l[first + row] = fn(f)
    (out / f"{name}.csv").write_text("".join(x + "\n" for x in l))
edit("bad_corr", 6, lambda f: ",".join(f[:6] + ["12.0000", f[7]]))
edit("bad_targets", 4, lambda f: ",".join(f[:1] + ["6"] + f[2:]))
edit("bad_malformed", 10, lambda f: ",".join(f[:3] + ["abc"]))
edit("bad_inconsistent", 1, lambda f: ",".join(f[:5] + [str(int(f[5]) + 1)] + f[6:]))
PY
BAD=()
for b in bad_corr bad_targets bad_malformed bad_inconsistent; do BAD+=("$b" "$OUT/$b.csv" "$(crc "$OUT/$b.csv")"); done
CTCRC="$(crc "$CT")"
for s in full chain_abort upload_check abort_cal abort_check upload_errors boot_active fault_switch reset_wait; do
  if [ "$s" = upload_errors ]; then "$OUT/sim" "$s" "$CT" "$CTCRC" "${BAD[@]}" > "$OUT/$s.log"
  else "$OUT/sim" "$s" "$CT" "$CTCRC" > "$OUT/$s.log"; fi
  echo "$s: $(grep -c '' "$OUT/$s.log") lines, $(tail -1 "$OUT/$s.log")"
done
"$PY" "$HERE/check_sim.py" "$OUT"
