#!/usr/bin/env bash
set -euo pipefail

CC="${CC:-cc}"
CFLAGS="-DTG_HOST -O1 -Wall -Wextra -Werror -std=gnu11 -Isrc -Iradio"
OUT="${TMPDIR:-/tmp}/sdr-host-tests"
mkdir -p "${OUT}"

echo "==> Syntax-checking src/*.c"
for f in src/*.c; do
  echo "    cc -fsyntax-only ${f}"
  ${CC} ${CFLAGS} -fsyntax-only "${f}"
done

run_test() {
  local name="$1"
  shift
  echo "==> Building ${name}"
  ${CC} ${CFLAGS} "$@" -o "${OUT}/${name}" -lm -lpthread
  echo "==> Running ${name}"
  "${OUT}/${name}"
}

run_test lock_test      test/lock_test.c      src/lock.c
run_test fft_test       test/fft_test.c       src/fft.c
run_test hdr_test       test/hdr_test.c       src/hdr.c
run_test fastgain_test  test/fastgain_test.c
run_test waterfall_test test/waterfall_test.c src/waterfall.c
run_test ui_state_test  test/ui_state_test.c  src/ui_state.c
run_test bench_test     test/bench_test.c     src/bench.c
run_test df_test        test/df_test.c        src/df.c
run_test phases_test    test/phases_test.c    src/hdr.c src/df.c src/bench.c
run_test e2e_test       test/e2e_test.c       src/fft.c src/hdr.c src/bench.c src/df.c src/waterfall.c

echo "==> All host compile checks and unit tests passed."
