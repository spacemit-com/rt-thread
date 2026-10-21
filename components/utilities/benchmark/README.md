# Benchmark

Memory bandwidth and latency benchmarks, built into the firmware and run from msh.

## tinymembench

Ported from https://github.com/ssvb/tinymembench (MIT).

```text
tinymembench
```

Runs in a dedicated thread bound to CPU0. Buffer sizes default to 4 MiB
(bandwidth) and 8 MiB (latency) to fit the ~44 MiB RTT heap; override with
`-DTINYMEMBENCH_SIZE=...` in the SConscript.

Changes from upstream:

- time base replaced by `rdtime` at 24 MHz (`common/bench_time.h`)
- framebuffer tests, `/proc/cpuinfo` probing and `posix_memalign`/`madvise`
  paths removed
- `main()` turned into the `tinymembench` msh command
- architecture-specific `.S` files omitted; `get_asm_benchmarks()` returns
  an empty table on RISC-V

## lmbench (subset)

The lmbench suite itself is GPL-2.0 with an additional clause that forbids
publishing results obtained from modified benchmarks. This port therefore
reimplements the measurement methodology of the selected tests instead of
vendoring upstream sources.

```text
lmb_lat_mem_rd [max_kb] [stride]   # pointer-chase load latency, ns/load
lmb_bw_mem [size_kb]               # bzero/bcopy/rd/wr/rdwr, MB/s
                                                  # file-backed frd/fwr/fcp omitted (no filesystem)
lmb_stream [size_kb]               # STREAM copy/scale/add/triad, MB/s
lmb_ctx [threads] [rounds]         # thread switch latency, semaphores
lmb_ctx_pipe [threads] [rounds]    # thread switch latency, pipe ring (N <= 5)
lmb_pipe [count]                   # pipe round-trip latency, us
lmb_bw_pipe [size_kb] [total_kb]   # pipe bandwidth, MB/s (chunk / total)
```

Both run in a thread bound to CPU0 and use `rdtime` as the time base.
`lat_ctx` is adapted to threads: N threads pass a token through semaphores,
all bound to CPU0. It measures thread switching only; there is no address
space switch, so the numbers are not comparable to lmbench process context
switch results.

`lmb_pipe`, `lmb_ctx_pipe` and `lmb_bw_pipe` need the RT-Thread POSIX pipe
implementation, enabled by `RT_USING_POSIX_PIPE` in
`bsp/spacemit/rtconfig.h`. The SConscript drops those files from the build
when that symbol is not defined, so the rest of the suite still builds.

`lmb_bw_pipe` moves a fixed byte count through a pipe with one writer and
one reader thread, both bound to CPU0. Pipe capacity is
`RT_USING_POSIX_PIPE_SIZE` (8 KiB here), so a larger chunk is split inside
the pipe layer; the result reflects that configured capacity.
`lmb_lat_mem_rd` defaults to 4 KiB..8 MiB with a 64-byte stride;
`lmb_bw_mem` defaults to a 4 MiB buffer.
