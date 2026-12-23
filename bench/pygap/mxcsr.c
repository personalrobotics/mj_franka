/* The calling thread's MXCSR, for bench/pygap/gap_bench.py (x86-64; 0 elsewhere). */
unsigned mjf_gap_mxcsr(void) {
#if defined(__x86_64__)
  return __builtin_ia32_stmxcsr();
#else
  return 0;
#endif
}
