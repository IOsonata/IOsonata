# Run after the results screen appears and the debugger has halted the CPU.
if g_LvglBenchmarkResults == 0
  echo Benchmark results are not ready.\n
else
  set $scene = g_LvglBenchmarkResults
  printf "Scene,CPU_percent,FPS,render_ms,flush_ms\n"
  while $scene->create_cb != 0
    set $samples = $scene->measurement_cnt
    if $samples > 0
      printf "%s,%u,%u,%u,%u\n", $scene->name, $scene->cpu_avg_usage / $samples, $scene->fps_avg / $samples, $scene->render_avg_time / $samples, $scene->flush_avg_time / $samples
    else
      printf "%s,N/A,N/A,N/A,N/A\n", $scene->name
    end
    set $scene = $scene + 1
  end
end
