set(DGTAL_BENCH_SRC
    pConvexity-benchmark
    benchmarkPlanarHull
)

foreach(FILE ${DGTAL_BENCH_SRC})
    DGtal_add_benchmark(${FILE})
endforeach()
