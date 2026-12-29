set(DGTAL_BENCH_SRC
    benchmarkDigitalSetByOctree
    benchmarkHyperRectDomain
    benchmarkHyperRectDomain-catch
    benchmarkHyperRectDomain-google
    benchmarkSetContainer
    benchmarkDigitalSetMemory
)

foreach(FILE ${DGTAL_BENCH_SRC})
    DGtal_add_benchmark(${FILE})
endforeach()
