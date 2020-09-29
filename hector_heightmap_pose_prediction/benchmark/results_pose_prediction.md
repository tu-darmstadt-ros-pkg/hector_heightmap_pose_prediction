## 16.12.2022
```
Run on (16 X 4850.19 MHz CPU s)
CPU Caches:
  L1 Data 32K (x8)
  L1 Instruction 32K (x8)
  L2 Unified 512K (x8)
  L3 Unified 32768K (x1)
Load Average: 0.71, 0.94, 0.69
----------------------------------------------------------------------------------
Benchmark                                        Time             CPU   Iterations
----------------------------------------------------------------------------------
BM_plane<float, Flat>/20                      22.2 us         22.2 us        31548
BM_plane<float, Flat>/50                      12.5 us         12.5 us        55818
BM_plane<float, Flat>/100                     19.5 us         19.5 us        35795
BM_plane<float, RandomOrientation>/20          130 us          130 us         5331
BM_plane<float, RandomOrientation>/50         87.6 us         87.6 us         7942
BM_plane<float, RandomOrientation>/100         104 us          104 us         6429
BM_map<float, Flat>                            171 us          171 us         4013
BM_map<float, RandomOrientation>               196 us          196 us         3743
BM_plane<double, Flat>/20                     22.3 us         22.3 us        31428
BM_plane<double, Flat>/50                     12.6 us         12.6 us        55461
BM_plane<double, Flat>/100                    19.7 us         19.7 us        35432
BM_plane<double, RandomOrientation>/20         134 us          134 us         5351
BM_plane<double, RandomOrientation>/50        91.3 us         91.3 us         7733
BM_plane<double, RandomOrientation>/100        108 us          108 us         6473
BM_map<double, Flat>                           259 us          259 us         2670
BM_map<double, RandomOrientation>              210 us          210 us         3319
```
