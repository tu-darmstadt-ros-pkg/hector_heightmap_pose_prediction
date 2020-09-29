## 16.12.2022
```
Run on (16 X 4850.19 MHz CPU s)
CPU Caches:
  L1 Data 32K (x8)
  L1 Instruction 32K (x8)
  L2 Unified 512K (x8)
  L3 Unified 32768K (x1)
Load Average: 0.50, 0.92, 0.68
--------------------------------------------------------------------------------------------
Benchmark                                                  Time             CPU   Iterations
--------------------------------------------------------------------------------------------
BM_insertBoxFlat<float>                                 13.6 us         13.6 us        50938
BM_insertBox<float>                                      250 us          250 us         2802
BM_insertCylinder<float>                                 158 us          158 us         4427
BM_insertSphere<float, computation_modes::Exact>         113 us          113 us         6309
BM_insertSphere<float, computation_modes::Fast>         92.6 us         92.5 us         7641
BM_computeJasmine2018<float>/2                           631 us          631 us         1125
BM_computeJasmine2018<float>/5                           191 us          191 us         3753
BM_computeJasmine2018<float>/10                         96.0 us         96.0 us         7253
BM_computeJasmine2018<float>/20                         57.2 us         57.2 us        12183
BM_computeJasmine2018<float>/50                         33.6 us         33.6 us        20739
BM_insertBoxFlat<double>                                15.0 us         15.0 us        46719
BM_insertBox<double>                                     254 us          254 us         2861
BM_insertCylinder<double>                                234 us          234 us         3042
BM_insertSphere<double, computation_modes::Exact>        169 us          169 us         4449
BM_insertSphere<double, computation_modes::Fast>         165 us          165 us         4265
BM_computeJasmine2018<double>/2                          775 us          775 us          896
BM_computeJasmine2018<double>/5                          197 us          197 us         3561
BM_computeJasmine2018<double>/10                        99.2 us         99.2 us         7082
BM_computeJasmine2018<double>/20                        59.6 us         59.6 us        11770
BM_computeJasmine2018<double>/50                        35.5 us         35.5 us        19632
```
