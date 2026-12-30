# AirMouse detector fixture

Six separate static, front-facing views of the Fortress actors at 1.1 m
and 1.5 m camera height, 640×480, 90 degree horizontal FOV. CPU FP32,
person class, Ultralytics 8.4.263. Each number is the strongest score
in that view. A zero means no candidate above the 0.05 reporting threshold.

| Model | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| merged_sar_960 | 0 | 0 | .108 | 0 | 0 | .072 |
| visdrone_baseline | .095 | .365 | .698 | .536 | .354 | .095 |
| yolo11n | .940 | .937 | .934 | .917 | .926 | .929 |

Use yolo11n as the simulator default. This fixture tests visibility and
model selection only. It cannot measure flight recall or false positives.
The fixture reads actor poses for test generation only. Flight code receives
camera pixels and range observations.
