"""Dedicated Ultralytics interpreter so the ROS process keeps its system NumPy."""
from contextlib import redirect_stdout
import json
import sys
import numpy as np
from ultralytics import YOLO

with redirect_stdout(sys.stderr):
    model = YOLO(sys.argv[1])
while True:
    data = sys.stdin.buffer.read(480*640*3)
    if len(data) != 480*640*3:
        break
    with redirect_stdout(sys.stderr):
        frame = np.frombuffer(data, np.uint8).reshape(480,640,3)
        result = model.predict(frame, verbose=False, classes=[0], conf=.50, device='cpu')[0]
    print(json.dumps(result.boxes.data.tolist()), flush=True)
