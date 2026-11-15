#!/usr/bin/env python3
"""
Does the NPU on this board run a model?  The checkpoint script for docs/rknn.md.

Run it ON THE ORANGE PI, from the 2026/ folder, inside the vision venv:

    python tests/rknn_smoke.py --model ~/models/yolov8n.rknn
    python tests/rknn_smoke.py --model ~/models/yolov8n.rknn --image ~/models/bus.jpg
    python tests/rknn_smoke.py --model ~/models/yolov8n.rknn --camera 0

What it does, in order - it stops with a plain message at the first thing that fails:
  1. imports the runtime (rknn-toolkit-lite2)
  2. loads the .rknn file and starts the NPU
  3. runs the model on a blank image and prints the shape of everything it returns
  4. times 100 runs and prints frames per second (inference only - no camera, no decoding)
  5. with --image or --camera: decodes boxes (vision/rknn_decode.py), prints them and
     saves the picture with boxes drawn to rknn_smoke_out.jpg

STATUS: written from Rockchip's documentation; not yet run on a board.  Fix it here if a
step turns out wrong, and note the fix in docs/rknn.md.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np


def fail(message):
    print(f"\nFAILED: {message}")
    sys.exit(1)


def main():
    parser = argparse.ArgumentParser(description="NPU smoke test - see docs/rknn.md")
    parser.add_argument("--model", required=True, help="path to a .rknn file built for rk3588")
    parser.add_argument("--image", help="a picture to detect objects in")
    parser.add_argument("--camera", type=int, help="grab one frame from this camera index instead (stop the vision service first)")
    parser.add_argument("--size", type=int, default=640, help="model input size (default 640)")
    parser.add_argument("--cores", choices=["0", "1", "2", "all", "auto"], default="0", help="which NPU core(s)")
    parser.add_argument("--loops", type=int, default=100, help="runs to time")
    parser.add_argument("--conf", type=float, default=0.25, help="confidence threshold for boxes")
    args = parser.parse_args()

    # ---- 1. the runtime
    print("1. importing rknnlite ...")
    try:
        from rknnlite.api import RKNNLite
    except Exception as e:
        fail(f"cannot import rknnlite ({e}).\n   Is the venv active?  pip install rknn-toolkit-lite2   (docs/rknn.md phase 2)")
    print("   ok")

    # ---- 2. load the model, start the NPU
    model = os.path.expanduser(args.model)
    if not os.path.isfile(model):
        fail(f"no such file: {model}")
    core_mask = {"0": RKNNLite.NPU_CORE_0, "1": RKNNLite.NPU_CORE_1, "2": RKNNLite.NPU_CORE_2,
                 "all": RKNNLite.NPU_CORE_0_1_2, "auto": RKNNLite.NPU_CORE_AUTO}[args.cores]
    rknn = RKNNLite()
    print(f"2. loading {model} ...")
    if rknn.load_rknn(model) != 0:
        fail("load_rknn failed.  The file is not an RKNN model, or was built by a much newer toolkit than this runtime.")
    print(f"   starting the NPU, core(s): {args.cores}   (the runtime prints its own and the driver's version here)")
    if rknn.init_runtime(core_mask=core_mask) != 0:
        fail("init_runtime failed.  Usual causes: /usr/lib/librknnrt.so missing or the wrong version, the model was\n"
             "   built for another chip (it must be rk3588), or the kernel has no NPU driver (docs/rknn.md phase 1).")
    print("   ok")

    try:
        # ---- 3. one run, look at what comes back
        blank = np.zeros((1, args.size, args.size, 3), dtype=np.uint8)   # NHWC, RGB, 0..255
        print("3. one inference on a blank image ...")
        outputs = rknn.inference(inputs=[blank])
        if outputs is None:
            fail("inference returned nothing.")
        for i, o in enumerate(outputs):
            print(f"   output {i}: shape {tuple(o.shape)}  dtype {o.dtype}")
        print("   (a Rockchip YOLOv8/11 detector gives 9 outputs: 64, NC and 1 channels at 80x80, 40x40, 20x20)")

        # ---- 4. speed
        print(f"4. timing {args.loops} inferences ...")
        start = time.perf_counter()
        for _ in range(args.loops):
            rknn.inference(inputs=[blank])
        elapsed = time.perf_counter() - start
        print(f"   {elapsed / args.loops * 1000:.1f} ms each = {args.loops / elapsed:.1f} FPS  "
              f"(INFERENCE ONLY, core(s) {args.cores}, {args.size}x{args.size})")

        # ---- 5. real picture -> boxes
        if args.image is None and args.camera is None:
            print("\nNPU works.  Add --image <file> or --camera 0 to see boxes.")
            return
        import cv2
        from vision.rknn_decode import decode, letterbox
        if args.image:
            frame = cv2.imread(os.path.expanduser(args.image))
            if frame is None:
                fail(f"cannot read image {args.image}")
        else:
            cap = cv2.VideoCapture(args.camera)
            ok, frame = cap.read()
            cap.release()
            if not ok:
                fail(f"cannot read camera {args.camera} - is the vision service still running?  (stopcams)")
        square, scale, pad_x, pad_y = letterbox(frame, args.size)
        rgb = cv2.cvtColor(square, cv2.COLOR_BGR2RGB)
        outputs = rknn.inference(inputs=[np.expand_dims(rgb, 0)])
        try:
            detections = decode(outputs, args.size, conf_threshold=args.conf)
        except ValueError as e:
            fail(f"the outputs are not the layout vision/rknn_decode.py understands:\n   {e}")
        print(f"5. {len(detections)} detections above {args.conf}:")
        for d in detections:
            x1, y1, x2, y2 = [(v - p) / scale for v, p in zip(d['box'], (pad_x, pad_y, pad_x, pad_y))]
            print(f"   class {d['class_id']:3d}  score {d['score']:.2f}  box ({x1:.0f}, {y1:.0f}) - ({x2:.0f}, {y2:.0f})")
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            cv2.putText(frame, f"{d['class_id']} {d['score']:.2f}", (int(x1), max(12, int(y1) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        out = "rknn_smoke_out.jpg"
        cv2.imwrite(out, frame)
        print(f"   saved {out}  (COCO class ids: 0 person, 5 bus, 32 sports ball, 56 chair)")
    finally:
        rknn.release()


if __name__ == "__main__":
    main()
