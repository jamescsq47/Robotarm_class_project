"""Benchmark YOLOv8s-World v2 with the fixed text prompt 'video game controller'."""
import json
from pathlib import Path
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "owlvit" / "packages"))
import cv2
import numpy as np
import onnxruntime as ort


def detect(session, text, path, upright, threshold):
    start = perf_counter()
    image = cv2.imread(str(path))
    if upright:
        image = cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
    height, width = image.shape[:2]
    scale = 640 / max(height, width)
    small = cv2.resize(image, (round(width * scale), round(height * scale)))
    h, w = small.shape[:2]
    top, left = (640-h)//2, (640-w)//2
    square = np.full((640, 640, 3), 114, dtype=np.uint8)
    square[top:top+h, left:left+w] = small
    pixels = cv2.dnn.blobFromImage(square, 1/255, swapRB=True)
    infer_start = perf_counter()
    output = session.run(None, {"images": pixels, "txt_feats": text})[0][0].T
    infer_end = perf_counter()
    # The exported graph concatenates decoded xywh and sigmoid probabilities.
    scores = output[:, 4]
    best = float(scores.max())
    candidates = output[scores >= threshold]
    boxes = []
    for x, y, bw, bh, _ in candidates:
        boxes.append([(x-bw/2-left)/scale, (y-bh/2-top)/scale, bw/scale, bh/scale])
    hits = []
    if boxes:
        for i in cv2.dnn.NMSBoxes(boxes, candidates[:, 4].tolist(), threshold, 0.45):
            x, y, bw, bh = boxes[i]
            hits.append(([max(0, round(x)), max(0, round(y)),
                          min(width-1, round(x+bw)), min(height-1, round(y+bh))],
                         round(float(candidates[i, 4]), 4)))
    return image, hits, {"total_ms": round(1000*(perf_counter()-start), 1),
                         "network_ms": round(1000*(infer_end-infer_start), 1),
                         "peak": round(best, 5)}


def main(paths, upright, threshold, runs):
    cv2.setNumThreads(1)
    opt = ort.SessionOptions()
    opt.intra_op_num_threads = 4
    opt.inter_op_num_threads = 1
    start = perf_counter()
    text = np.load(ROOT / "controller-text.npy")
    session = ort.InferenceSession(str(ROOT / "yolo.onnx"), opt,
                                   providers=["CPUExecutionProvider"])
    print(json.dumps({"load_s": round(perf_counter()-start, 3)}), flush=True)
    for run in range(runs):
        for path in paths:
            image, hits, timing = detect(session, text, path, upright, threshold)
            print(json.dumps({"run": run, "file": path.name, **timing, "hits": hits}), flush=True)
            if run == 0:
                for (x, y, right, bottom), score in hits:
                    cv2.rectangle(image, (x,y), (right,bottom), (0,255,0), 4)
                    cv2.putText(image, f"Game controller {score:.2f}", (x,max(24,y-6)),
                                cv2.FONT_HERSHEY_SIMPLEX, .7, (0,160,0), 2)
                if not hits:
                    cv2.putText(image, "No controller detected", (10,30),
                                cv2.FONT_HERSHEY_SIMPLEX, .85, (0,200,0), 2)
                suffix = "-upright-yolo.jpg" if upright else "-yolo.jpg"
                if threshold != 0.10:
                    suffix = f"-t{threshold:.2f}" + suffix
                cv2.imwrite(str(ROOT / (path.stem+suffix)), image)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--upright", action="store_true")
    parser.add_argument("--threshold", type=float, default=0.10)
    parser.add_argument("--runs", type=int, default=6)
    parser.add_argument("images", type=Path, nargs="+")
    args = parser.parse_args()
    main(args.images, args.upright, args.threshold, args.runs)
