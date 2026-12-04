"""Run the fixed-prompt OWL-ViT graph locally on the Pi and time JPEG-to-box."""
import json
from pathlib import Path
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "packages"))

import numpy as np
import onnxruntime as ort
from PIL import Image, ImageDraw


def detect(session, path):
    start = perf_counter()
    with Image.open(path) as source:
        image = source.convert("RGB")
    resized = image.resize((768, 768), Image.Resampling.BICUBIC)
    pixels = np.asarray(resized, dtype=np.float32) / 255
    pixels -= np.array([0.48145466, 0.4578275, 0.40821073], dtype=np.float32)
    pixels /= np.array([0.26862954, 0.26130258, 0.27577711], dtype=np.float32)
    pixels = np.ascontiguousarray(pixels.transpose(2, 0, 1)[None])
    infer_start = perf_counter()
    scores, boxes = session.run(None, {"pixels": pixels})
    infer_end = perf_counter()
    hits = []
    for i in np.flatnonzero(scores >= 0.10):
        x, y, w, h = boxes[i].tolist()
        coords = [round((x-w/2)*image.width), round((y-h/2)*image.height),
                  round((x+w/2)*image.width), round((y+h/2)*image.height)]
        hits.append((round(float(scores[i]), 5), coords))
    return image, hits, {"total_s": round(perf_counter()-start, 3),
                         "inference_s": round(infer_end-infer_start, 3),
                         "best_score": round(float(scores.max()), 5)}


def main(paths):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1
    options.enable_cpu_mem_arena = False
    start = perf_counter()
    session = ort.InferenceSession(str(ROOT / "controller-owlvit-fp32.onnx"),
                                   options, providers=["CPUExecutionProvider"])
    print(json.dumps({"load_s": round(perf_counter()-start, 3),
                      "providers": session.get_providers()}), flush=True)
    for run in range(1, 4):
        for path in paths:
            image, hits, timing = detect(session, path)
            print(json.dumps({"run": run, "image": path.name, **timing,
                              "hits": hits}), flush=True)
            if run == 1:
                draw = ImageDraw.Draw(image)
                for score, box in hits:
                    draw.rectangle(box, outline="lime", width=5)
                    draw.text((box[0], max(0, box[1]-25)), f"Controller {score:.3f}",
                              font_size=22, fill="lime", stroke_width=2, stroke_fill="black")
                if not hits:
                    draw.text((10, 10), "No controller detected", font_size=24,
                              fill="white", stroke_width=2, stroke_fill="black")
                image.save(path.with_stem(path.stem+"-pi"), quality=94)


if __name__ == "__main__":
    main([Path(arg) for arg in sys.argv[1:]])
