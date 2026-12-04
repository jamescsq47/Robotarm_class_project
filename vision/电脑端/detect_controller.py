"""Detect a game controller in still images using locally cached OWL-ViT."""
import sys
from pathlib import Path

import torch
from PIL import Image, ImageDraw, ImageFont
from transformers import OwlViTForObjectDetection, OwlViTProcessor


def main(paths):
    model_dir = Path.home() / ".cache" / "controller-owlvit-base-patch32"
    device = "cuda" if torch.cuda.is_available() else "cpu"
    processor = OwlViTProcessor.from_pretrained(model_dir)
    model = OwlViTForObjectDetection.from_pretrained(model_dir).eval().to(device)
    for path in paths:
        image = Image.open(path).convert("RGB")
        inputs = processor(text=[["a video game controller"]], images=image,
                           return_tensors="pt").to(device)
        with torch.inference_mode():
            outputs = model(**inputs)
        result = processor.post_process_grounded_object_detection(
            outputs, threshold=0.10, target_sizes=[(image.height, image.width)]
        )[0]
        draw = ImageDraw.Draw(image)
        font = ImageFont.truetype("arial.ttf", 22)
        for box, score in zip(result["boxes"].tolist(), result["scores"].tolist()):
            x, y, right, bottom = box
            draw.rectangle((x, y, right, bottom), outline="lime", width=5)
            label = f"Game controller  {score:.2f}"
            label_y = max(0, y - 29)
            draw.rectangle((x, label_y, x + draw.textlength(label, font=font) + 8,
                            label_y + 28), fill="black")
            draw.text((x + 4, label_y), label, fill="lime", font=font)
            print(path, [round(v) for v in box], score)
        if not len(result["scores"]):
            draw.rectangle((8, 8, 290, 43), fill="black")
            draw.text((15, 12), "No controller detected", fill="white", font=font)
            print(path, "no detection")
        image.save(path.with_stem(path.stem + "-detected"), quality=94)


if __name__ == "__main__":
    main([Path(arg) for arg in sys.argv[1:]])
