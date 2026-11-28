"""
Prepare images for Edge Impulse.

Output files are named  <label>.<number>.jpg  (e.g. early_blight.0001.jpg).
In Edge Impulse choose "Infer from filename" when uploading, and let it split train/test automatically.

Setup:   pip install pillow
Folders: PlantVillage/<class folder>/*.jpg     (from Kaggle; edit SRC below if your layout differs)
         own_photos/<label>/*.jpg              (photos from YOUR ESP32-S3 camera, incl. 'background')
"""
import random
from pathlib import Path
from PIL import Image

SRC = Path("PlantVillage")        # some Kaggle versions use PlantVillage/color/ - change if needed
OWN = Path("own_photos")
OUT = Path("ei_data")
SIZE = 96                         # model input size (matches the Edge Impulse impulse)
N_PER_CLASS = 400                 # PlantVillage images per class
EXTS = {".jpg", ".jpeg", ".png"}

# PlantVillage folder name -> label used in the sketch (DISEASE_LABELS must match)
CLASSES = {
    "Tomato___healthy": "healthy",
    "Tomato___Early_blight": "early_blight",
    "Tomato___Septoria_leaf_spot": "leaf_spot",
}
# Labels that only come from your own photos
OWN_ONLY = ["background"]

random.seed(42)
OUT.mkdir(exist_ok=True)


def to_square(img: Image.Image) -> Image.Image:
    """Centre-crop to a square, then shrink to SIZE x SIZE."""
    w, h = img.size
    s = min(w, h)
    left, top = (w - s) // 2, (h - s) // 2
    return img.crop((left, top, left + s, top + s)).resize((SIZE, SIZE), Image.LANCZOS)


def list_images(folder: Path):
    if not folder.exists():
        return []
    return sorted(p for p in folder.iterdir() if p.suffix.lower() in EXTS)


def save_all(files, label, start=1):
    n = start
    for p in files:
        try:
            img = to_square(Image.open(p).convert("RGB"))
        except Exception as e:
            print("  skipped", p.name, e)
            continue
        img.save(OUT / f"{label}.{n:04d}.jpg", quality=92)
        n += 1
    return n - 1


labels = list(CLASSES.values()) + OWN_ONLY
for folder_name, label in CLASSES.items():
    files = list_images(SRC / folder_name)
    random.shuffle(files)
    files = files[:N_PER_CLASS]
    count = save_all(files, label)
    own = list_images(OWN / label)
    count = save_all(own, label, start=count + 1)
    print(f"{label}: {count} images ({len(files)} PlantVillage + {len(own)} own)")

for label in OWN_ONLY:
    own = list_images(OWN / label)
    count = save_all(own, label)
    print(f"{label}: {count} images (own photos)")
    if count < 100:
        print("  WARNING: take at least 100 background photos or the rover will spray at random.")

print("Done. Upload everything in", OUT, "to Edge Impulse (Infer from filename, auto split).")
