"""
Collect training photos from YOUR ESP32-S3 camera, straight to the folders prep_dataset.py expects.

Setup:
  1. Upload the Arduino example CameraWebServer (camera model ESP32S3_EYE, your hotspot name and password).
  2. Open the Serial Monitor and note the IP address, e.g. 192.168.43.57.
  3. Close the browser page that shows the stream (the camera can serve only one client at a time).
  4. On the laptop (same hotspot):   pip install requests

Use:
  python collect_esp32_photos.py <ip> <label> <count> [seconds_between]

Examples:
  python collect_esp32_photos.py 192.168.43.57 healthy 60
  python collect_esp32_photos.py 192.168.43.57 early_blight 60 1.5
  python collect_esp32_photos.py 192.168.43.57 background 100 1

Labels must match the classes: healthy, early_blight, leaf_spot, background.
Between shots, move the printed leaf a little (distance 15-25 cm, small angle changes, different positions).
Photos are saved in own_photos/<label>/ . Then run prep_dataset.py.
"""
import sys
import time
from pathlib import Path

import requests

if len(sys.argv) < 4:
    print(__doc__)
    sys.exit(1)

ip = sys.argv[1]
label = sys.argv[2]
count = int(sys.argv[3])
gap = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0

out = Path("own_photos") / label
out.mkdir(parents=True, exist_ok=True)
start = len(list(out.glob("*.jpg"))) + 1          # never overwrite earlier photos

input(f"Put the '{label}' sample in front of the camera, then press Enter to start {count} photos...")

saved = 0
for i in range(count):
    try:
        r = requests.get(f"http://{ip}/capture", timeout=10)
        if r.status_code == 200 and len(r.content) > 1000:
            (out / f"{label}_{start + i:04d}.jpg").write_bytes(r.content)
            saved += 1
            print(f"saved {saved}/{count}", end="\r")
        else:
            print(f"\nbad response ({r.status_code}), skipping")
    except Exception as e:
        print(f"\nerror: {e}")
    time.sleep(gap)

print(f"\nDone. {saved} photos in {out}")
