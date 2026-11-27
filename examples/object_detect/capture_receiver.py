
import serial
import base64
import binascii
from io import BytesIO
from PIL import Image
from pathlib import Path
from datetime import datetime

import argparse

parser = argparse.ArgumentParser(description="Pedestrian image receiver")
parser.add_argument("--port", default="COM6")
parser.add_argument("--baud", type=int, default=115200)
parser.add_argument("--model", choices=["PICO", "YOLOv8n", "YOLOv9t"])
parser.add_argument("--output", type=Path)
args = parser.parse_args()
PORT, BAUD = args.port, args.baud
CAPTURE_DIR = args.output or Path(__file__).resolve().parent / "captures"
if args.model:
    CAPTURE_DIR = CAPTURE_DIR / args.model
CAPTURE_DIR.mkdir(parents=True, exist_ok=True)

ser = serial.Serial(PORT, BAUD, timeout=2)

buffer = None
width = 0
height = 0
expected_size = 0

print("Pedestrian Detection Receiver")
print(f"Connected to {PORT}")
print(f"Saving images to: {CAPTURE_DIR}")

try:
    while True:
        line = ser.readline()

        if not line:
            continue

        text = line.decode("utf-8", errors="replace").strip()

        if text.startswith("IMG_BEGIN "):
            try:
                _, w, h, size = text.split()

                width = int(w)
                height = int(h)
                expected_size = int(size)

                if width <= 0 or height <= 0 or expected_size <= 0:
                    raise ValueError("Invalid JPEG dimensions or size")

                if expected_size > width * height * 4:
                    raise ValueError("Invalid JPEG size")

                buffer = bytearray()

                print(f"Receiving JPEG: {width} x {height}, {expected_size} bytes")

            except ValueError as error:
                buffer = None
                print(error)

        elif text.startswith("IMG_DATA "):
            if buffer is not None:
                try:
                    _, offset, encoded_data = text.split()

                    if int(offset) != len(buffer):
                        raise ValueError("Missing image chunk")

                    buffer.extend(
                        base64.b64decode(encoded_data, validate=True)
                    )

                    if len(buffer) > expected_size:
                        raise ValueError("Invalid image length")

                except (ValueError, binascii.Error) as error:
                    print(f"Capture failed: {error}")
                    buffer = None

        elif text == "IMG_ABORT":
            print("Image transmission aborted")
            buffer = None

        elif text == "IMG_END":
            if buffer is None:
                continue

            if len(buffer) != expected_size:
                print("Incomplete image received")
                buffer = None
                continue

            try:
                with Image.open(BytesIO(buffer)) as image:
                    if image.format != "JPEG":
                        raise ValueError("Invalid JPEG format")

                    if image.size != (width, height):
                        raise ValueError("Incorrect image dimensions")

                    image.load()

                timestamp = datetime.now().strftime(
                    "%Y%m%d_%H%M%S_%f"
                )

                filename = CAPTURE_DIR / f"detection_{timestamp}.jpg"

                filename.write_bytes(buffer)

                print(
                    f"IMAGE SAVED: {filename.name} "
                    f"({len(buffer)} bytes)"
                )

            except (OSError, ValueError) as error:
                print(f"JPEG saving failed: {error}")

            buffer = None

        elif text:
            print(text)

except KeyboardInterrupt:
    print("Receiver stopped.")

finally:
    ser.close()
