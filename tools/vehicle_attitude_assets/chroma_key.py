"""Chroma-keys a flat green (#00FF00) background to alpha transparency and
auto-crops to the opaque silhouette's bounding box (with a small margin).

Usage: python chroma_key.py <input.png> <output.png> [margin_px]
"""
import sys
from PIL import Image

def chroma_key(path_in, path_out, margin=6):
    img = Image.open(path_in).convert("RGB")
    w, h = img.size
    px = img.load()
    out = Image.new("RGBA", (w, h))
    out_px = out.load()

    lo, hi = 20, 70  # greenness band for anti-aliased edge falloff

    min_x, min_y, max_x, max_y = w, h, -1, -1
    for y in range(h):
        for x in range(w):
            r, g, b = px[x, y]
            greenness = g - max(r, b)
            if greenness <= lo:
                a = 255
            elif greenness >= hi:
                a = 0
            else:
                a = int(255 * (1 - (greenness - lo) / (hi - lo)))
            out_px[x, y] = (r, g, b, a)
            if a > 10:
                if x < min_x: min_x = x
                if x > max_x: max_x = x
                if y < min_y: min_y = y
                if y > max_y: max_y = y

    min_x = max(0, min_x - margin)
    min_y = max(0, min_y - margin)
    max_x = min(w - 1, max_x + margin)
    max_y = min(h - 1, max_y + margin)
    cropped = out.crop((min_x, min_y, max_x + 1, max_y + 1))
    cropped.save(path_out)
    print(f"{path_in}: {w}x{h} -> cropped {cropped.size[0]}x{cropped.size[1]} bbox=({min_x},{min_y},{max_x},{max_y})")

if __name__ == "__main__":
    margin = int(sys.argv[3]) if len(sys.argv) > 3 else 6
    chroma_key(sys.argv[1], sys.argv[2], margin)
