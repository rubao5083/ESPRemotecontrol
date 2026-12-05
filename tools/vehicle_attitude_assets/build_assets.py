"""Generates the LVGL v8 image C arrays for the vehicle attitude indicator.

Produces src/lcd_main/vehicle_attitude_assets.c and .h, hardcoded for this
project's lv_conf.h: LV_COLOR_DEPTH=16, LV_COLOR_16_SWAP=0 (RGB565 little
endian, no byte swap).

Usage: python build_assets.py
"""
import math
import os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, "out")
os.makedirs(OUT_DIR, exist_ok=True)

# ---------------------------------------------------------------------------
# 1) Prepare the user's vehicle photos and the rotating orange reference line.
# ---------------------------------------------------------------------------
FRONT_W = 110
SIDE_W = 150
TOP_W = 46
ROLL_CAUTION_DEG = 25.0
ROLL_DANGER_DEG = 30.0
PITCH_CAUTION_DEG = 30.0
PITCH_DANGER_DEG = 35.0
SCALE_MAX_DEG = 45.0
CAUTION_COLOR = (255, 128, 0)
DANGER_COLOR = (244, 67, 54)

def photo_cutout(path, target_w):
    photo = Image.open(path).convert("RGB")
    mask = Image.new("L", photo.size)
    mask.putdata([
        255 if min(r, g, b) >= 230 and max(r, g, b) - min(r, g, b) <= 25 else 0
        for r, g, b in photo.getdata()
    ])
    ImageDraw.floodfill(mask, (0, 0), 128)
    alpha = mask.point(lambda value: 0 if value == 128 else 255)
    photo.putalpha(alpha)
    bounds = alpha.getbbox()
    if bounds is None:
        raise ValueError(f"Imagem sem veiculo: {path}")
    photo = photo.crop(bounds)
    target_h = round(photo.height * target_w / photo.width)
    return photo.resize((target_w, target_h), Image.LANCZOS)


def attitude_sprite(photo_path, target_w, height):
    car = photo_cutout(photo_path, target_w)
    if car.height > height:
        raise ValueError(f"Veiculo nao cabe no sprite: {photo_path}")
    sprite = Image.new("RGBA", (190, height))
    draw = ImageDraw.Draw(sprite)
    draw.line((0, height // 2, 189, height // 2), fill=(255, 186, 0, 255), width=3)
    sprite.alpha_composite(car, ((sprite.width - car.width) // 2, (height - car.height) // 2))
    return sprite


def scale_color(angle, caution, danger):
    if angle > danger:
        return DANGER_COLOR
    if angle >= caution:
        return CAUTION_COLOR
    return (255, 255, 255)


def color_attitude_scale(background, caution, danger):
    image = background.copy()
    pixels = image.load()
    center = (image.width - 1) / 2
    for y in range(image.height):
        for x in range(image.width):
            dx, dy = x - center, y - center
            radius = math.hypot(dx, dy)
            angle = math.degrees(math.atan2(abs(dy), abs(dx)))
            if 93 <= radius <= 111 and caution <= angle <= 40:
                r, g, b = pixels[x, y]
                if max(r, g, b) >= 45:
                    color = scale_color(angle, caution, danger)
                    pixels[x, y] = tuple(round(v * c / 255) for v, c in zip((r, g, b), color))

    # A escala original termina em 40 graus; prolonga os mesmos tracos ate 45.
    factor = 4
    overlay = Image.new("RGBA", (image.width * factor, image.height * factor))
    draw = ImageDraw.Draw(overlay)
    for direction in (0, 180):
        for sign in (-1, 1):
            arc = []
            for step in range(21):
                angle = math.radians(direction + sign * (40 + step / 4))
                arc.append(((center + 109 * math.cos(angle)) * factor,
                            (center + 109 * math.sin(angle)) * factor))
            draw.line(arc, fill=DANGER_COLOR + (255,), width=factor)
            for deg in (42, 44, SCALE_MAX_DEG):
                angle = math.radians(direction + sign * deg)
                inner = 95 if deg == SCALE_MAX_DEG else 105
                draw.line(((center + inner * math.cos(angle)) * factor,
                           (center + inner * math.sin(angle)) * factor,
                           (center + 109 * math.cos(angle)) * factor,
                           (center + 109 * math.sin(angle)) * factor),
                          fill=DANGER_COLOR + (255,), width=factor)
    image = Image.alpha_composite(image.convert("RGBA"),
                                  overlay.resize(image.size, Image.LANCZOS))
    return image.convert("RGB")


roll_img = attitude_sprite(os.path.join(HERE, "front_photo.jpg"), FRONT_W, 120)
pitch_img = attitude_sprite(os.path.join(HERE, "side_photo.jpg"), SIDE_W, 90)
top_img = photo_cutout(os.path.join(HERE, "top_photo.jpg"), TOP_W)
attitude_bg = Image.open(os.path.join(HERE, "attitude_background.png")).convert("RGB")
compass_bg = Image.open(os.path.join(HERE, "compass_background.png")).convert("RGB")
if attitude_bg.size != (220, 220) or compass_bg.size != (220, 220):
    raise ValueError("Os fundos dos indicadores devem ter 220 x 220 pixels")
roll_bg = color_attitude_scale(attitude_bg, ROLL_CAUTION_DEG, ROLL_DANGER_DEG)
pitch_bg = color_attitude_scale(attitude_bg, PITCH_CAUTION_DEG, PITCH_DANGER_DEG)
roll_img.save(os.path.join(OUT_DIR, "roll_sprite.png"))
pitch_img.save(os.path.join(OUT_DIR, "pitch_sprite.png"))
roll_bg.save(os.path.join(OUT_DIR, "roll_background.png"))
pitch_bg.save(os.path.join(OUT_DIR, "pitch_background.png"))
top_img.save(os.path.join(OUT_DIR, "top_final.png"))
print(f"roll: {roll_img.size}, pitch: {pitch_img.size}, top: {top_img.size}")

# ---------------------------------------------------------------------------
# 2b) Rosa dos ventos transparente, separada do fundo e do veiculo.
# ---------------------------------------------------------------------------
COMPASS_SIZE = 220
COMPASS_N_COLOR = (255, 186, 0, 255)
COMPASS_LETTER_COLOR = (235, 235, 235, 255)

def load_label_font(size):
    for candidate in (r"C:\Windows\Fonts\arialbd.ttf", r"C:\Windows\Fonts\arial.ttf"):
        if os.path.isfile(candidate):
            return ImageFont.truetype(candidate, size)
    return ImageFont.load_default()

def make_compass_rose(size):
    factor = 4
    img = Image.new("RGBA", (size * factor, size * factor))
    draw = ImageDraw.Draw(img)
    cx = cy = size * factor / 2
    r = 104 * factor
    draw.ellipse([cx - r, cy - r, cx + r, cy + r],
                 outline=(220, 220, 220, 255), width=factor)

    for deg in range(0, 360, 10):
        rad = math.radians(deg - 90)
        major = deg % 30 == 0
        r1 = r - (11 if major else 5) * factor
        x1, y1 = cx + r1 * math.cos(rad), cy + r1 * math.sin(rad)
        x2, y2 = cx + r * math.cos(rad), cy + r * math.sin(rad)
        draw.line([x1, y1, x2, y2], fill=COMPASS_LETTER_COLOR, width=factor)

    font = load_label_font(20 * factor)
    labels = {
        "N": (0, COMPASS_N_COLOR), "L": (90, COMPASS_LETTER_COLOR),
        "S": (180, COMPASS_LETTER_COLOR), "O": (270, COMPASS_LETTER_COLOR),
    }
    for letter, (deg, color) in labels.items():
        rad = math.radians(deg - 90)
        lr = 70 * factor
        x, y = cx + lr * math.cos(rad), cy + lr * math.sin(rad)
        bbox = draw.textbbox((0, 0), letter, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        draw.text((x - tw / 2 - bbox[0], y - th / 2 - bbox[1]), letter, font=font, fill=color)
    return img.resize((size, size), Image.LANCZOS)

compass_rose = make_compass_rose(COMPASS_SIZE)
compass_rose.save(os.path.join(OUT_DIR, "compass_rose_final.png"))
print(f"compass rose texture: {compass_rose.size}")

# ---------------------------------------------------------------------------
# 3) Convert to LVGL v8 "lv_img_dsc_t" C arrays (RGB565 LE, no swap).
# ---------------------------------------------------------------------------

def rgb565_bytes(r, g, b):
    val = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    return val & 0xFF, (val >> 8) & 0xFF

def emit_c_array(sym_name, img, with_alpha, out_c, out_h, guard):
    w, h = img.size
    px = img.load()
    bpp = 3 if with_alpha else 2
    lines = []
    for y in range(h):
        row = []
        for x in range(w):
            if with_alpha:
                r, g, b, a = px[x, y]
            else:
                r, g, b = px[x, y]
                a = 255
            lo, hi = rgb565_bytes(r, g, b)
            if with_alpha:
                row.append(f"0x{lo:02x},0x{hi:02x},0x{a:02x}")
            else:
                row.append(f"0x{lo:02x},0x{hi:02x}")
        lines.append(",".join(row) + ",")
    data_size = w * h * bpp
    cf = "LV_IMG_CF_TRUE_COLOR_ALPHA" if with_alpha else "LV_IMG_CF_TRUE_COLOR"
    px_size_macro = "LV_IMG_PX_SIZE_ALPHA_BYTE" if with_alpha else "(LV_COLOR_SIZE / 8)"

    with open(out_c, "a", encoding="utf-8") as f:
        f.write(f'#include "{os.path.basename(out_h)}"\n\n')
        f.write("#if LV_COLOR_DEPTH == 16 && LV_COLOR_16_SWAP == 0\n")
        f.write(f"static const uint8_t {sym_name}_map[] = {{\n")
        for line in lines:
            f.write(line + "\n")
        f.write("};\n\n")
        f.write(f"const lv_img_dsc_t {sym_name} = {{\n")
        f.write("  .header.always_zero = 0,\n")
        f.write(f"  .header.w = {w},\n")
        f.write(f"  .header.h = {h},\n")
        f.write(f"  .data_size = {w} * {h} * {px_size_macro},\n")
        f.write(f"  .header.cf = {cf},\n")
        f.write(f"  .data = {sym_name}_map,\n")
        f.write("};\n")
        f.write("#else\n")
        f.write('#error "vehicle_attitude_assets.c foi gerado so para LV_COLOR_DEPTH=16 e LV_COLOR_16_SWAP=0 (ver lv_conf.h) - regenere com assets/build_assets.py se isso mudar."\n')
        f.write("#endif\n\n")

    with open(out_h, "a", encoding="utf-8") as f:
        f.write(f"extern const lv_img_dsc_t {sym_name};\n")


REPO_SRC = os.path.join(HERE, "..", "..", "src", "lcd_main")
C_PATH = os.path.join(REPO_SRC, "vehicle_attitude_assets.c")
H_PATH = os.path.join(REPO_SRC, "vehicle_attitude_assets.h")

HEADER_GUARD = "VEHICLE_ATTITUDE_ASSETS_H"
with open(H_PATH, "w", encoding="utf-8") as f:
    f.write("// Gerado por tools/vehicle_attitude_assets/build_assets.py - NAO EDITAR A MAO.\n")
    f.write("// Regenere com: python build_assets.py (ver README.md nessa pasta)\n")
    f.write(f"#ifndef {HEADER_GUARD}\n#define {HEADER_GUARD}\n\n")
    f.write('#include "lvgl.h"\n\n')
    for name, value in (("ROLL_CAUTION_DEG", ROLL_CAUTION_DEG),
                        ("ROLL_DANGER_DEG", ROLL_DANGER_DEG),
                        ("PITCH_CAUTION_DEG", PITCH_CAUTION_DEG),
                        ("PITCH_DANGER_DEG", PITCH_DANGER_DEG),
                        ("SCALE_MAX_DEG", SCALE_MAX_DEG)):
        f.write(f"#define ATTITUDE_{name} {value:.1f}f\n")
    f.write("\n")

with open(C_PATH, "w", encoding="utf-8") as f:
    f.write("// Gerado por tools/vehicle_attitude_assets/build_assets.py - NAO EDITAR A MAO.\n")
    f.write("// Regenere com: python build_assets.py (ver README.md nessa pasta)\n\n")

emit_c_array("img_tb_roll", roll_img, True, C_PATH, H_PATH, HEADER_GUARD)
emit_c_array("img_tb_pitch", pitch_img, True, C_PATH, H_PATH, HEADER_GUARD)
emit_c_array("img_tb_top", top_img, True, C_PATH, H_PATH, HEADER_GUARD)
emit_c_array("img_tb_roll_bg", roll_bg, False, C_PATH, H_PATH, HEADER_GUARD)
emit_c_array("img_tb_pitch_bg", pitch_bg, False, C_PATH, H_PATH, HEADER_GUARD)
emit_c_array("img_tb_compass_bg", compass_bg, False, C_PATH, H_PATH, HEADER_GUARD)
emit_c_array("img_tb_compass_rose", compass_rose, True, C_PATH, H_PATH, HEADER_GUARD)

with open(H_PATH, "a", encoding="utf-8") as f:
    f.write(f"\n#endif // {HEADER_GUARD}\n")

print("wrote", C_PATH)
print("wrote", H_PATH)
