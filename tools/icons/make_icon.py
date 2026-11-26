"""Draw LibreCam's icon: a tracking marker (search-area corners, pattern box, centre cross).

One set of shapes on a 256-unit grid gives every file, so they always match:
  packaging/linux/librecam.svg           the desktop icon (AppImage)
  src/app/resources/librecam.ico         the Windows executable's icon (librecam.rc)
  src/app/resources/librecam_<n>.png     the window icon (Qt resource), n = 16 ... 256

Needs Pillow (a development tool only; nothing here is shipped but the files it writes).
  python tools/icons/make_icon.py
"""
from pathlib import Path

from PIL import Image, ImageDraw

REPO = Path(__file__).resolve().parents[2]
SIZES = (16, 24, 32, 48, 64, 128, 256)

# The app theme's colours (src/app/theme/tokens.hpp).
TILE = "#1F212A"      # kSurface
SEARCH = "#7D8188"    # kStateIdle: the search area
PATTERN = "#009E73"   # kStateTracked: the pattern box
CROSS = "#EAECEF"     # kTextPrimary: the centre


def shapes():
    """(fill, x0, y0, x1, y1) rectangles on the 256 grid, drawn in order over the tile."""
    out = []

    def corners(lo, hi, arm, w, fill):
        for x, y, dx, dy in ((lo, lo, 1, 1), (hi, lo, -1, 1), (lo, hi, 1, -1), (hi, hi, -1, -1)):
            xa, xb = sorted((x, x + dx * arm))
            ya, yb = sorted((y, y + dy * w))
            out.append((fill, xa, ya, xb, yb))  # horizontal arm
            xa, xb = sorted((x, x + dx * w))
            ya, yb = sorted((y, y + dy * arm))
            out.append((fill, xa, ya, xb, yb))  # vertical arm

    corners(36, 220, 44, 12, SEARCH)
    lo, hi, w = 82, 174, 12  # the pattern box, a full square
    out += [(PATTERN, lo, lo, hi, lo + w), (PATTERN, lo, hi - w, hi, hi),
            (PATTERN, lo, lo, lo + w, hi), (PATTERN, hi - w, lo, hi, hi)]
    c, gap, arm, t = 128, 8, 22, 5  # the cross: four arms round an open centre
    out += [(CROSS, c - gap - arm, c - t, c - gap, c + t), (CROSS, c + gap, c - t, c + gap + arm, c + t),
            (CROSS, c - t, c - gap - arm, c + t, c - gap), (CROSS, c - t, c + gap, c + t, c + gap + arm)]
    return out


def svg():
    rects = "\n".join(f'  <rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="{f}"/>'
                      for f, x0, y0, x1, y1 in shapes())
    return ('<svg xmlns="http://www.w3.org/2000/svg" width="256" height="256" viewBox="0 0 256 256">\n'
            f'  <rect width="256" height="256" rx="44" fill="{TILE}"/>\n{rects}\n</svg>\n')


def raster(size):
    big = size * 8 if size < 128 else 2048  # drawn large, then reduced: smooth edges at every size
    s = big / 256
    img = Image.new("RGBA", (big, big), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle((0, 0, big - 1, big - 1), radius=round(44 * s), fill=TILE)
    for f, x0, y0, x1, y1 in shapes():
        d.rectangle((round(x0 * s), round(y0 * s), round(x1 * s) - 1, round(y1 * s) - 1), fill=f)
    return img.resize((size, size), Image.Resampling.LANCZOS)


def main():
    (REPO / "packaging/linux/librecam.svg").write_text(svg(), encoding="utf-8", newline="\n")
    res = REPO / "src/app/resources"
    res.mkdir(parents=True, exist_ok=True)
    images = {n: raster(n) for n in SIZES}
    for n, im in images.items():
        im.save(res / f"librecam_{n}.png", optimize=True)
    images[256].save(res / "librecam.ico", sizes=[(n, n) for n in SIZES])
    print("written:", res, "and packaging/linux/librecam.svg")


if __name__ == "__main__":
    main()
