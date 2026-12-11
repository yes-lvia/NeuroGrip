"""Raccoglie le schermate PGM della simulazione in un'unica immagine PNG (scala 3x)."""
import glob, os, sys
from PIL import Image, ImageDraw
files = sorted(glob.glob('screens/*.pgm'))
S, cols = 3, 2
W, H = 128 * S + 20, 64 * S + 40
rows = (len(files) + cols - 1) // cols
sheet = Image.new('RGB', (cols * W, rows * H), (40, 40, 40))
d = ImageDraw.Draw(sheet)
for i, f in enumerate(files):
    im = Image.open(f).convert('L').resize((128 * S, 64 * S), Image.NEAREST)
    rgb = Image.merge('RGB', (im.point(lambda v: v * 0.35), im.point(lambda v: v * 0.85), im))
    x, y = (i % cols) * W + 10, (i // cols) * H + 28
    sheet.paste(rgb, (x, y))
    d.text((x, y - 18), os.path.basename(f)[:-4], fill=(230, 230, 230))
out = sys.argv[1] if len(sys.argv) > 1 else 'schermate_oled.png'
sheet.save(out)
print('Salvato', out)
