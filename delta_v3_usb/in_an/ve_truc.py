"""Vẽ tem trục X/Y/Z của IMU để in (A4, 300 dpi). In ở tỷ lệ 100%."""
import os
from PIL import Image, ImageDraw, ImageFont

DPI = 300
mm = lambda v: round(v * DPI / 25.4)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
RED, GREEN, BLUE = (210, 30, 30), (20, 140, 40), (30, 70, 200)
page = Image.new('RGB', (mm(210), mm(297)), 'white')
d = ImageDraw.Draw(page)


def text(x, y, s, size, color='black'):
    d.text((mm(x), mm(y)), s, font=ImageFont.truetype(FONT, mm(size)), fill=color, anchor='mm')


def arrow(x0, y0, x1, y1, color, w, head):
    ux, uy = (x1 - x0), (y1 - y0)
    n = (ux * ux + uy * uy) ** 0.5
    ux, uy = ux / n, uy / n
    bx, by = x1 - ux * head, y1 - uy * head
    d.line([mm(x0), mm(y0), mm(bx), mm(by)], fill=color, width=mm(w))
    d.polygon([(mm(x1), mm(y1)), (mm(bx - uy * head * .5), mm(by + ux * head * .5)),
               (mm(bx + uy * head * .5), mm(by - ux * head * .5))], fill=color)


def label(x, y, s, name):
    """Tem vuông cạnh s mm, góc trên trái (x, y). X sang phải, Y lên, Z hướng ra khỏi mặt giấy."""
    d.rounded_rectangle([mm(x), mm(y), mm(x + s), mm(y + s)], radius=mm(s * .08), outline='black', width=mm(.4))
    cx, cy, L = x + s / 2, y + s / 2, s * .34
    arrow(cx, cy, cx + L, cy, RED, s * .035, s * .11)
    arrow(cx, cy, cx, cy - L, GREEN, s * .035, s * .11)
    r = s * .07
    d.ellipse([mm(cx - r), mm(cy - r), mm(cx + r), mm(cy + r)], fill='white', outline=BLUE, width=mm(s * .022))
    q = r * .35
    d.ellipse([mm(cx - q), mm(cy - q), mm(cx + q), mm(cy + q)], fill=BLUE)
    text(cx + L + s * .08, cy, 'X', s * .12, RED)
    text(cx, cy - L - s * .08, 'Y', s * .12, GREEN)
    text(cx - s * .14, cy + s * .12, 'Z', s * .12, BLUE)
    text(cx, y + s - s * .11, name, s * .11)


text(105, 14, 'IMU axis labels - print at 100% scale (no "fit to page")', 5)
text(105, 22, 'Align the X, Y arrows with the X, Y arrows printed on the MPU6500 board', 3.8)
y = 32
for size in (30, 40, 50):
    text(105, y, '{} mm'.format(size), 3.5)
    label(105 - size - 8, y + 5, size, 'FRAME')
    label(105 + 8, y + 5, size, 'EYE')
    y += size + 18
d.line([mm(80), mm(y + 8), mm(130), mm(y + 8)], fill='black', width=mm(.4))
for xx in (80, 130):
    d.line([mm(xx), mm(y + 5), mm(xx), mm(y + 11)], fill='black', width=mm(.4))
text(105, y + 15, 'this line must measure exactly 50 mm', 3.5)

out = os.path.dirname(os.path.abspath(__file__))
page.save(os.path.join(out, 'truc_imu.png'), dpi=(DPI, DPI))
page.save(os.path.join(out, 'truc_imu.pdf'), resolution=DPI)
