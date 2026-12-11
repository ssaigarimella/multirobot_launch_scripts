#!/usr/bin/env python3
"""flight_video_stills.py - the paper's photographs of the vehicles in flight, taken
as frames of the field video "Test Flight #1.mp4" (640 x 360, 29.97 fps, 143.7 s).

    python3 viz/flight_video_stills.py ["Test Flight #1.mp4"] [out_dir]

Writes <out_dir>/field_flight_photos.jpg (2 x 2 panel, each frame enlarged 2x with
Lanczos resampling and otherwise untouched, panel letters added) and the four
frames as PNG at native size. Frames were chosen by eye from every frame of the
video around each moment (sharpest frame with the vehicle largest):

  (a) frame 1229, 41.01 s   one vehicle close, the course behind it
  (b) frame 2573, 85.85 s   one vehicle over the course, boxes and cones below
  (c) frame 1672, 55.79 s   one vehicle passing a cardboard obstacle
  (d) frame  433, 14.45 s   two vehicles in the air together
"""
import os
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FRAMES = [('a', 1229), ('b', 2573), ('c', 1672), ('d', 433)]
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def frame(video, n, path):
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', video, '-vf', "select='eq(n\\,%d)'" % n,
                    '-vsync', '0', '-frames:v', '1', path], check=True)


def main():
    video = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'Test Flight #1.mp4')
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, 'reports', 'paper', 'figures')
    os.makedirs(out, exist_ok=True)
    gap, k = 12, 2
    W, H = 640 * k, 360 * k
    sheet = Image.new('RGB', (2 * W + gap, 2 * H + gap), 'white')
    d = ImageDraw.Draw(sheet)
    font = ImageFont.truetype(FONT, 44)
    with tempfile.TemporaryDirectory() as td:
        for i, (letter, n) in enumerate(FRAMES):
            p = os.path.join(td, '%s.png' % letter)
            frame(video, n, p)
            im = Image.open(p).convert('RGB')
            assert im.size == (640, 360), im.size
            im.save(os.path.join(out, 'field_flight_%s_frame%04d.png' % (letter, n)))
            x, y = (i % 2) * (W + gap), (i // 2) * (H + gap)
            sheet.paste(im.resize((W, H), Image.LANCZOS), (x, y))
            d.rectangle([x, y, x + 86, y + 70], fill='white')
            d.text((x + 12, y + 8), '(%s)' % letter, fill='black', font=font)
    dst = os.path.join(out, 'field_flight_photos.jpg')
    sheet.save(dst, quality=93, dpi=(300, 300))
    print('wrote', dst, sheet.size)


if __name__ == '__main__':
    main()
