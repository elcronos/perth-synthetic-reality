"""Draw the alphabet of London Court's signs: capitals and small letters of an open blackletter font, 64 px a cell.

Usage: python streets/blackletter.py FONT.woff streets/blackletter.gz
The font is Manufacturing Consent (SIL Open Font License 1.1, see CREDITS.md).
"""

import io
import string
import sys

import numpy as np
from fontTools.ttLib import TTFont
from PIL import Image, ImageDraw, ImageFont

from pack import write

CELL, CAP, BASE = 64, 34, 47  # as in src/street_font.hpp

if __name__ == "__main__":
    font = TTFont(sys.argv[1])
    font.flavor = None
    raw = io.BytesIO()
    font.save(raw)

    def load(size):
        raw.seek(0)
        return ImageFont.truetype(raw, size)

    box = load(1000).getbbox("H", anchor="ls")
    face = load(CAP * 1000 / -box[1])
    # The signs' letters take codes that Latin-1 leaves to control characters.
    codes = list(range(1, 27)) + list(range(128, 154)) + [27, 28, 29, 30]
    cells, advance = [], []
    for ch in string.ascii_uppercase + string.ascii_lowercase + "&'.-":
        a = face.getlength(ch)
        im = Image.new("L", (CELL, CELL))
        ImageDraw.Draw(im).text((4, BASE), ch, 255, face, anchor="ls")
        cells.append(np.asarray(im).ravel())
        advance.append(a)
    print(write(sys.argv[2], {"codes": np.array(codes, "u1"), "advance": np.array(advance, "f4"), "cells": np.array(cells, "u1")}))
    sheet = np.vstack([np.hstack([c.reshape(CELL, CELL) for c in cells[k:k + 14]]) for k in range(0, 56, 14)])
    Image.fromarray(sheet).save("/tmp/blackletter.png")
