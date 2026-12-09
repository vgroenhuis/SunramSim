#!/usr/bin/env python3
"""Write js/robots/sunram1PlatformPlate.js from the Sunram 1 platform drawing (Oct27_Delrin_6mm.cdr).

    python3 tools/export_sunram1_platform.py Oct27_Delrin_6mm.cdr > js/robots/sunram1PlatformPlate.js

The plate is a three-armed 'Y' whose arms are 120 degrees apart around (100, -132) in the drawing
(the wing hole grids are the stem grid rotated by +/-120 degrees about that point). Platform frame:
origin at that centre, +x along the stem (down in the drawing), +z up. Needs cdr2xhtml (libcdr-tools).
"""
import json
import subprocess
import sys
from pathlib import Path

CENTRE = (100.0, -132.0)


def to_platform(x, y):
    return [round(-(y - CENTRE[1]), 2), round(x - CENTRE[0], 2)]


def main(path):
    tool = Path(__file__).with_name('cdr_contours.py')
    data = json.loads(subprocess.run([sys.executable, str(tool), path], check=True, capture_output=True, text=True).stdout)
    outline, circles = None, []
    for c in data['contours']:
        if c['circle']:
            cx, cy, r = c['circle']
            circles.append([*to_platform(cx, cy), round(r, 2)])
        elif outline is None or len(c['points']) > len(outline):
            outline = c['points']
    plate = {
        'outline': [to_platform(x, y) for x, y in outline],
        'circles': circles,
        'slots': [],
    }
    print('// Sunram 1 platform plate (6 mm Delrin), generated from "Oct27_Delrin_6mm.cdr" with')
    print('// tools/export_sunram1_platform.py. Millimetres in the platform frame (origin = centre of the')
    print('// three arms, +x along the stem arm, +z up). circles: [cx, cy, r]; outline: closed polyline.')
    print('export const SUNRAM1_PLATFORM_PLATE = ' + json.dumps(plate, separators=(',', ':')) + ';')


if __name__ == '__main__':
    main(sys.argv[1])
