"""Generate the 4x4 playing surface at 1:1 and its matching robot tags."""
from pathlib import Path
import cv2

OUT = Path(__file__).resolve().parent / "4x4_50"
OUT.mkdir(exist_ok=True)
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
for rid in range(1, 7):
    marker = cv2.aruco.generateImageMarker(dictionary, rid, 420)
    bordered = cv2.copyMakeBorder(marker, 70, 70, 70, 70, cv2.BORDER_CONSTANT, value=255)
    if not cv2.imwrite(str(OUT / f"Robot_ID_{rid:02}.png"), bordered):
        raise OSError("Cannot write robot marker")

# Board coordinates in mm relative to A1. G40..43 use the old anchor centers.
svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1442mm" height="1102mm" viewBox="-270 -100 1442 1102">',
       '<rect x="-270" y="-100" width="1442" height="1102" fill="white"/>']
def line(x1, y1, x2, y2):
    svg.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="black" stroke-width="30"/>')

for pos in (0, 450, 900):
    line(-140, pos, 1040, pos)
    line(pos, 0, pos, 900)
line(0, 0, 900, 900)
line(0, 900, 900, 0)
for mid, (cx, cy) in enumerate(((-230,-60),(1132,-60),(1132,962),(-230,962)), 40):
    cells = cv2.aruco.generateImageMarker(dictionary, mid, 6)
    for row in range(6):
        for col in range(6):
            if cells[row,col] == 0:
                svg.append(f'<rect x="{cx-24+8*col}" y="{cy-24+8*row}" width="8" height="8"/>')
(OUT / "sa_ban_1_1.svg").write_text("\n".join(svg + ["</svg>"]), encoding="utf8")
