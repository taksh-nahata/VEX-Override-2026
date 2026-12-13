"""Makes src/subsystems/fieldimg.cpp: the EZPATH field picture shrunk to 232 x 232 (RGB565) for the Brain screen map.
Run: python tools/make_fieldimg.py field.png   (a clean EZPATH screenshot where the field frame is x 168..612, y 14..458; the one red start dot is painted out)"""
import sys
import numpy as np
from PIL import Image

a = np.array(Image.open(sys.argv[1]).convert("RGB")).astype(float)
yy, xx = np.mgrid[:a.shape[0], :a.shape[1]]
d = np.hypot(xx - 590, yy - 204)
red = (a[..., 0] > 180) & (a[..., 1] < 60) & (a[..., 2] < 60) & (d < 14)
a[red | (d < 9)] = np.median(a[(d > 10) & (d < 18) & ~red], axis=0)
N = 232
px = np.array(Image.fromarray(a.astype("uint8")).crop((168, 14, 612, 458)).resize((N, N), Image.LANCZOS)).astype(int)
v = ((px[..., 0] >> 3) << 11) | ((px[..., 1] >> 2) << 5) | (px[..., 2] >> 3)
body = ",\n".join(",".join(f"0x{int(x):04X}" for x in row) for row in v)
open("src/subsystems/fieldimg.cpp", "w").write(f"""#include <cstdint>

// The EZPATH field picture, cut to the 144 in field and shrunk to {N} x {N} pixels (1.61 px per in), 16-bit color (RGB565). Made by tools/make_fieldimg.py.
namespace livemap {{
extern const int FIELD_PX;
extern const std::uint16_t FIELD_565[];
const int FIELD_PX = {N};
const std::uint16_t FIELD_565[{N} * {N}] = {{
{body}
}};
}}  // namespace livemap
""")
