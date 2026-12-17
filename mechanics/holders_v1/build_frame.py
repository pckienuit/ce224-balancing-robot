"""Sinh STL khung xe cân bằng CE224. Chạy: uv run --with manifold3d python mechanics/build_frame.py

Kích thước motor lấy từ bản vẽ JGA25-370 (2 lỗ M3 cách 17 mm sâu 4.5 mm, gờ Ø7x2.5,
hộp số Ø25, thân Ø24.4x31, đuôi encoder 8.7) + Hshop (hộp số 280RPM dài 19 mm).
Chưa in, chưa lắp thử: đo motor thật trước khi in hàng loạt.
"""
import os
import struct

import numpy as np
from manifold3d import CrossSection, Manifold

OUT = os.path.dirname(os.path.abspath(__file__))

# --- tham số ---
PLATE_X, PLATE_Y, PLATE_T = 140.0, 80.0, 3.0   # tấm sàn, X = phương trục bánh
PITCH = 10.0                                   # lưới lỗ M3
HOLE_R = 1.7                                   # lỗ thông M3 (Ø3.4)
GEAR_R = 12.5                                  # hộp số Ø25
AXIS_Z = 18.0                                  # tâm trục motor trên mặt đế gá
FACE_T, FACE_H, BRK_W, BASE_D, BASE_T = 3.0, 34.0, 34.0, 26.0, 4.0
BASE_HOLE_Y = 15.0                             # lỗ đế gá cách mặt ngoài 15 mm
MOTOR_BEHIND_FACE = 19.0 + 31.0 + 8.7          # hộp số + thân + encoder


def cyl_y(r, y0, y1, x, z, seg=48):
    """Trụ dọc trục Y. rotate X -90: (x,y,z) -> (x,z,-y)."""
    return Manifold.cylinder(y1 - y0, r, r, circular_segments=seg).rotate([-90, 0, 0]).translate([x, y0, z])


def cyl_z(r, z0, z1, x, y, seg=24):
    return Manifold.cylinder(z1 - z0, r, r, circular_segments=seg).translate([x, y, z0])


def mesh_of(m):
    me = m.to_mesh()
    return np.asarray(me.vert_properties)[:, :3].astype(float), np.asarray(me.tri_verts)


def volume(m):
    v, t = mesh_of(m)
    if len(t) == 0:
        return 0.0
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    return float(abs(np.einsum("ij,ij->i", a, np.cross(b, c)).sum()) / 6.0)


def bounds(m):
    v, _ = mesh_of(m)
    return v.min(axis=0), v.max(axis=0)


def write_stl(m, name):
    v, t = mesh_of(m)
    path = os.path.join(OUT, name)
    with open(path, "wb") as f:
        f.write(b"\0" * 80)
        f.write(struct.pack("<I", len(t)))
        for tri in t:
            p0, p1, p2 = v[tri[0]], v[tri[1]], v[tri[2]]
            n = np.cross(p1 - p0, p2 - p0)
            ln = np.linalg.norm(n)
            n = n / ln if ln > 0 else n
            f.write(struct.pack("<12fH", *n, *p0, *p1, *p2, 0))
    return path


def stl_bounds(path):
    raw = open(path, "rb").read()
    n = struct.unpack("<I", raw[80:84])[0]
    rec = np.frombuffer(raw[84:84 + 50 * n], dtype=np.dtype([("f", "<f4", 12), ("a", "<u2")]))
    pts = rec["f"][:, 3:].reshape(-1, 3)
    return pts.min(axis=0), pts.max(axis=0)


def bracket(axis_z=AXIS_Z):
    """Gá chữ L. Mặt ngoài tại Y=0, motor nằm phía +Y trên đế, trục motor dọc Y."""
    base = Manifold.cube([BRK_W, BASE_D, BASE_T]).translate([-BRK_W / 2, 0, 0])
    face = Manifold.cube([BRK_W, FACE_T, FACE_H]).translate([-BRK_W / 2, 0, 0])
    # gân tam giác trong mặt YZ, dày 3 theo X. rotate [90,0,90]: (x,y,z) -> (z,x,y)
    tri = CrossSection([[[FACE_T, BASE_T], [BASE_D - 3, BASE_T], [FACE_T, FACE_H - 4]]])
    rib = Manifold.extrude(tri, 3.0).rotate([90, 0, 90])
    solid = base + face + rib.translate([-BRK_W / 2, 0, 0]) + rib.translate([BRK_W / 2 - 3, 0, 0])
    cut = cyl_y(4.0, -1, FACE_T + 1, 0, axis_z)                      # gờ định vị Ø7 -> lỗ Ø8
    for sx in (-8.5, 8.5):                                           # 2 lỗ M3 cách 17 mm
        cut = cut + cyl_y(HOLE_R, -1, FACE_T + 1, sx, axis_z, seg=24)
    for sx in (-10.0, 10.0):                                         # 2 lỗ bắt xuống sàn
        cut = cut + cyl_z(HOLE_R, -1, BASE_T + 1, sx, BASE_HOLE_Y)
    return solid - cut


def motor_envelope(axis_z=AXIS_Z):
    return cyl_y(GEAR_R + 0.2, FACE_T + 0.01, BASE_D, 0, axis_z)


def plate():
    solid = Manifold.cube([PLATE_X, PLATE_Y, PLATE_T]).translate([-PLATE_X / 2, -PLATE_Y / 2, 0])
    xs = np.arange(-65.0, 65.0 + 0.1, PITCH)
    ys = np.arange(-30.0, 30.0 + 0.1, PITCH)
    cut = None
    for x in xs:
        for y in ys:
            h = cyl_z(HOLE_R, -1, PLATE_T + 1, float(x), float(y))
            cut = h if cut is None else cut + h
    return solid - cut, xs, ys


if __name__ == "__main__":
    old = os.path.join(OUT, "ga25_motor_bracket.stl")
    if os.path.exists(old):
        lo, hi = stl_bounds(old)
        print("STL gá cũ, bounds min/max:", np.round(lo, 2), np.round(hi, 2))

    brk = bracket()
    lo, hi = bounds(brk)
    print("gá mới bounds:", np.round(lo, 2), np.round(hi, 2), "V=%.0f mm3" % volume(brk))
    assert np.allclose(lo, [-17, 0, 0], atol=1e-3) and np.allclose(hi, [17, BASE_D, FACE_H], atol=1e-3), "gá lệch khối bao"
    hit = volume(brk ^ motor_envelope())
    print("giao gá mới với motor Ø25.4: %.3f mm3" % hit)
    assert hit < 1e-6, "motor cấn gá"
    hit_old = volume(bracket(axis_z=16.0) ^ motor_envelope(axis_z=16.0))
    print("giao nếu tâm trục 16 mm như bản cũ: %.1f mm3" % hit_old)
    assert hit_old > 0, "phép kiểm cấn không bắt được lỗi cũ"

    pl, xs, ys = plate()
    lo, hi = bounds(pl)
    print("tấm sàn bounds:", np.round(lo, 2), np.round(hi, 2), "V=%.0f mm3" % volume(pl))
    assert np.allclose(hi - lo, [PLATE_X, PLATE_Y, PLATE_T], atol=1e-3)
    full = PLATE_X * PLATE_Y * PLATE_T
    holes = len(xs) * len(ys)
    assert abs(volume(pl) - (full - holes * np.pi * HOLE_R**2 * PLATE_T)) < 0.01 * full, "thiếu/thừa lỗ lưới"

    # gá đặt trên sàn: mặt ngoài trùng mép sàn, lỗ đế phải rơi đúng lưới
    hole_x = PLATE_X / 2 - BASE_HOLE_Y
    assert any(abs(hole_x - x) < 1e-6 for x in xs) and any(abs(10.0 - y) < 1e-6 for y in ys), "lỗ gá lệch lưới"
    gap = 2 * (PLATE_X / 2 - FACE_T - MOTOR_BEHIND_FACE)
    print("khe giữa hai đuôi encoder: %.1f mm" % gap)
    assert gap > 10, "hai motor chạm đuôi"
    print("khoảng sáng gầm với bánh 65: %.1f mm" % (32.5 - AXIS_Z - PLATE_T))

    print("ghi:", write_stl(brk, "ga25_motor_bracket.stl"))
    print("ghi:", write_stl(pl, "frame_plate_140x80.stl"))
