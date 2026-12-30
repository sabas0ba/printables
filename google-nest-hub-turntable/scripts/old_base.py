"""印刷済みの台座 (PR 21 の base.stl) の CadQuery の形。組 B の検査で、回転板との厳密な距離と重なりに使う。

形と寸法は PR 21 の generate.py の make_base と同じで、build.py が output/old-base.stl の体積と外形と照合する。
"""
import cadquery as cq

import params as P

GROOVE_PEAK = P.BASE_GROOVE_WALL + P.BASE_GROOVE_WIDTH / 2


def revolve_profile(points):
    """XZ 平面の (r, z) の輪郭を z 軸まわりに回した立体。"""
    return cq.Workplane("XZ").polyline(points).close().revolve(360, (0, 0, 0), (0, 1, 0))


def old_base():
    c, s = P.OLD_BASE_CHAMFER, P.OLD_SPIGOT_CHAMFER
    land_in, land_out = P.OLD_LAND_R
    spigot_in, spigot_out = P.OLD_SPIGOT_R
    profile = [
        (spigot_in, 0.0),
        (P.OLD_BASE_RADIUS, 0.0),
        (P.OLD_BASE_RADIUS, P.OLD_RIM_TOP - c),
        (P.OLD_BASE_RADIUS - c, P.OLD_RIM_TOP),
        (P.OLD_RIM_R[0], P.OLD_RIM_TOP),
        (P.OLD_RIM_R[0], P.OLD_BASE_TOP),
        (land_out, P.OLD_BASE_TOP),
        (land_out, P.OLD_LAND_TOP),
        (land_in, P.OLD_LAND_TOP),
        (land_in, P.OLD_BASE_TOP),
        (spigot_out, P.OLD_BASE_TOP),
        (spigot_out, P.OLD_SPIGOT_TOP - s),
        (spigot_out - s, P.OLD_SPIGOT_TOP),
        (spigot_in + s, P.OLD_SPIGOT_TOP),
        (spigot_in, P.OLD_SPIGOT_TOP - s),
    ]
    base = revolve_profile(profile)
    # 下面のケーブル溝 (-y 向き、天井は 45° の山形)
    w = P.BASE_GROOVE_WIDTH / 2
    groove = (cq.Workplane("XZ", origin=(0, 1.0, 0))
              .polyline([(-w, -0.1), (w, -0.1), (w, P.BASE_GROOVE_WALL), (0.0, GROOVE_PEAK),
                         (-w, P.BASE_GROOVE_WALL)])
              .close().extrude(P.OLD_BASE_RADIUS + 2.0))
    base = base.cut(groove)
    # 前側 (+y) のストッパの突起
    r0, r1 = P.OLD_BLOCK_R
    bottom, shoulder, peak = P.OLD_BLOCK_Z
    block = (cq.Workplane("YZ", origin=(-P.OLD_BLOCK_WIDTH / 2, 0, 0))
             .polyline([(r0, bottom), (r1, bottom), (r1, shoulder), (P.OLD_BLOCK_RIDGE_R, peak), (r0, shoulder)])
             .close().extrude(P.OLD_BLOCK_WIDTH))
    shape = base.union(block).val().clean()
    assert shape.isValid() and len(shape.Solids()) == 1
    return shape
