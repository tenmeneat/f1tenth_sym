import math
import struct
from types import SimpleNamespace as NS
import zlib

from f1tenth_web_bridge import convert as cv


def marker(id_, action=0, life=0.0, x=1.0, points=()):
    xyz = NS(x=0.1, y=0.1, z=0.1)
    return NS(ns='a', id=id_, action=action, type=4, text='', scale=xyz,
              color=NS(r=1.0, g=0.0, b=0.0, a=1.0), colors=[], points=list(points),
              pose=NS(position=NS(x=x, y=0.0, z=0.0), orientation=NS(x=0., y=0., z=0., w=1.)),
              lifetime=NS(sec=int(life), nanosec=0))


def test_scan_invalid_beams_become_null():
    out = cv.scan_ranges_mm([1.2345, math.inf, math.nan, 0.01, 99.0], 0.05, 25.0)
    assert out == [1234, None, None, None, None]


def test_png_is_flipped_and_mapped():
    png = cv.grid_png([0, 100, -1, 0], 2, 2)  # bottom row first
    assert png[:8] == b'\x89PNG\r\n\x1a\n'
    assert struct.unpack('>II', png[16:24]) == (2, 2)
    size = struct.unpack('>I', png[33:37])[0]
    assert list(zlib.decompress(png[41:41 + size])) == [0, 205, 255, 0, 255, 0]


def test_marker_points_end_up_in_map_frame():
    out = cv.marker_out(marker(1, points=[NS(x=1.0, y=0.0, z=0.0)]), (10.0, 0.0, math.pi / 2))
    assert out['pose'][:2] == [10.0, 1.0]
    assert out['points'] == [[10.0, 2.0]]


def test_marker_store_delete_and_lifetime():
    s = cv.MarkerStore()
    frame = (0.0, 0.0, 0.0)
    s.apply(marker(1), frame, 0.0)
    s.apply(marker(2, life=1), frame, 0.0)
    s.apply(marker(1, x=5.0), frame, 0.0)
    assert [m['pose'][0] for m in s.items()] == [5.0, 1.0]
    assert not s.expire(0.5)
    assert s.expire(1.5)
    s.apply(marker(1, action=2), frame, 2.0)
    assert s.items() == []
