import math
import struct
from types import SimpleNamespace as NS
import zlib

from f1tenth_sym import convert as cv


def marker(id_, action=0, life=0.0, x=1.0, points=()):
    xyz = NS(x=0.1, y=0.1, z=0.1)
    return NS(ns='a', id=id_, action=action, type=4, text='', scale=xyz,
              color=NS(r=1.0, g=0.0, b=0.0, a=1.0), colors=[], points=list(points),
              pose=NS(position=NS(x=x, y=0.0, z=0.0), orientation=NS(x=0., y=0., z=0., w=1.)),
              lifetime=NS(sec=int(life), nanosec=0))


def test_scan_invalid_beams_become_null():
    out = cv.scan_ranges_mm([1.2345, math.inf, math.nan, 0.01, 99.0], 0.05, 25.0)
    assert out == [1234, None, None, None, None]
    assert cv.scan_ranges_mm([0.0, 2.0], 0.0, 25.0) == [None, 2000]  # 0 is 'no return'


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


def test_points_of_scan_cloud_and_grid():
    scan = NS(ranges=[1.0, math.inf, 2.0], range_min=0.1, range_max=10.0, angle_min=0.0,
              angle_increment=math.pi / 2)
    assert cv.scan_points((1.0, 0.0, math.pi / 2), scan) == [[1.0, 1.0], [1.0, -2.0]]
    fields = [NS(name=n, offset=o, datatype=7) for n, o in (('x', 0), ('y', 4), ('z', 8))]
    cloud = NS(fields=fields, is_bigendian=False, point_step=16, width=2, height=1,
               data=struct.pack('<8f', 1, 2, 0, 0, 3, 4, 0, 0))
    assert cv.cloud_points((10.0, 0.0, 0.0), cloud) == [[11.0, 2.0], [13.0, 4.0]]
    origin = NS(position=NS(x=-1.0, y=0.0), orientation=NS(x=0., y=0., z=0., w=1.))
    grid = NS(info=NS(width=3, height=2, resolution=0.5, origin=origin),
              data=[0, 100, -1, 0, 0, 90])
    assert cv.wall_points((0.0, 0.0, 0.0), grid) == [[-0.25, 0.25], [0.25, 0.75]]


def test_values_of_any_message():
    class Msg:
        def __init__(self, **k):
            self.__dict__.update(k)

        def get_fields_and_field_types(self):
            return dict.fromkeys(self.__dict__)
    out = cv.values_out(Msg(speed=1.23456, on=True, name='a', bad=math.nan,
                            list=[1.0, 2.0, 3.0, 4.0], items=[Msg(id=7)]))
    assert out == {'speed': 1.2346, 'on': True, 'name': 'a', 'bad': 'nan',
                   'list': '4: 1.0, 2.0, 3.0, ...', 'items': '1 items', 'items[0].id': 7}
