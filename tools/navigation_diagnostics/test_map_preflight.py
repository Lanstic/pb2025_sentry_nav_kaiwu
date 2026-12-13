import unittest
from types import SimpleNamespace as Obj
from map_preflight import MapPreflight

def message(t, update=False, **fields):
    header = Obj(frame_id='map', stamp=Obj(sec=t, nanosec=0))
    if update:
        return Obj(header=header, data=[0]*4, **dict(dict(x=0,y=0,width=2,height=2), **fields))
    position = Obj(x=-2.,y=-1.)
    origin = Obj(position=position, orientation=Obj(x=0.,y=0.,z=0.,w=1.))
    return Obj(header=header, data=[0]*8, info=Obj(width=4,height=2,resolution=1.,origin=origin))

class TestMapPreflight(unittest.TestCase):
    def setUp(self):
        self.grid = MapPreflight()

    def test_missing(self):
        with self.assertRaisesRegex(RuntimeError, 'missing'):
            self.grid.bounds(10)

    def test_update_without_full(self):
        self.grid.update(message(10, True),10)
        self.test_missing()

    def test_update_keeps_geometry(self):
        self.grid.full(message(1),10)
        self.grid.update(message(11, True),11)
        self.assertEqual(self.grid.bounds(11.3),(-2.,-1.,2.,1.))

    def test_stale_latched_full(self):
        self.grid.full(message(1),10)
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            self.grid.bounds(10)

    def test_stale_update(self):
        self.grid.full(message(1),1)
        self.grid.update(message(10, True),10)
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            self.grid.bounds(14)

    def test_out_of_bounds(self):
        self.grid.full(message(9),9)
        self.grid.update(message(10,True,x=3),10)
        with self.assertRaises(RuntimeError):
            self.grid.bounds(10)

    def test_wrong_frame(self):
        m = message(10)
        m.header.frame_id='odom'
        self.grid.full(m,10)
        with self.assertRaises(RuntimeError):
            self.grid.bounds(10)

    def test_future(self):
        self.grid.full(message(12),10)
        with self.assertRaises(RuntimeError):
            self.grid.bounds(10)

    def test_reordered(self):
        self.grid.full(message(9),9)
        self.grid.update(message(8,True),10)
        with self.assertRaises(RuntimeError):
            self.grid.bounds(10)

    def test_zero_update_stamp_observed_on_jetson(self):
        self.grid.full(message(9),9)
        self.grid.update(message(0, True),10)
        with self.assertRaisesRegex(RuntimeError, 'stamp'):
            self.grid.bounds(10)
        self.grid.full(message(11),11)
        self.assertEqual(self.grid.bounds(11.5),(-2.,-1.,2.,1.))
