"""Synthetic scanout checks: a GR2-only image must not hide the native menu."""
from pathlib import Path
import struct
import tempfile
import unittest
from PIL import Image
from firmware_lcd import capture


class LcdTests(unittest.TestCase):
    def test_visible_upper_plane_covers_lower_and_lower_selection_is_transparent(self):
        ram = bytearray(64)
        struct.pack_into('<HH', ram, 0, 0xf800, 0xf800)
        struct.pack_into('<HH', ram, 16, 0x07e0, 0x07e0)
        regs = {}
        for offset, address, selection in ((0x300, 0x20000000, 3), (0x380, 0x20000010, 2)):
            for r,v in ((4,1),(12,address),(16,4<<16),(24,0),(28,1<<16|6<<10),
                        (32,selection),(36,7<<16),(40,40<<16)):
                regs[0xfcff7400+offset+r] = v
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)/'lcd.png'
            capture(lambda a: regs.get(a,0), ram, path)
            self.assertEqual(Image.open(path).getpixel((0,0)), (0,255,0))
            regs[0xfcff7400+0x380+32] = 1
            capture(lambda a: regs.get(a,0), ram, path)
            self.assertEqual(Image.open(path).getpixel((0,0)), (255,0,0))
            regs[0xfcff7400+0x300+12] = 0x30000000
            with self.assertRaisesRegex(ValueError, 'outside guest RAM'):
                capture(lambda a: regs.get(a,0), ram, path)

    def test_argb_popup_uses_pixel_alpha(self):
        ram = bytearray(struct.pack('<HHI', 0x001f, 0x001f, 0x80ff0000))
        regs = {}
        for offset, address, fmt, width, stride in ((0x300,0x20000000,0,2,4),(0x380,0x20000004,4,1,4)):
            for r,v in ((4,1),(12,address),(16,stride<<16),(24,0),
                        (28,fmt<<28|(width-1)<<16|6<<10),(32,3),(36,0),(40,0)):
                regs[0xfcff7400+offset+r]=v
        with tempfile.TemporaryDirectory() as temporary:
            path=Path(temporary)/'lcd.png'
            capture(lambda a: regs.get(a,0),ram,path)
            self.assertEqual(Image.open(path).getpixel((0,0)), (128,0,127))
            self.assertEqual(Image.open(path).getpixel((1,0)), (0,0,255))


if __name__ == '__main__':
    unittest.main()
