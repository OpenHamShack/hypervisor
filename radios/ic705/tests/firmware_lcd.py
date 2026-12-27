"""Read-only VDC5 scanout capture, including the stock GR3 popup/menu plane."""
import json
from PIL import Image


def capture(read, ram, destination):
    layers = []
    for plane, offset in enumerate((0x200, 0x900, 0x300, 0x380)):
        regs = {r: read(0xfcff7400 + offset + r) for r in
                (4, 12, 16, 24, 28, 32, 36, 40)}
        if not regs[4] & 1 or regs[32] & 3 not in (2, 3):
            continue
        layers.append(dict(plane=plane, address=regs[12], stride=(regs[16] >> 16) & 0x7fff,
            width=((regs[28] >> 16) & 0x7ff)+1, height=((regs[24] >> 16) & 0x7ff)+1,
            format=regs[28] >> 28, swap=(regs[28] >> 10) & 7, blend=regs[32] & 3 == 3,
            x=(regs[40] >> 16) & 0x7ff, y=(regs[36] >> 16) & 0x7ff))
    if not layers:
        return
    destination.with_suffix('.lcd.json').write_text(json.dumps(layers, indent=2)+'\n')
    screen = Image.new('RGBA', (480, 272), (0, 0, 0, 255))
    ox, oy = layers[0]['x'], layers[0]['y']
    for layer in layers:
        w, h, stride = (layer[k] for k in ('width', 'height', 'stride'))
        fmt = layer['format']
        if fmt not in (0, 1, 4):
            raise ValueError(f'unsupported visible LCD format {fmt}')
        if layer['swap'] != 6:
            raise ValueError(f'unsupported visible LCD byte order {layer["swap"]}')
        bpp = 2 if fmt == 0 else 4
        base = layer['address'] - 0x20000000
        if base < 0 or stride < w*bpp or base+(h-1)*stride+w*bpp > len(ram):
            raise ValueError('LCD plane outside guest RAM')
        raw = b''.join(ram[base+y*stride:base+y*stride+w*bpp] for y in range(h))
        if fmt == 0:
            picture = Image.frombytes('RGB', (w,h), raw, 'raw', 'BGR;16').convert('RGBA')
        else:
            picture = Image.frombytes('RGBA', (w,h), raw, 'raw', 'BGRA')
            if fmt == 1 or not layer['blend']:
                picture.putalpha(255)
        screen.alpha_composite(picture, (layer['x']-ox, layer['y']-oy))
    screen.convert('RGB').save(destination)
