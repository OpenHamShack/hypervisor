#!/usr/bin/env python3
"""Loopback-only native-data/LCD evidence on an externally booted hv QEMU.

No QEMU launch, hardware access or firmware writes. Unqualified native LCD and
restart gates fail explicitly, even when fresh callsign delivery succeeds.
"""
import hashlib
import json
import os
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'tools'))
from coverage import Civ
from coverage_705_dv import ROOT, EXPECTED, execute, frames
from coverage_pi4 import Backend, SocketPort
from pidebug import Client


def main():
    out = Path(os.environ.get('ICOM705_QEMU_OUT', ROOT/'private/out/ihv-705dvrx/qemu')).resolve()
    if not out.is_relative_to((ROOT/'private/out').resolve()):
        raise ValueError('QEMU evidence must stay in this checkout private/out/')
    source = {}
    for name in ('clean', 'loss'):
        header = sys.stdin.buffer.read(4)
        if len(header) != 4:
            raise ValueError('missing synthetic fixture size')
        size, = struct.unpack('<I', header)
        if not 0 < size <= 2 << 20:
            raise ValueError('invalid synthetic fixture size')
        data = sys.stdin.buffer.read(size)
        if hashlib.sha256(data).hexdigest() != EXPECTED[name][0]:
            raise ValueError('fixture differs from reviewed host export')
        source[name] = frames(data)
    if sys.stdin.buffer.read(1):
        raise ValueError('trailing fixture data')
    out.mkdir(parents=True, exist_ok=False)
    args = SimpleNamespace(host='127.0.0.1', timeout=10,
        civ_port=int(os.environ.get('ICOM705_QEMU_CIV', '7300')),
        rf_port=int(os.environ.get('ICOM705_QEMU_RF', '7301')))
    control = Client(args.host, int(os.environ.get('ICOM705_QEMU_CONTROL', '7305')))
    def check():
        ok = control.info().get('radio', '').lower() in ('ic705', 'ic-705')
        return ok, 'target is not an IC-705'
    ok, why = check()
    if not ok:
        raise RuntimeError(why)
    b = SimpleNamespace(args=args, out=out, client=control, request=control.request,
        check=check, plan=SimpleNamespace(CIV_TIMEOUT=3), feed=None, captured=[])
    b.grab = lambda destination, name: Backend.grab(b, destination, name)
    b.cv = Civ(0xa4, SocketPort(args.host, args.civ_port, args.timeout))
    try:
        result = execute(b, source)
        (out/'result.json').write_text(json.dumps(result, indent=2)+'\n')
        failed = [name for name, passed in result['checks'].items() if not passed]
        if failed:
            raise AssertionError('unmet native DV receive gates: ' + ', '.join(failed))
        print('PASS: native DV receive gates')
    finally:
        b.cv.port.close()


if __name__ == '__main__':
    main()
