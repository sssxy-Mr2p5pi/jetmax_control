"""Inspect or rebind only the 038f:6001 wide camera with UVC bandwidth estimation."""
import argparse
import os
from pathlib import Path

DRIVER = Path('/sys/bus/usb/drivers/uvcvideo')
QUIRKS = Path('/sys/module/uvcvideo/parameters/quirks')
USB = Path('/sys/bus/usb/devices')


def interface():
    matches = []
    for device in USB.iterdir():
        if not (device / 'idVendor').exists():
            continue
        if (device / 'idVendor').read_text().strip() != '038f' or (device / 'idProduct').read_text().strip() != '6001':
            continue
        for item in USB.glob(device.name + ':*'):
            if (item / 'bInterfaceClass').read_text().strip() == '0e' and (item / 'bInterfaceSubClass').read_text().strip() == '01':
                matches.append(item)
    if len(matches) != 1:
        raise SystemExit('Expected exactly one 038f:6001 UVC control interface')
    return matches[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('check', 'apply', 'restore'), default='check', nargs='?')
    args = parser.parse_args()
    target = interface()
    original = QUIRKS.read_text().strip()
    print('wide camera', target.name, 'module setting', original, flush=True)
    if args.mode == 'check':
        return
    if os.geteuid() != 0:
        raise SystemExit('This driver rebind needs sudo on the Nano')
    if (target / 'driver').resolve() != DRIVER.resolve():
        raise SystemExit('The selected wide camera is not bound to uvcvideo')
    normal = int(original, 0)
    # UINT_MAX selects the kernel device table. FIX_BANDWIDTH applies to raw YUYV.
    setting = (0 if normal == 0xffffffff else normal) | 0x80
    (DRIVER / 'unbind').write_text(target.name)
    try:
        if args.mode == 'apply':
            QUIRKS.write_text(str(setting))
        (DRIVER / 'bind').write_text(target.name)
    finally:
        if QUIRKS.read_text().strip() != original:
            QUIRKS.write_text(original)
        if not (target / 'driver').exists():
            (DRIVER / 'bind').write_text(target.name)
    print('Wide camera rebound. Module setting restored to', QUIRKS.read_text().strip(), flush=True)


if __name__ == '__main__':
    main()
