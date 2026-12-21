#!/usr/bin/env python3
"""Turn Quartus's raw bitstream into the Pocket's bitstream.rbf_r.

    python3 src/tools/reverse_rbf.py [input.rbf] [output.rbf_r] [--package <sd_root>]

Defaults: input  src/fpga/output_files/ap_core.rbf
          output dist/Cores/EmDav.MK2/bitstream.rbf_r
--package <sd_root> also copies the result to <sd_root>/Cores/EmDav.MK2/.

The Pocket loads the bitstream with the bit order of every byte reversed
(Analogue "Packaging a core"). Prints size and SHA-256 of both files so a
rebuild that changed nothing is easy to spot (KB-012).
"""
import hashlib
import os
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
CORE_DIR = 'EmDav.MK2'
NAME = 'bitstream.rbf_r'

REV = bytes(int('{:08b}'.format(b)[::-1], 2) for b in range(256))


def main(argv):
    args = [a for a in argv[1:] if not a.startswith('--')]
    pkg = argv[argv.index('--package') + 1] if '--package' in argv else None
    if pkg in args:
        args.remove(pkg)
    src = args[0] if len(args) > 0 else os.path.join(REPO, 'src', 'fpga', 'output_files', 'ap_core.rbf')
    dst = args[1] if len(args) > 1 else os.path.join(REPO, 'dist', 'Cores', CORE_DIR, NAME)

    with open(src, 'rb') as f:
        data = f.read()
    if not data:
        sys.exit('%s is empty' % src)
    out = data.translate(REV)
    os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
    with open(dst, 'wb') as f:
        f.write(out)
    print('%s  %d bytes  sha256 %s' % (src, len(data), hashlib.sha256(data).hexdigest()))
    print('%s  %d bytes  sha256 %s' % (dst, len(out), hashlib.sha256(out).hexdigest()))
    if pkg:
        cdir = os.path.join(pkg, 'Cores', CORE_DIR)
        os.makedirs(cdir, exist_ok=True)
        shutil.copyfile(dst, os.path.join(cdir, NAME))
        print('copied to', os.path.join(cdir, NAME))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
