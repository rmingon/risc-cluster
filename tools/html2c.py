#!/usr/bin/env python3
import sys

src = sys.argv[1] if len(sys.argv) > 1 else 'mandelbrot/web/index.html'
dst = sys.argv[2] if len(sys.argv) > 2 else 'mandelbrot/master/User/page.h'

out = ['// generated from web/index.html with tools/html2c.py',
       '#ifndef __PAGE_H', '#define __PAGE_H', '',
       'static const char page_html[] =']
for line in open(src).read().splitlines():
    line = line.strip()
    if not line:
        continue
    out.append('    "' + line.replace('\\', '\\\\').replace('"', '\\"') + '\\n"')
out[-1] += ';'
out += ['', '#endif', '']
open(dst, 'w').write('\n'.join(out))
