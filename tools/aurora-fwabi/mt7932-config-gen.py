#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Generate or check the MT7932 J7CF input count and file length guard.

The facts count original records. Startup can append PHY-dependent records
after validating the file, so the transmitted count is not the input count.
"""
import argparse
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = 'drivers/net/wireless/mediatek/mt7932/startup.c'
FACTS = Path(__file__).with_name('mt7932-config.json')


def generate(facts):
    for build in ('25G83', '26A428', '26B123', '26B131'):
        if build not in facts:
            raise ValueError(f'missing configuration count for {build}')
    if any(type(n) is not int or n <= 0 for n in facts.values()):
        raise ValueError('invalid configuration count')
    reject = ' && '.join(f'count != {n}' for n in sorted(set(facts.values())))
    return f'''\tret = -EINVAL;
\tif (file->size < 8 || memcmp(file->data, "J7CF", 4))
\t\tgoto out;
\tcount = get_unaligned_le32(file->data + 4);
\tif (({reject}) || file->size != 8 + count * 68)
\t\tgoto out;'''


def tokens(text):
    return re.findall(r'"[^"]*"|\w+|->|!=|&&|\|\||\S', text)


def check(src, facts):
    guard = generate(facts)
    # Check the live validation between input acquisition and allocation.
    text = re.sub(r'/\*.*?\*/|//[^\n]*', lambda m: ' ' + '\n' * m[0].count('\n'), src, flags=re.S)
    functions = re.findall(r'^static int mt_stock_config\([^;{}]*\)\s*\{(.*?)^\}', text, re.M | re.S)
    if len(functions) != 1:
        raise ValueError('expected one mt_stock_config definition')
    start = 'ret = mt_request_input(m, &file, "mediatek/mt7932/config-original.bin");'
    expected = tokens(f'{start} if (ret) return ret; {guard} records = kcalloc(')
    body = tokens(functions[0])
    # The first statement after the local declarations must request the file.
    decl = [i + 3 for i in range(len(body)) if body[i:i + 3] == ['int', 'ret', ';']]
    if len(decl) != 1 or body[decl[0]:decl[0] + len(expected)] != expected:
        raise ValueError('MT7932 configuration admission differs from the generated guard')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    facts = json.loads(FACTS.read_text())
    if args.check:
        check((ROOT / DRIVER).read_text(), facts)
    else:
        print(generate(facts))
