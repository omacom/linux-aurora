#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check J7CF input validation and reject stale counts, malformed framing and missing checks."""
import argparse
import importlib.util
import json
from pathlib import Path

spec = importlib.util.spec_from_file_location('cfg', Path(__file__).with_name('mt7932-config-gen.py'))
cfg = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cfg)

EDITS = {
    'early': ('ret = mt_request_input(m, &file, "mediatek/mt7932/config-original.bin");',
              'return 0; ret = mt_request_input(m, &file, "mediatek/mt7932/config-original.bin");'),
    'old': ('count != 64', 'count != 63'),
    'new': ('count != 65', 'count != 66'),
    'extra': ('count != 65', 'count != 65 && count != 66'),
    'stride': ('8 + count * 68', '8 + count * 64'),
    'header': ('file->size < 8', 'file->size < 4'),
    'offset': ('count = get_unaligned_le32(file->data + 4)', 'count = get_unaligned_le32(file->data)'),
    'bypass': ('if ((count != 64', 'if (false && (count != 64'),
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=[*EDITS, 'missing', 'future'])
    mutation = parser.parse_args().mutation
    facts = json.loads(cfg.FACTS.read_text())
    src = (cfg.ROOT / cfg.DRIVER).read_text()
    if not mutation:
        cfg.check(src.replace('count != 65', 'count/* newer */!=65'), facts)
    if mutation in EDITS:
        old, new = EDITS[mutation]
        if src.count(old) != 1:
            raise SystemExit('mutation did not apply')
        src = src.replace(old, new)
    elif mutation == 'missing':
        del facts['26B123']
    elif mutation == 'future':
        facts['future'] = 66
    try:
        cfg.check(src, facts)
    except ValueError as error:
        line = error.__traceback__.tb_next.tb_lineno
        raise SystemExit(f'FAIL line {line} (mt7932-config-gen.py) {error}')


if __name__ == '__main__':
    main()
