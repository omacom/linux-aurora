#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the driver table and reject stale or inconsistent station request facts."""
import argparse
import importlib.util
import json
from pathlib import Path

spec = importlib.util.spec_from_file_location('join', Path(__file__).with_name('mt7932-join-gen.py'))
join = importlib.util.module_from_spec(spec)
spec.loader.exec_module(join)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['missing', 'conflict', 'crc', 'size', 'base', 'extra'])
    mutation = parser.parse_args().mutation
    facts = json.loads(join.FACTS.read_text())
    path = join.ROOT / join.DRIVER
    protocol = (path / 'protocol.h').read_text()
    firmware = (path / 'firmware.h').read_text()
    if mutation == 'missing':
        del facts['26B123']
    elif mutation == 'conflict':
        facts['26B131']['join_bytes'] = 856
    elif mutation == 'crc':
        facts['26A428']['ram_crc32'] = '0x00000000'
    elif mutation == 'size':
        facts['26A428']['ram_bytes'] += 1
    elif mutation == 'base':
        protocol = protocol.replace('MT7932_JOIN_BASE 856', 'MT7932_JOIN_BASE 857')
    elif mutation == 'extra':
        firmware = firmware.replace('} formats[] = {', '} formats[] = {\n\t\t{ 100, 0, 868 },')
    try:
        join.check(facts, protocol, firmware)
    except ValueError as error:
        line = error.__traceback__.tb_next.tb_lineno
        raise SystemExit(f'FAIL line {line} (mt7932-join-gen.py) {error}')


if __name__ == '__main__':
    main()
