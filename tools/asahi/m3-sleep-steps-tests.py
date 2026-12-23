#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for the M3 commit-time deep-sleep state machine."""
import argparse
from pathlib import Path
import subprocess

# Negative controls: each reintroduces a bug in commit-time abort/hold/restart decisions.
MUTATIONS = {
    # Hold stopped even when deep sleep aborted before the commit stop ran.
    'hold-on-pre-commit-abort': (
        '    if held || stopped {',
        '    if held || stopped || commit_armed {',
    ),
    # Reopen submission when a sleep aborted after the commit stop ran (!real_wake).
    'reopen-on-post-commit-abort': (
        '    if held || stopped {',
        '    if held {',
    ),
    # Try to warm-restart firmware on an aborted suspend (!real_wake) instead of holding.
    'restart-on-aborted-wake': (
        '    if real_wake {\n'
        '        return CompleteAction::Restart;\n'
        '    }',
        '    if real_wake || stopped {\n'
        '        return CompleteAction::Restart;\n'
        '    }',
    ),
    # Forget to re-raise PS_GFX when holding after lowering it for a held deep sleep.
    'skip-hold-raise-ps': (
        '            raise_ps: stopped || domain_lowered,',
        '            raise_ps: stopped,',
    ),
    # Offer deep sleep on the legacy (14.x) firmware profile, which has no commit-time stop.
    'deep-on-legacy-profile': (
        '    t8122 && extended\n',
        '    t8122\n',
    ),
    # Lower PS_GFX during an s2idle while already held instead of KeepHeld.
    'lower-domain-on-s2idle-while-held': (
        '    } else if deep {\n'
        '        PrepareAction::LowerHeldDomain',
        '    } else if deep || held {\n'
        '        PrepareAction::LowerHeldDomain',
    ),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mutate', choices=sorted(MUTATIONS), help='run one negative control')
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    src = repo / 'drivers/gpu/drm/asahi/m3/m3_sleep_steps.rs'
    args.out.mkdir(parents=True, exist_ok=True)
    if args.mutate:
        text = src.read_text()
        target, replacement = MUTATIONS[args.mutate]
        if text.count(target) != 1:
            raise RuntimeError(f'mutation target for {args.mutate} missing in {src.name}')
        src = args.out / f'm3_sleep_steps_{args.mutate}.rs'
        src.write_text(text.replace(target, replacement))
    binary = args.out.resolve() / 'tests'
    subprocess.run(['rustc', '--test', '--edition=2021', str(src), '-o', str(binary)], check=True)
    return subprocess.run([str(binary)], check=False).returncode


if __name__ == '__main__':
    raise SystemExit(main())
