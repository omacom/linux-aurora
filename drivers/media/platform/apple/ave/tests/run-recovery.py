#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise production AVE recovery, PM and queue callbacks at a fake boundary.

With --ref the driver sources of that revision are built instead (the
negative control); the boundary and the test cases stay this tree's.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

# python3 -I leaves the script directory off sys.path; run.py sits next to this file.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from run import declaration, function, source


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--ref', help='build the driver of this revision instead')
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    tree = here.parent

    class Driver:
        """The driver directory, or the same files at --ref."""

        def __truediv__(self, name):
            return File(name)

    class File:
        def __init__(self, name):
            self.name = name

        def read_text(self):
            if not args.ref:
                return (tree / self.name).read_text()
            return subprocess.check_output(['git', '-C', str(tree), 'show',
                                            f'{args.ref}:./{self.name}'], text=True)

    src = Driver()
    header = (src / 'ave.h').read_text()
    code = (here / 'shim.h').read_text()
    code += '\ntypedef uintptr_t phys_addr_t;\n'
    code += '#define PHYS_ADDR_MAX (~(phys_addr_t)0)\n'
    code += '#define READ_ONCE(x) (x)\n'
    code += '#define HZ 1000\n#define time_before(a, b) ((long)((a) - (b)) < 0)\n'
    recovery = (src / 'ave-recovery.h').read_text()
    dual_engine = not args.ref or 'struct ave_complete_pending {' in recovery
    if dual_engine:
        code += '#define TEST_AVE_DUAL_ENGINE 1\n'
    code += source(recovery)
    for name in ('AVE_MAX_SLOTS', 'AVE_MAX_REFS', 'AVE_TILE_BUFS',
                 'AVE_ENTROPY_SETS', 'AVE_NEIGHBOUR_SETS', 'AVE_MAX_SESSIONS',
                 'AVE_MCTF_BUFS', 'AVE_MCTF_IN_BUFS', 'AVE_MCTF_OUT_BUFS',
                 'AVE_MCTF_POOL_LENT', 'AVE_MCTF_POOL_READY'):
        code += re.search(r'^#define ' + name + r'\s+[^\n]+', header, re.M)[0] + '\n'
    code += source((src / 'ave-regs.h').read_text())
    code += 'struct vb2_v4l2_buffer;\n'
    code += source((src / 'ave-cmp420.h').read_text())
    for name in ('ave_codec', 'ave_buf', 'ave_fw_segment', 'ave_dapf_entry', 'ave_ring', 'ave_fw_state',
                 'ave_coproc_regs', 'ave_variant', 'ave_params', 'ave_slot', 'ave_session'):
        code += declaration(header, name)
    code += declaration(header, 'ave_image')
    code += declaration(header, 'ave_opcode')
    code += source((src / 'ave-layout.h').read_text())
    boundary = (here / 'recovery-boundary.h').read_text()
    marker = 'static void *test_ctrl_addr;'
    boundary = boundary.replace(marker, (here / 'vb2-boundary.h').read_text() + '\n' + marker)
    code += boundary
    code += source((src / 'ave-vb2.c').read_text())
    code += (here / 'command-boundary.h').read_text()
    groups = {
        'ave-abi.c': ('ave_reply_9003',),
        'ave-fw.c': ('ave_fw_vcbar', 'ave_fw_code_base', 'ave_fw_lost', 'ave_fw_mark_broken', 'ave_fw_halt', 'ave_fw_stop_hung', 'ave_fw_shutdown',
                     'ave_fw_runtime_suspend', 'ave_fw_prepare_restart', 'ave_fw_restore_data',
                     'ave_fw_range_valid', 'ave_fw_needs_data_alias', 'ave_dapf_admits', 'ave_fw_read_dapf',
                     'ave_fw_filter_admits', 'ave_fw_filter_gap', 'ave_fw_check_filter',
                     'ave_dart_read_own', 'ave_dart_map_table', 'ave_dart_unmap_table',
                     'ave_dart_check_buf', 'ave_dart_audit_mappings', 'ave_dart_audit',
                     'ave_dart_audit_debugfs', 'ave_fw_idle', 'ave_fw_boot'),
        'ave-sess.c': ('ave_sess_reply', 'ave_mctf_pool_crc', 'ave_mctf_pool_check', 'ave_mctf_pool_return', 'ave_sess_domain_unsafe', 'ave_sess_free_bufs', 'ave_sess_destroy', 'ave_sess_reap'),
        'ave-v4l2.c': ('ave_return_bufs', 'ave_buf_queue', 'ave_session_index',
                       'ave_session_count', 'ave_session_close', 'ave_session_attach',
                       'ave_session_free', 'ave_session_quiesce',
                       'ave_session_end', 'ave_stop_streaming',
                       'ave_reset_drain', 'ave_job_ready', 'ave_job_fail', 'ave_poll_work'),
        'ave-ipc.c': ('ave_ipc_dispatch', 'ave_ipc_pump'),
        'ave-cmd.c': ('ave_cmd_start', 'ave_cmd_process'),
        'ave-drv.c': ('ave_runtime_resume', 'ave_runtime_suspend', 'ave_suspend', 'ave_resume', 'ave_inject_wedge'),
    }
    code += '#define AVE_IRQ_RECHECK_MS 100\n#define AVE_WATCH_MS 25\n'
    fw = (src / 'ave-fw.c').read_text()
    # The pinned quarantine control predates the dual-engine DART helpers.
    if not dual_engine:
        for name in ('AVE_DART_PARAMS4', 'AVE_DART_PROTECT', 'AVE_DART_TCR', 'AVE_DART_TTBR'):
            code += re.search(r'^#define ' + name + r'\b[^\n]+', fw, re.M)[0] + '\n'
        groups['ave-fw.c'] = tuple(n for n in groups['ave-fw.c'] if n not in
                                   ('ave_dart_read_own', 'ave_dart_map_table',
                                    'ave_dart_unmap_table', 'ave_dart_check_buf'))
    if args.ref and 'ave_dart_audit_debugfs(' not in fw:
        # Exercise the actual debugfs call used before the audits were split.
        groups['ave-fw.c'] = tuple(n for n in groups['ave-fw.c'] if n not in
                                   ('ave_dart_audit_mappings', 'ave_dart_audit_debugfs'))
        code += '#define ave_dart_audit_debugfs(ave) ave_dart_audit(ave, "debugfs")\n'
    has_data_alias_helper = not args.ref or 'ave_fw_needs_data_alias(' in (src / 'ave-fw.c').read_text()
    for filename, names in groups.items():
        text = (src / filename).read_text()
        for name in names:
            # The historical control predates the DATA alias helper and
            # checks the alias inline instead.
            if name == 'ave_fw_needs_data_alias' and not has_data_alias_helper:
                continue
            # Older drivers close the session inline in ave_session_end().
            if args.ref and name == 'ave_session_quiesce' and 'ave_session_quiesce(' not in text:
                continue
            code += function(text, name)
    if has_data_alias_helper:
        code += '#define TEST_AVE_DATA_ALIAS_HELPER 1\n'
    code += (here / 'recovery-test.c').read_text()
    with tempfile.TemporaryDirectory(prefix='ave-recovery-') as tmp:
        path = Path(tmp)
        (path / 'test.c').write_text(code)
        subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-O1', '-g',
                        '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
                        '-Wno-unused-function', '-fsanitize=address,undefined',
                        '-fno-omit-frame-pointer', str(path / 'test.c'),
                        '-o', str(path / 'test')], check=True)
        # A failed check aborts the test: report it as this script's status.
        sys.exit(subprocess.run([str(path / 'test')]).returncode)


if __name__ == '__main__':
    main()
