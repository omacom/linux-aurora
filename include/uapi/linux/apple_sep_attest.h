/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_APPLE_SEP_ATTEST_H
#define _UAPI_LINUX_APPLE_SEP_ATTEST_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* /dev/sep-attest, ABI 1. All fields are little endian. */
struct sep_attest_info {
	__u32 version;
	__u32 sks_ready;
	__u32 pnon_available;
	__u32 machine_refkey_present;
	__u32 handoff_active;
	__u32 csr_locked;
	__u32 mbl_len;
	__u8 csr_slot_uuid[16];
	__u32 csr_slot_flags;
	__u8 csr_digest[48];
};

/*
 * len is the capacity at data on entry and the returned byte count on
 * success. PNON returns the complete hrPB frame for 0x26, 0x36 or 0x3e.
 * MBL reads up to len bytes from the given offset, returning 0 bytes at EOF.
 */
struct sep_attest_read {
	__aligned_u64 data;
	__u32 len;
	__u32 op_or_offset;
};

/* Returns the raw DAK attestation of the cached machine reference key. */
struct sep_attest_dak {
	__aligned_u64 data;
	__u32 len;
	__u32 salt_len; /* 16..32; SKS caps oska(DAK) salt at 32 bytes */
	__u8 salt[48];
};

#define ATTEST_INFO_CMD		_IOR('A', 0, struct sep_attest_info)
#define ATTEST_OSKA_DAK_CMD	_IOWR('A', 1, struct sep_attest_dak)
#define ATTEST_PNON_RO_CMD	_IOWR('A', 2, struct sep_attest_read)
#define ATTEST_MBL_READ_CMD	_IOWR('A', 3, struct sep_attest_read)

#endif
