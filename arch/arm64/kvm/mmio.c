// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2012 - Virtual Open Systems and Columbia University
 * Author: Christoffer Dall <c.dall@virtualopensystems.com>
 */

#include <linux/kvm_host.h>
#include <asm/kvm_emulate.h>
#include <asm/kvm_nested.h>
#include <trace/events/kvm.h>

#include "trace.h"

void kvm_mmio_write_buf(void *buf, unsigned int len, unsigned long data)
{
	void *datap = NULL;
	union {
		u8	byte;
		u16	hword;
		u32	word;
		u64	dword;
	} tmp;

	switch (len) {
	case 1:
		tmp.byte	= data;
		datap		= &tmp.byte;
		break;
	case 2:
		tmp.hword	= data;
		datap		= &tmp.hword;
		break;
	case 4:
		tmp.word	= data;
		datap		= &tmp.word;
		break;
	case 8:
		tmp.dword	= data;
		datap		= &tmp.dword;
		break;
	}

	memcpy(buf, datap, len);
}

unsigned long kvm_mmio_read_buf(const void *buf, unsigned int len)
{
	unsigned long data = 0;
	union {
		u16	hword;
		u32	word;
		u64	dword;
	} tmp;

	switch (len) {
	case 1:
		data = *(u8 *)buf;
		break;
	case 2:
		memcpy(&tmp.hword, buf, len);
		data = tmp.hword;
		break;
	case 4:
		memcpy(&tmp.word, buf, len);
		data = tmp.word;
		break;
	case 8:
		memcpy(&tmp.dword, buf, len);
		data = tmp.dword;
		break;
	}

	return data;
}

static bool kvm_pending_external_abort(struct kvm_vcpu *vcpu)
{
	if (!vcpu_get_flag(vcpu, PENDING_EXCEPTION))
		return false;

	if (vcpu_el1_is_32bit(vcpu)) {
		switch (vcpu_get_flag(vcpu, EXCEPT_MASK)) {
		case unpack_vcpu_flag(EXCEPT_AA32_UND):
		case unpack_vcpu_flag(EXCEPT_AA32_IABT):
		case unpack_vcpu_flag(EXCEPT_AA32_DABT):
			return true;
		default:
			return false;
		}
	} else {
		switch (vcpu_get_flag(vcpu, EXCEPT_MASK)) {
		case unpack_vcpu_flag(EXCEPT_AA64_EL1_SYNC):
		case unpack_vcpu_flag(EXCEPT_AA64_EL2_SYNC):
		case unpack_vcpu_flag(EXCEPT_AA64_EL1_SERR):
		case unpack_vcpu_flag(EXCEPT_AA64_EL2_SERR):
			return true;
		default:
			return false;
		}
	}
}

/**
 * kvm_handle_mmio_return -- Handle MMIO loads after user space emulation
 *			     or in-kernel IO emulation
 *
 * @vcpu: The VCPU pointer
 */
int kvm_handle_mmio_return(struct kvm_vcpu *vcpu)
{
	unsigned long data;
	unsigned int len;
	int mask;

	/*
	 * Detect if the MMIO return was already handled or if userspace aborted
	 * the MMIO access.
	 */
	if (unlikely(!vcpu->mmio_needed || kvm_pending_external_abort(vcpu))) {
		vcpu->arch.mmio_wb.pending = false;
		return 1;
	}

	vcpu->mmio_needed = 0;

	if (!kvm_vcpu_dabt_iswrite(vcpu)) {
		struct kvm_run *run = vcpu->run;

		len = kvm_vcpu_dabt_get_as(vcpu);
		data = kvm_mmio_read_buf(run->mmio.data, len);

		trace_kvm_mmio(KVM_TRACE_MMIO_READ, len, run->mmio.phys_addr,
			       &data);
		data = vcpu_data_host_to_guest(vcpu, data, len);

		if (kvm_vcpu_dabt_issext(vcpu) &&
		    len < sizeof(unsigned long)) {
			mask = 1U << ((len * 8) - 1);
			data = (data ^ mask) - mask;
		}

		if (!kvm_vcpu_dabt_issf(vcpu))
			data = data & 0xffffffff;

		vcpu_set_reg(vcpu, kvm_vcpu_dabt_get_rd(vcpu), data);
	}

	if (vcpu->arch.mmio_wb.pending) {
		vcpu->arch.mmio_wb.pending = false;
		vcpu_set_reg(vcpu, vcpu->arch.mmio_wb.rn, vcpu->arch.mmio_wb.val);
	}

	/*
	 * The MMIO instruction is emulated and should not be re-executed
	 * in the guest.
	 */
	kvm_incr_pc(vcpu);

	return 1;
}

/*
 * Off by default: with it on, an access that the documented ABI reports as
 * KVM_EXIT_ARM_NISV (or fails with -ENOSYS without KVM_CAP_ARM_NISV_TO_USER)
 * completes as an ordinary MMIO access instead. It is a host-wide switch for
 * hosts that run guests needing it (macOS on QEMU's vmapple machine).
 */
static bool emulate_nisv_ldst;
module_param(emulate_nisv_ldst, bool, 0644);
MODULE_PARM_DESC(emulate_nisv_ldst,
		 "Decode and emulate MMIO load/store-immediate aborts without a valid syndrome (default N). When N, and for any access that is not decoded, the documented behaviour applies: KVM_EXIT_ARM_NISV with KVM_CAP_ARM_NISV_TO_USER, -ENOSYS without");

/*
 * Some guests (macOS on the VMApple platform) access MMIO with writeback
 * forms such as "str w9, [x8, #128]!", for which the CPU reports no
 * instruction syndrome. With emulate_nisv_ldst=Y, decode the single-register
 * load/store (immediate) class from guest memory, record any base-register
 * writeback to be applied upon MMIO completion in kvm_handle_mmio_return(),
 * and synthesise a valid ISS so the regular MMIO path (in-kernel devices or
 * userspace) handles the access. Anything else keeps the previous behaviour.
 *
 * Known limits. Each either falls back to that behaviour or stays inside
 * the guest:
 *
 * - The instruction is read again from guest memory through the guest's
 *   current stage-1 tables, so it is not necessarily the one the CPU
 *   executed: another vCPU may have rewritten or remapped the page since.
 *   Only the direction (WnR) and the address (FAR) are checked against the
 *   abort; size, Rt, sign extension and writeback come from the word read.
 *   A guest racing its own MMIO instructions this way can only corrupt its
 *   own state, as it could by executing the instruction it wrote.
 * - Every form with SP as the base register (Rn == 31) is left alone, with
 *   or without writeback, since SP is not reached through vcpu_get_reg().
 * - The address is compared with FAR exactly. Under TBI the top byte of FAR
 *   need not match the base register, so a tagged base is not emulated.
 */

/*
 * Translate the faulting PC to an IPA with KVM's software stage-1 walker.
 * Only the address is wanted, so permissions (execute-only, PAN, POE) are
 * ignored. The walk reads the guest's tables through the memslots, so a
 * table page that the host has unmapped at stage 2 still translates; the
 * walk only fails if the guest's own tables don't map the PC. Called with
 * kvm->srcu held, from io_mem_abort().
 */
static bool kvm_nisv_insn_ipa(struct kvm_vcpu *vcpu, u64 *ipa)
{
	struct s1_walk_info wi = {
		.regime	= TR_EL10,
		.as_el0	= (*vcpu_cpsr(vcpu) & PSR_MODE_MASK) == PSR_MODE_EL0t,
		.pan	= false,
	};
	struct s1_walk_result wr = {};

	if (__kvm_translate_va(vcpu, &wi, &wr, *vcpu_pc(vcpu)) || wr.failed)
		return false;

	*ipa = wr.pa;
	return true;
}

static bool kvm_emulate_nisv_ldst(struct kvm_vcpu *vcpu)
{
	struct kvm_vcpu_fault_info *fault = &vcpu->arch.fault;
	u64 ipa, base, addr, iss;
	unsigned int size, opc, rt, rn, idx = 0;
	bool store, sign, sf, wb = false, post_idx = false;
	s64 off;
	__le32 raw;
	u32 insn;

	/*
	 * Nested virt is left alone: the walk below covers the EL1&0 regime
	 * of a non-nested guest only. S1PTW aborts are on the guest's tables,
	 * never on MMIO data.
	 */
	if (!emulate_nisv_ldst || vcpu_has_nv(vcpu) ||
	    vcpu_mode_is_32bit(vcpu) ||
	    (fault->esr_el2 & (ESR_ELx_CM | ESR_ELx_FnV | ESR_ELx_S1PTW)))
		return false;

	if (!kvm_nisv_insn_ipa(vcpu, &ipa) ||
	    kvm_read_guest(vcpu->kvm, ipa, &raw, sizeof(raw)))
		return false;
	insn = le32_to_cpu(raw);

	size = insn >> 30;
	opc = (insn >> 22) & 3;
	rn = (insn >> 5) & 31;
	rt = insn & 31;
	if ((insn & 0x3f000000) == 0x39000000) {
		/* unsigned immediate offset, no writeback */
		off = (s64)(((insn >> 10) & 0xfff) << size);
	} else if ((insn & 0x3f200000) == 0x38000000) {
		idx = (insn >> 10) & 3;
		if (idx == 2)		/* unprivileged LDTR/STTR */
			return false;
		off = sign_extend64((insn >> 12) & 0x1ff, 8);
		wb = idx != 0;		/* 1: post-index, 3: pre-index */
		post_idx = idx == 1;
	} else {
		return false;
	}

	store = opc == 0;
	sign = opc >= 2;
	if (sign && (size == 3 || (size == 2 && opc == 3)))
		return false;		/* PRFM or unallocated */
	if (store != !!kvm_vcpu_dabt_iswrite(vcpu))
		return false;

	/*
	 * Base register SP (Rn == 31) is not accessed via vcpu_get_reg().
	 * For writeback forms, Rt == Rn (with Rn != 31) is CONSTRAINED
	 * UNPREDICTABLE for both loads (WBOVERLAPLD) and stores (WBOVERLAPST)
	 * per ARMv8-A C6.2; reject both rather than inventing semantics.
	 */
	if (rn == 31 || (wb && rt == rn))
		return false;

	base = vcpu_get_reg(vcpu, rn);
	addr = post_idx ? base : base + off;
	if (addr != kvm_vcpu_get_hfar(vcpu))
		return false;

	sf = size == 3 || (sign && opc == 2);
	iss = ESR_ELx_ISV | ((u64)size << ESR_ELx_SAS_SHIFT) |
	      ((u64)rt << ESR_ELx_SRT_SHIFT);
	if (sign)
		iss |= ESR_ELx_SSE;
	if (sf)
		iss |= ESR_ELx_SF;
	if (store)
		iss |= ESR_ELx_WNR;
	fault->esr_el2 = (fault->esr_el2 & ~(ESR_ELx_ISS_MASK & ~ESR_ELx_FSC)) | iss;

	if (wb) {
		vcpu->arch.mmio_wb.rn = rn;
		vcpu->arch.mmio_wb.val = base + off;
		vcpu->arch.mmio_wb.pending = true;
	}
	return true;
}

int io_mem_abort(struct kvm_vcpu *vcpu, phys_addr_t fault_ipa)
{
	struct kvm_run *run = vcpu->run;
	unsigned long data;
	unsigned long rt;
	int ret;
	bool is_write;
	int len;
	u8 data_buf[8];
	u64 esr;

	vcpu->arch.mmio_wb.pending = false;

	/*
	 * With emulate_nisv_ldst=Y, decode supported single-register
	 * load/store-immediate accesses here. Everything else, and every NISV
	 * abort when emulate_nisv_ldst=N (the default), takes the documented
	 * path below: KVM_EXIT_ARM_NISV if userspace enabled
	 * KVM_CAP_ARM_NISV_TO_USER, -ENOSYS otherwise.
	 */
	if (!kvm_vcpu_dabt_isvalid(vcpu) && !vcpu_is_protected(vcpu))
		kvm_emulate_nisv_ldst(vcpu);

	esr = kvm_vcpu_get_esr(vcpu);

	/*
	 * No valid syndrome? Ask userspace for help if it has
	 * volunteered to do so, and bail out otherwise.
	 *
	 * In the protected VM case, there isn't much userspace can do
	 * though, so directly deliver an exception to the guest.
	 */
	if (!kvm_vcpu_dabt_isvalid(vcpu)) {
		trace_kvm_mmio_nisv(*vcpu_pc(vcpu), esr,
				    kvm_vcpu_get_hfar(vcpu), fault_ipa);

		if (vcpu_is_protected(vcpu))
			return kvm_inject_sea_dabt(vcpu, kvm_vcpu_get_hfar(vcpu));

		if (test_bit(KVM_ARCH_FLAG_RETURN_NISV_IO_ABORT_TO_USER,
			     &vcpu->kvm->arch.flags)) {
			run->exit_reason = KVM_EXIT_ARM_NISV;
			run->arm_nisv.esr_iss = kvm_vcpu_dabt_iss_nisv_sanitized(vcpu);
			run->arm_nisv.fault_ipa = fault_ipa;
			return 0;
		}

		return -ENOSYS;
	}

	/*
	 * When (DFSC == 0b00xxxx || DFSC == 0b10101x) && DFSC != 0b0000xx
	 * ESR_EL2[12:11] describe the Load/Store Type. This allows us to
	 * punt the LD64B/ST64B/ST64BV/ST64BV0 instructions to userspace,
	 * which will have to provide a full emulation of these 4
	 * instructions.  No, we don't expect this do be fast.
	 *
	 * We rely on traps being set if the corresponding features are not
	 * enabled, so if we get here, userspace has promised us to handle
	 * it already.
	 */
	switch (kvm_vcpu_trap_get_fault(vcpu)) {
	case 0b000100 ... 0b001111:
	case 0b101010 ... 0b101011:
		if (FIELD_GET(GENMASK(12, 11), esr)) {
			run->exit_reason = KVM_EXIT_ARM_LDST64B;
			run->arm_nisv.esr_iss = esr & ~(u64)ESR_ELx_FSC;
			run->arm_nisv.fault_ipa = fault_ipa;
			return 0;
		}
	}

	/*
	 * Prepare MMIO operation. First decode the syndrome data we get
	 * from the CPU. Then try if some in-kernel emulation feels
	 * responsible, otherwise let user space do its magic.
	 */
	is_write = kvm_vcpu_dabt_iswrite(vcpu);
	len = kvm_vcpu_dabt_get_as(vcpu);
	rt = kvm_vcpu_dabt_get_rd(vcpu);

	if (is_write) {
		data = vcpu_data_guest_to_host(vcpu, vcpu_get_reg(vcpu, rt),
					       len);

		trace_kvm_mmio(KVM_TRACE_MMIO_WRITE, len, fault_ipa, &data);
		kvm_mmio_write_buf(data_buf, len, data);

		ret = kvm_io_bus_write(vcpu, KVM_MMIO_BUS, fault_ipa, len,
				       data_buf);
	} else {
		trace_kvm_mmio(KVM_TRACE_MMIO_READ_UNSATISFIED, len,
			       fault_ipa, NULL);

		ret = kvm_io_bus_read(vcpu, KVM_MMIO_BUS, fault_ipa, len,
				      data_buf);
	}

	/* Now prepare kvm_run for the potential return to userland. */
	run->mmio.is_write	= is_write;
	run->mmio.phys_addr	= fault_ipa;
	run->mmio.len		= len;
	vcpu->mmio_needed	= 1;

	if (!ret) {
		/* We handled the access successfully in the kernel. */
		if (!is_write)
			memcpy(run->mmio.data, data_buf, len);
		vcpu->stat.mmio_exit_kernel++;
		kvm_handle_mmio_return(vcpu);
		return 1;
	}

	if (is_write)
		memcpy(run->mmio.data, data_buf, len);
	vcpu->stat.mmio_exit_user++;
	run->exit_reason	= KVM_EXIT_MMIO;
	return 0;
}
