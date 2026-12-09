// SPDX-License-Identifier: GPL-2.0-only
/*
 * mmio_nisv_wb - Test NISV MMIO load/store-immediate writeback emulation and
 * KVM_CAP_ARM_NISV_TO_USER interaction.
 *
 * Verifies:
 *  1. Pre-index and post-index MMIO writeback on userspace-handled MMIO:
 *     base register Rn is unchanged while stopped in KVM_EXIT_MMIO and updated
 *     strictly once on completion.
 *  2. Pre-index and post-index MMIO writeback on in-kernel MMIO (vGICv3):
 *     completes in-kernel without KVM_EXIT_MMIO and updates Rn strictly once.
 *  3. Aborted MMIO (userspace injects SEA via KVM_SET_VCPU_EVENTS):
 *     Rn is never modified and the guest exception handler sees original Rn.
 *  4. Replayed MMIO (userspace clears exit_reason to re-execute the faulting
 *     instruction, and immediate_exit re-entry): Rn is never double-applied.
 *  5. With KVM_CAP_ARM_NISV_TO_USER enabled (as QEMU enables unconditionally),
 *     decodable single-register load/store-immediate accesses on userspace and
 *     in-kernel (vGICv3) MMIO are emulated with deferred writeback when
 *     emulate_nisv_ldst=Y, while non-decodable NISV instructions (stp) still
 *     exit to userspace with KVM_EXIT_ARM_NISV.
 *  6. Narrow writeback accesses: sign-extending loads (ldrsw, ldrsb, ldrsh
 *     into a W register), a zero-extending ldrh into a register whose upper
 *     bits are set, a byte store and a store of xzr (Rt == 31).
 *
 * Cases 1-6 run when kvm.emulate_nisv_ldst is Y. When it is N (the default)
 * the test checks the documented behaviour instead:
 *
 *  7. The same writeback forms exit with KVM_EXIT_ARM_NISV under
 *     KVM_CAP_ARM_NISV_TO_USER, with Rn untouched and the hardware syndrome
 *     passed through, and an injected SEA reaches the guest with the
 *     original Rn. Without the capability KVM_RUN fails with ENOSYS.
 *
 * In both states:
 *
 *  8. A writeback store with SP as the base register is never decoded: it
 *     exits with KVM_EXIT_ARM_NISV and KVM does not touch SP.
 *  9. KVM_ARM_VCPU_INIT between KVM_EXIT_MMIO and the next KVM_RUN drops
 *     the unfinished access: neither Rt nor (with writeback) Rn is written
 *     and the PC is not advanced on the reset vCPU.
 *
 * Writeback forms with Rt == Rn are CONSTRAINED UNPREDICTABLE: a CPU may
 * UNDEF them, treat them as a NOP or perform the access, so whether one ever
 * reaches KVM depends on the CPU. KVM refuses to decode them, but this test
 * does not exercise them. Nor does it exercise LDTR/STTR, a FAR mismatch or
 * a tagged base: the CPU reports a valid syndrome for the first, and the
 * others cannot be produced reliably from a guest.
 *
 * The test skips when the kvm.emulate_nisv_ldst parameter is absent (a
 * kernel without the decoder). It creates its own vGICv3 where needed, so
 * the library's default vGIC is disabled.
 */

#include <errno.h>
#include <string.h>
#include <unistd.h>
#include <linux/sizes.h>

#include "processor.h"
#include "test_util.h"
#include "gic.h"
#include "gic_v3.h"
#include "vgic.h"

#define MMIO_ADDR		0x8000000ULL
#define MMIO_STRIDE_OFF		0x10ULL
#define MMIO_NEG_OFF		0x8ULL

/* Keep MMIO operands in callee-saved registers across GUEST_SYNC_ARGS(). */
static u64 expected_abort_pc;
static u64 expected_abort_x19;

static void expect_sea_wb_handler(struct ex_regs *regs)
{
	u64 esr = read_sysreg(esr_el1);

	GUEST_ASSERT_EQ(regs->pc, expected_abort_pc);
	GUEST_ASSERT_EQ(regs->regs[19], expected_abort_x19);
	GUEST_ASSERT_EQ(ESR_ELx_EC(esr), ESR_ELx_EC_DABT_CUR);
	GUEST_ASSERT_EQ(esr & ESR_ELx_FSC_TYPE, ESR_ELx_FSC_EXTABT);

	GUEST_DONE();
}

static void unexpected_dabt_handler(struct ex_regs *regs)
{
	GUEST_FAIL("Unexpected data abort at PC: %lx", regs->pc);
}

static struct kvm_vm *vm_create_mmio(struct kvm_vcpu **vcpu, void *guest_code,
				     handler_fn dabt_handler)
{
	struct kvm_vm *vm = vm_create_with_one_vcpu(vcpu, guest_code);

	vm_init_descriptor_tables(vm);
	vcpu_init_descriptor_tables(*vcpu);
	vm_install_sync_handler(vm, VECTOR_SYNC_CURRENT, ESR_ELx_EC_DABT_CUR,
				dabt_handler);
	virt_map(vm, MMIO_ADDR, MMIO_ADDR, 1);

	return vm;
}

static void vcpu_inject_sea(struct kvm_vcpu *vcpu)
{
	struct kvm_vcpu_events events = {};

	events.exception.ext_dabt_pending = true;
	vcpu_events_set(vcpu, &events);
}

static u64 vcpu_get_x(struct kvm_vcpu *vcpu, unsigned int reg)
{
	return vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.regs[reg]));
}

static void expect_ucall_sync2(struct kvm_vcpu *vcpu, u64 arg0, u64 arg1)
{
	struct ucall uc;

	vcpu_run(vcpu);
	switch (get_ucall(vcpu, &uc)) {
	case UCALL_SYNC:
		TEST_ASSERT_EQ(uc.args[1], 0);
		TEST_ASSERT_EQ(uc.args[2], arg0);
		TEST_ASSERT_EQ(uc.args[3], arg1);
		break;
	case UCALL_ABORT:
		REPORT_GUEST_ASSERT(uc);
		break;
	default:
		TEST_FAIL("Unexpected ucall: %lu", uc.cmd);
	}
}

static void expect_ucall_done(struct kvm_vcpu *vcpu)
{
	struct ucall uc;

	vcpu_run(vcpu);
	switch (get_ucall(vcpu, &uc)) {
	case UCALL_DONE:
		break;
	case UCALL_ABORT:
		REPORT_GUEST_ASSERT(uc);
		break;
	default:
		TEST_FAIL("Expected UCALL_DONE, got %lu", uc.cmd);
	}
}

/* --- 1. Pre-index userspace MMIO (load + store, positive & negative imm) --- */

static void guest_pre_index_user(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0x1122334455667788ULL;

	/* Pre-index store (+16): writes to MMIO_ADDR + 16, x19 -> MMIO_ADDR + 16 */
	asm volatile("str x20, [x19, #16]!"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/* Pre-index load (-8): reads MMIO_ADDR + 8, x19 -> MMIO_ADDR + 8 */
	asm volatile("ldr x20, [x19, #-8]!"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	GUEST_DONE();
}

static void test_pre_index_userspace(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_pre_index_user,
					   unexpected_dabt_handler);
	struct kvm_run *run = vcpu->run;
	u64 stored = 0, ret_val = 0xdeadbeefcafebabeULL;

	/* Pre-index store exit */
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(run->mmio.is_write, "Expected MMIO write");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + MMIO_STRIDE_OFF);
	TEST_ASSERT_EQ(run->mmio.len, 8);
	memcpy(&stored, run->mmio.data, 8);
	TEST_ASSERT_EQ(stored, 0x1122334455667788ULL);
	/* Base register MUST NOT be updated before completion */
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	expect_ucall_sync2(vcpu, MMIO_ADDR + MMIO_STRIDE_OFF,
			   0x1122334455667788ULL);

	/* Pre-index negative-offset load exit */
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(!run->mmio.is_write, "Expected MMIO read");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + MMIO_NEG_OFF);
	TEST_ASSERT_EQ(run->mmio.len, 8);
	/* Base register MUST NOT be updated before completion */
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + MMIO_STRIDE_OFF);
	memcpy(run->mmio.data, &ret_val, 8);

	expect_ucall_sync2(vcpu, MMIO_ADDR + MMIO_NEG_OFF, ret_val);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("pre_index_userspace\n");
}

/* --- 2. Post-index userspace MMIO (load + store, positive & negative imm) --- */

static void guest_post_index_user(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0xaabbccdd11223344ULL;

	/* Post-index store (+16): writes MMIO_ADDR, x19 -> MMIO_ADDR + 16 */
	asm volatile("str x20, [x19], #16"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/* Post-index load (-8): reads MMIO_ADDR + 16, x19 -> MMIO_ADDR + 8 */
	asm volatile("ldr x20, [x19], #-8"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	GUEST_DONE();
}

static void test_post_index_userspace(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_post_index_user,
					   unexpected_dabt_handler);
	struct kvm_run *run = vcpu->run;
	u64 stored = 0, ret_val = 0xfeedface01234567ULL;

	/* Post-index store exit */
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(run->mmio.is_write, "Expected MMIO write");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR);
	TEST_ASSERT_EQ(run->mmio.len, 8);
	memcpy(&stored, run->mmio.data, 8);
	TEST_ASSERT_EQ(stored, 0xaabbccdd11223344ULL);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	expect_ucall_sync2(vcpu, MMIO_ADDR + MMIO_STRIDE_OFF,
			   0xaabbccdd11223344ULL);

	/* Post-index negative-offset load exit */
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(!run->mmio.is_write, "Expected MMIO read");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + MMIO_STRIDE_OFF);
	TEST_ASSERT_EQ(run->mmio.len, 8);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + MMIO_STRIDE_OFF);
	memcpy(run->mmio.data, &ret_val, 8);

	expect_ucall_sync2(vcpu, MMIO_ADDR + MMIO_NEG_OFF, ret_val);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("post_index_userspace\n");
}

/* --- 3. In-kernel MMIO (vGICv3) pre-index and post-index writeback --- */

static void guest_inkernel_vgic(void)
{
	register u64 base asm("x19") = GICD_BASE_GPA;
	register u32 typer1 asm("w20");
	register u32 typer2 asm("w21");
	u32 plain;

	/* No writeback: a valid syndrome, decoded by the CPU, not by KVM. */
	plain = READ_ONCE(*(u32 *)(GICD_BASE_GPA + GICD_TYPER));

	/* Pre-index: reads GICD_BASE_GPA + GICD_TYPER (0x4), x19 -> +4 */
	asm volatile("ldr w20, [x19, #4]!"
		     : "+r"(base), "=r"(typer1) :: "memory");
	GUEST_SYNC_ARGS(0, base, typer1, 0, 0);

	/* Post-index: reads GICD_BASE_GPA + GICD_TYPER (0x4), x19 -> +8 */
	asm volatile("ldr w21, [x19], #4"
		     : "+r"(base), "=r"(typer2) :: "memory");
	GUEST_SYNC_ARGS(0, base, typer2, 0, 0);

	GUEST_ASSERT_EQ(typer1, plain);
	GUEST_ASSERT_EQ(typer2, plain);
	GUEST_DONE();
}

static void test_inkernel_vgic_writeback(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	struct ucall uc;
	int gic_fd;
	u64 typer1, typer2;

	if (!kvm_supports_vgic_v3()) {
		ksft_test_result_skip("inkernel_vgic_writeback (no vGICv3)\n");
		return;
	}

	vm = vm_create_mmio(&vcpu, guest_inkernel_vgic,
			    unexpected_dabt_handler);
	gic_fd = vgic_v3_setup(vm, 1, 64);
	TEST_ASSERT(gic_fd >= 0, "Failed to create vGICv3");

	/* Both reads must be handled in-kernel (no KVM_EXIT_MMIO) */
	vcpu_run(vcpu);
	TEST_ASSERT_EQ(get_ucall(vcpu, &uc), UCALL_SYNC);
	TEST_ASSERT_EQ(uc.args[1], 0);
	TEST_ASSERT_EQ(uc.args[2], GICD_BASE_GPA + GICD_TYPER);
	typer1 = uc.args[3];

	vcpu_run(vcpu);
	TEST_ASSERT_EQ(get_ucall(vcpu, &uc), UCALL_SYNC);
	TEST_ASSERT_EQ(uc.args[1], 0);
	TEST_ASSERT_EQ(uc.args[2], GICD_BASE_GPA + GICD_IIDR);
	typer2 = uc.args[3];
	TEST_ASSERT_EQ(typer1, typer2);

	expect_ucall_done(vcpu);

	close(gic_fd);
	kvm_vm_free(vm);
	ksft_test_result_pass("inkernel_vgic_writeback\n");
}

/* --- 4. Aborted MMIO (SEA injection) must leave Rn untouched --- */

extern char abort_pre_insn, abort_post_insn;

static void guest_abort_pre(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0x55aa55aaULL;

	WRITE_ONCE(expected_abort_pc, (u64)&abort_pre_insn);
	WRITE_ONCE(expected_abort_x19, MMIO_ADDR);

	asm volatile("abort_pre_insn:\n\t"
		     "str x20, [x19, #16]!\n\t"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_FAIL("Aborted pre-index store must not retire");
}

static void guest_abort_post(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20");

	WRITE_ONCE(expected_abort_pc, (u64)&abort_post_insn);
	WRITE_ONCE(expected_abort_x19, MMIO_ADDR);

	asm volatile("abort_post_insn:\n\t"
		     "ldr x20, [x19], #16\n\t"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_FAIL("Aborted post-index load must not retire");
}

static void run_abort_case(void *guest_fn, const char *name, u64 expect_ipa,
			   bool expect_write)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_fn,
					   expect_sea_wb_handler);
	struct kvm_run *run = vcpu->run;

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, expect_ipa);
	TEST_ASSERT_EQ(!!run->mmio.is_write, expect_write);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	vcpu_inject_sea(vcpu);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("%s\n", name);
}

/* --- 5. Replayed MMIO (abandoned exit + re-execute) applies wb strictly once --- */

static void guest_replay_wb(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0xcafe0001ULL;

	asm volatile("str x20, [x19, #16]!"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	asm volatile("ldr x20, [x19], #16"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	GUEST_DONE();
}

static void test_replay_single_writeback(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_replay_wb,
					   unexpected_dabt_handler);
	struct kvm_run *run = vcpu->run;
	u64 load_val = 0x123456789abcdef0ULL;

	/* First exit for pre-index store -> replay without completing */
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	run->exit_reason = KVM_EXIT_UNKNOWN;
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	/* Complete store once; x19 must be MMIO_ADDR + 16 (not +32) */
	expect_ucall_sync2(vcpu, MMIO_ADDR + 16, 0xcafe0001ULL);

	/* First exit for post-index load -> replay without completing */
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + 16);

	run->exit_reason = KVM_EXIT_UNKNOWN;
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + 16);

	/* Complete load with immediate_exit=1 first to test idempotent return */
	memcpy(run->mmio.data, &load_val, 8);
	run->immediate_exit = 1;
	TEST_ASSERT(__vcpu_run(vcpu) == -1 && errno == EINTR,
		    "Expected EINTR with immediate_exit");
	run->immediate_exit = 0;

	/* x19 must be MMIO_ADDR + 32 (not +48) */
	expect_ucall_sync2(vcpu, MMIO_ADDR + 32, load_val);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("replay_single_writeback\n");
}

/* --- 5. KVM_CAP_ARM_NISV_TO_USER with emulate_nisv_ldst=Y --- */

extern char nisv_stp_insn;

static void guest_nisv_to_user_mmio(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0x1122334455667788ULL;

	/* Pre-index store (+16): writes MMIO_ADDR + 16, x19 -> MMIO_ADDR + 16 */
	asm volatile("str x20, [x19, #16]!"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	GUEST_DONE();
}

static void guest_nisv_to_user_vgic(void)
{
	register u64 base asm("x19") = GICD_BASE_GPA + GICD_IGROUPR + 4;
	register u32 val asm("w20") = 0x55aa0005U;
	register u32 readback asm("w21");

	/*
	 * Pre-index store (+128) to GICD_ISENABLER[1] (SPIs 32..63):
	 * writes 0x55aa0005 to GICD_BASE_GPA + 0x104, x19 -> +0x104.
	 */
	asm volatile("str w20, [x19, #128]!"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/*
	 * Post-index load (+4) from GICD_ISENABLER[1]: reads back the enabled
	 * mask written above and advances x19 -> GICD_BASE_GPA + 0x108.
	 */
	asm volatile("ldr w21, [x19], #4"
		     : "+r"(base), "=r"(readback) :: "memory");
	GUEST_SYNC_ARGS(0, base, readback, 0, 0);

	GUEST_ASSERT_EQ(readback, val);
	GUEST_DONE();
}

static void guest_nisv_to_user_stp(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 v0 asm("x20") = 0x1111222233334444ULL;
	register u64 v1 asm("x21") = 0x5555666677778888ULL;

	WRITE_ONCE(expected_abort_pc, (u64)&nisv_stp_insn);
	WRITE_ONCE(expected_abort_x19, MMIO_ADDR);

	/*
	 * Load/store pair instructions always fault with ISV=0 and are not
	 * decoded by kvm_emulate_nisv_ldst(), so they still exit to userspace
	 * via KVM_EXIT_ARM_NISV.
	 */
	asm volatile("nisv_stp_insn:\n\t"
		     "stp x20, x21, [x19, #16]!\n\t"
		     : "+r"(base) : "r"(v0), "r"(v1) : "memory");
	GUEST_FAIL("Expected KVM_EXIT_ARM_NISV for stp, not silent emulation");
}

static void run_nisv_to_user_fallback(void *guest_fn, const char *name,
				      u64 expect_ipa, bool expect_write)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_fn,
					   expect_sea_wb_handler);
	struct kvm_run *run = vcpu->run;

	vm_enable_cap(vm, KVM_CAP_ARM_NISV_TO_USER, 1);

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_ARM_NISV);
	TEST_ASSERT_EQ(run->arm_nisv.fault_ipa, expect_ipa);
	/* The hardware syndrome reaches userspace: WnR gives the direction. */
	TEST_ASSERT(!!(run->arm_nisv.esr_iss & ESR_ELx_WNR) == expect_write,
		    "WnR wrong in KVM_EXIT_ARM_NISV syndrome: 0x%llx",
		    run->arm_nisv.esr_iss);
	TEST_ASSERT(!(run->arm_nisv.esr_iss & ESR_ELx_ISV),
		    "ISV set in KVM_EXIT_ARM_NISV syndrome: 0x%llx",
		    run->arm_nisv.esr_iss);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	vcpu_inject_sea(vcpu);
	expect_ucall_done(vcpu);
	kvm_vm_free(vm);
	ksft_test_result_pass("%s\n", name);
}

static void test_nisv_to_user_interaction(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	struct kvm_run *run;
	u64 stored = 0;
	int gic_fd;

	/*
	 * Decodable pre-index store on userspace MMIO with
	 * KVM_CAP_ARM_NISV_TO_USER enabled must emulate via KVM_EXIT_MMIO with
	 * deferred writeback.
	 */
	vm = vm_create_mmio(&vcpu, guest_nisv_to_user_mmio,
			    unexpected_dabt_handler);
	vm_enable_cap(vm, KVM_CAP_ARM_NISV_TO_USER, 1);
	run = vcpu->run;

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(run->mmio.is_write, "Expected MMIO write");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + MMIO_STRIDE_OFF);
	TEST_ASSERT_EQ(run->mmio.len, 8);
	memcpy(&stored, run->mmio.data, 8);
	TEST_ASSERT_EQ(stored, 0x1122334455667788ULL);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	expect_ucall_sync2(vcpu, MMIO_ADDR + MMIO_STRIDE_OFF,
			   0x1122334455667788ULL);
	expect_ucall_done(vcpu);
	kvm_vm_free(vm);
	ksft_test_result_pass("nisv_to_user_emulates_user_mmio\n");

	/*
	 * Decodable pre-index store and post-index load on in-kernel vGICv3
	 * with KVM_CAP_ARM_NISV_TO_USER enabled must complete in-kernel.
	 */
	if (!kvm_supports_vgic_v3()) {
		ksft_test_result_skip("nisv_to_user_emulates_vgic (no vGICv3)\n");
	} else {
		vm = vm_create_mmio(&vcpu, guest_nisv_to_user_vgic,
				    unexpected_dabt_handler);
		gic_fd = vgic_v3_setup(vm, 1, 64);
		TEST_ASSERT(gic_fd >= 0, "Failed to create vGICv3");
		vm_enable_cap(vm, KVM_CAP_ARM_NISV_TO_USER, 1);

		expect_ucall_sync2(vcpu, GICD_BASE_GPA + GICD_ISENABLER + 4,
				   0x55aa0005U);
		expect_ucall_sync2(vcpu, GICD_BASE_GPA + GICD_ISENABLER + 8,
				   0x55aa0005U);
		expect_ucall_done(vcpu);
		close(gic_fd);
		kvm_vm_free(vm);
		ksft_test_result_pass("nisv_to_user_emulates_vgic\n");
	}

	/*
	 * Non-decodable NISV instructions must still exit to userspace with
	 * KVM_EXIT_ARM_NISV and leave Rn untouched.
	 */
	run_nisv_to_user_fallback(guest_nisv_to_user_stp,
				  "nisv_to_user_fallback_stp",
				  MMIO_ADDR + MMIO_STRIDE_OFF, true);
}

/* --- 6. Narrow writeback accesses --- */

static void guest_narrow_sign_ext(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20");

	/* ldrsw pre-index (+4): reads 4 bytes at +4, x19 -> +4 */
	asm volatile("ldrsw x20, [x19, #4]!"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/* ldrsb post-index (+2): reads 1 byte at +4, x19 -> +6 */
	asm volatile("ldrsb x20, [x19], #2"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/* ldrsh into W, pre-index (+2): reads 2 bytes at +8, x19 -> +8 */
	asm volatile("ldrsh w20, [x19, #2]!"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/* strb post-index (-8): writes 1 byte at +8, x19 -> MMIO_ADDR */
	val = 0xa5;
	asm volatile("strb w20, [x19], #-8"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/* ldrh pre-index (+8) zero-extends over set upper bits, x19 -> +8 */
	val = ~0ULL;
	asm volatile("ldrh w20, [x19, #8]!"
		     : "+r"(base), "+r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	/* str xzr post-index (-8): writes 8 zero bytes at +8, x19 -> MMIO_ADDR */
	asm volatile("str xzr, [x19], #-8"
		     : "+r"(base) :: "memory");
	GUEST_SYNC_ARGS(0, base, 0, 0, 0);

	GUEST_DONE();
}

static void expect_narrow_read(struct kvm_vcpu *vcpu, u64 ipa, u32 len,
			       u64 base_before, u64 data)
{
	struct kvm_run *run = vcpu->run;

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(!run->mmio.is_write, "Expected MMIO read");
	TEST_ASSERT_EQ(run->mmio.phys_addr, ipa);
	TEST_ASSERT_EQ(run->mmio.len, len);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), base_before);
	memset(run->mmio.data, 0, sizeof(run->mmio.data));
	memcpy(run->mmio.data, &data, len);
}

static void test_narrow_sign_ext_userspace(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_narrow_sign_ext,
					   unexpected_dabt_handler);
	struct kvm_run *run = vcpu->run;
	u64 stored = ~0ULL;

	expect_narrow_read(vcpu, MMIO_ADDR + 4, 4, MMIO_ADDR, 0x80000001ULL);
	expect_ucall_sync2(vcpu, MMIO_ADDR + 4, 0xffffffff80000001ULL);

	expect_narrow_read(vcpu, MMIO_ADDR + 4, 1, MMIO_ADDR + 4, 0x80ULL);
	expect_ucall_sync2(vcpu, MMIO_ADDR + 6, 0xffffffffffffff80ULL);

	/* A W destination is sign-extended to 32 bits, then zero-extended. */
	expect_narrow_read(vcpu, MMIO_ADDR + 8, 2, MMIO_ADDR + 6, 0x8001ULL);
	expect_ucall_sync2(vcpu, MMIO_ADDR + 8, 0xffff8001ULL);

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(run->mmio.is_write, "Expected MMIO write");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 8);
	TEST_ASSERT_EQ(run->mmio.len, 1);
	TEST_ASSERT_EQ(run->mmio.data[0], 0xa5);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + 8);
	expect_ucall_sync2(vcpu, MMIO_ADDR, 0xa5);

	expect_narrow_read(vcpu, MMIO_ADDR + 8, 2, MMIO_ADDR, 0x8001ULL);
	expect_ucall_sync2(vcpu, MMIO_ADDR + 8, 0x8001ULL);

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(run->mmio.is_write, "Expected MMIO write");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 8);
	TEST_ASSERT_EQ(run->mmio.len, 8);
	memcpy(&stored, run->mmio.data, 8);
	TEST_ASSERT_EQ(stored, 0);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + 8);
	expect_ucall_sync2(vcpu, MMIO_ADDR, 0);

	expect_ucall_done(vcpu);
	kvm_vm_free(vm);
	ksft_test_result_pass("narrow_sign_ext_userspace\n");
}

/* --- 7. emulate_nisv_ldst=N: the documented NISV behaviour --- */

static void test_nisv_off_without_cap(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_abort_pre,
					   unexpected_dabt_handler);
	int ret;

	ret = __vcpu_run(vcpu);
	TEST_ASSERT(ret == -1 && errno == ENOSYS,
		    "Expected KVM_RUN to fail with ENOSYS, got %d (errno %d)",
		    ret, errno);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	kvm_vm_free(vm);
	ksft_test_result_pass("nisv_off_enosys_without_cap\n");
}

/* --- 8. SP as the base register is never decoded --- */

extern char sp_base_insn;

static void guest_sp_base(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0x5a5a5a5aULL;
	register u64 saved asm("x22");

	/*
	 * Nothing may use the stack while SP points at MMIO, so SP is switched
	 * and restored in one asm statement. The host steps over the store.
	 */
	asm volatile("mov x22, sp\n\t"
		     "mov sp, x19\n\t"
		     "sp_base_insn:\n\t"
		     "str x20, [sp, #16]!\n\t"
		     "mov x19, sp\n\t"
		     "mov sp, x22\n\t"
		     : "+r"(base), "=&r"(saved) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, 0, 0, 0);

	GUEST_DONE();
}

static void test_sp_base_not_decoded(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_sp_base,
					   unexpected_dabt_handler);
	struct kvm_run *run = vcpu->run;
	u64 pc;

	vm_enable_cap(vm, KVM_CAP_ARM_NISV_TO_USER, 1);

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_ARM_NISV);
	TEST_ASSERT_EQ(run->arm_nisv.fault_ipa, MMIO_ADDR + MMIO_STRIDE_OFF);
	TEST_ASSERT(run->arm_nisv.esr_iss & ESR_ELx_WNR,
		    "WnR clear in KVM_EXIT_ARM_NISV syndrome for a store: 0x%llx",
		    run->arm_nisv.esr_iss);

	/* KVM did not complete the access: PC is still on the store. */
	pc = vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.pc));
	TEST_ASSERT_EQ(pc, (u64)&sp_base_insn);

	/* Skip the store without its writeback; SP must still be the base. */
	vcpu_set_reg(vcpu, ARM64_CORE_REG(regs.pc), pc + 4);
	expect_ucall_sync2(vcpu, MMIO_ADDR, 0);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("sp_base_not_decoded\n");
}

/* --- 9. vCPU reset drops an unfinished MMIO access --- */

static void guest_reset_plain(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20");

	/* A valid syndrome: KVM_EXIT_MMIO whatever emulate_nisv_ldst is. */
	asm volatile("ldr x20, [x19]"
		     : "=r"(val) : "r"(base) : "memory");
	GUEST_FAIL("A reset vCPU must not complete the load");
}

static void guest_reset_wb(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20");

	asm volatile("ldr x20, [x19], #16"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_FAIL("A reset vCPU must not complete the load");
}

static void run_reset_case(void *guest_fn, const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm = vm_create_mmio(&vcpu, guest_fn,
					   unexpected_dabt_handler);
	struct kvm_run *run = vcpu->run;
	u64 data = 0x0123456789abcdefULL;

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(!run->mmio.is_write, "Expected MMIO read");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR);
	memcpy(run->mmio.data, &data, 8);

	/* Reset the vCPU as a VMM does on a guest reboot. */
	vcpu_ioctl(vcpu, KVM_ARM_VCPU_INIT, &vcpu->init);

	/* Re-enter only to complete what is pending, then stop. */
	run->immediate_exit = 1;
	TEST_ASSERT(__vcpu_run(vcpu) == -1 && errno == EINTR,
		    "Expected EINTR with immediate_exit");
	run->immediate_exit = 0;

	TEST_ASSERT_EQ(vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.pc)), 0);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), 0);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 20), 0);

	kvm_vm_free(vm);
	ksft_test_result_pass("%s\n", name);
}

int main(void)
{
	bool emulate;

	/* Absent on a kernel without the decoder: nothing here applies. */
	emulate = get_kvm_param_bool("emulate_nisv_ldst");
	test_disable_default_vgic();

	ksft_print_header();
	ksft_set_plan(emulate ? 13 : 6);
	ksft_print_msg("kvm.emulate_nisv_ldst=%c\n", emulate ? 'Y' : 'N');

	if (emulate) {
		test_pre_index_userspace();
		test_post_index_userspace();
		test_inkernel_vgic_writeback();
		run_abort_case(guest_abort_pre, "abort_pre_index_no_wb",
			       MMIO_ADDR + 16, true);
		run_abort_case(guest_abort_post, "abort_post_index_no_wb",
			       MMIO_ADDR, false);
		test_replay_single_writeback();
		test_nisv_to_user_interaction();
		test_narrow_sign_ext_userspace();
		run_reset_case(guest_reset_wb, "reset_drops_pending_wb");
	} else {
		run_nisv_to_user_fallback(guest_abort_pre,
					  "nisv_off_pre_index_store_exits",
					  MMIO_ADDR + MMIO_STRIDE_OFF, true);
		run_nisv_to_user_fallback(guest_abort_post,
					  "nisv_off_post_index_load_exits",
					  MMIO_ADDR, false);
		run_nisv_to_user_fallback(guest_nisv_to_user_stp,
					  "nisv_off_stp_exits",
					  MMIO_ADDR + MMIO_STRIDE_OFF, true);
		test_nisv_off_without_cap();
	}

	test_sp_base_not_decoded();
	run_reset_case(guest_reset_plain, "reset_drops_pending_mmio");

	ksft_finished();
}
