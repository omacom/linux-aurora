// SPDX-License-Identifier: GPL-2.0-only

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

static bool nisv_ldst;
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
	if (nisv_ldst)
		vm_enable_cap(vm, KVM_CAP_ARM_NISV_LDST, 1);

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

static void guest_pre_index_user(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0x1122334455667788ULL;

	asm volatile("str x20, [x19, #16]!"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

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

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT(!run->mmio.is_write, "Expected MMIO read");
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + MMIO_NEG_OFF);
	TEST_ASSERT_EQ(run->mmio.len, 8);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + MMIO_STRIDE_OFF);
	memcpy(run->mmio.data, &ret_val, 8);

	expect_ucall_sync2(vcpu, MMIO_ADDR + MMIO_NEG_OFF, ret_val);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("pre_index_userspace\n");
}

static void guest_post_index_user(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0xaabbccdd11223344ULL;

	asm volatile("str x20, [x19], #16"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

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

static void guest_inkernel_vgic(void)
{
	register u64 base asm("x19") = GICD_BASE_GPA;
	register u32 typer1 asm("w20");
	register u32 typer2 asm("w21");
	u32 plain;

	plain = READ_ONCE(*(u32 *)(GICD_BASE_GPA + GICD_TYPER));

	asm volatile("ldr w20, [x19, #4]!"
		     : "+r"(base), "=r"(typer1) :: "memory");
	GUEST_SYNC_ARGS(0, base, typer1, 0, 0);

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

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	run->exit_reason = KVM_EXIT_UNKNOWN;
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR);

	expect_ucall_sync2(vcpu, MMIO_ADDR + 16, 0xcafe0001ULL);

	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + 16);

	run->exit_reason = KVM_EXIT_UNKNOWN;
	vcpu_run(vcpu);
	TEST_ASSERT_KVM_EXIT_REASON(vcpu, KVM_EXIT_MMIO);
	TEST_ASSERT_EQ(run->mmio.phys_addr, MMIO_ADDR + 16);
	TEST_ASSERT_EQ(vcpu_get_x(vcpu, 19), MMIO_ADDR + 16);

	memcpy(run->mmio.data, &load_val, 8);
	run->immediate_exit = 1;
	TEST_ASSERT(__vcpu_run(vcpu) == -1 && errno == EINTR,
		    "Expected EINTR with immediate_exit");
	run->immediate_exit = 0;

	expect_ucall_sync2(vcpu, MMIO_ADDR + 32, load_val);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("replay_single_writeback\n");
}

extern char nisv_stp_insn;

static void guest_nisv_to_user_mmio(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0x1122334455667788ULL;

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

	asm volatile("str w20, [x19, #128]!"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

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

	run_nisv_to_user_fallback(guest_nisv_to_user_stp,
				  "nisv_to_user_fallback_stp",
				  MMIO_ADDR + MMIO_STRIDE_OFF, true);
}

static void guest_narrow_sign_ext(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20");

	asm volatile("ldrsw x20, [x19, #4]!"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	asm volatile("ldrsb x20, [x19], #2"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	asm volatile("ldrsh w20, [x19, #2]!"
		     : "+r"(base), "=r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	val = 0xa5;
	asm volatile("strb w20, [x19], #-8"
		     : "+r"(base) : "r"(val) : "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

	val = ~0ULL;
	asm volatile("ldrh w20, [x19, #8]!"
		     : "+r"(base), "+r"(val) :: "memory");
	GUEST_SYNC_ARGS(0, base, val, 0, 0);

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
	ksft_test_result_pass("no_cap_enosys_without_nisv_to_user\n");
}

extern char sp_base_insn;

static void guest_sp_base(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20") = 0x5a5a5a5aULL;
	register u64 saved asm("x22");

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

	pc = vcpu_get_reg(vcpu, ARM64_CORE_REG(regs.pc));
	TEST_ASSERT_EQ(pc, (u64)&sp_base_insn);

	vcpu_set_reg(vcpu, ARM64_CORE_REG(regs.pc), pc + 4);
	expect_ucall_sync2(vcpu, MMIO_ADDR, 0);
	expect_ucall_done(vcpu);

	kvm_vm_free(vm);
	ksft_test_result_pass("sp_base_not_decoded\n");
}

static void guest_reset_plain(void)
{
	register u64 base asm("x19") = MMIO_ADDR;
	register u64 val asm("x20");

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

	vcpu_ioctl(vcpu, KVM_ARM_VCPU_INIT, &vcpu->init);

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
	bool emulate = kvm_has_cap(KVM_CAP_ARM_NISV_LDST);

	test_disable_default_vgic();

	ksft_print_header();
	ksft_set_plan(emulate ? 17 : 6);
	ksft_print_msg("KVM_CAP_ARM_NISV_LDST %s\n",
		       emulate ? "supported" : "not supported");

	if (emulate) {
		nisv_ldst = true;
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
		test_sp_base_not_decoded();
	}

	nisv_ldst = false;
	run_nisv_to_user_fallback(guest_abort_pre,
				  "no_cap_pre_index_store_exits",
				  MMIO_ADDR + MMIO_STRIDE_OFF, true);
	run_nisv_to_user_fallback(guest_abort_post,
				  "no_cap_post_index_load_exits",
				  MMIO_ADDR, false);
	run_nisv_to_user_fallback(guest_nisv_to_user_stp,
				  "no_cap_stp_exits",
				  MMIO_ADDR + MMIO_STRIDE_OFF, true);
	test_nisv_off_without_cap();
	run_reset_case(guest_reset_plain, "reset_drops_pending_mmio");
	if (!emulate)
		test_sp_base_not_decoded();

	ksft_finished();
}
