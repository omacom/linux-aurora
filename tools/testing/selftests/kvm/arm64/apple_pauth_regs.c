// SPDX-License-Identifier: GPL-2.0-only

#include <errno.h>
#include <sched.h>
#include <string.h>

#include "kvm_util.h"
#include "processor.h"
#include "test_util.h"

static const struct {
	u64 id;
	const char *name;
	u64 val;
} apple_regs[] = {
	{ ARM64_SYS_REG(3, 6, 15, 2, 3), "KERNKEYLO_EL12", 0x0123456789abcdefULL },
	{ ARM64_SYS_REG(3, 6, 15, 2, 4), "KERNKEYHI_EL12", 0xfedcba9876543210ULL },
	{ ARM64_SYS_REG(3, 6, 15, 15, 0), "APCTL_EL12", 0 },
};

#define APCTL_EL12	ARM64_SYS_REG(3, 6, 15, 15, 0)
#define KERNKEYLO_EL12	ARM64_SYS_REG(3, 6, 15, 2, 3)
#define KERNKEYHI_EL12	ARM64_SYS_REG(3, 6, 15, 2, 4)

#define PAC_PTR		0x0000123456789000ULL
#define PAC_MODIFIER	0x0123456789abcdefULL
#define PAC_KEY_LO	0x1111222233334444ULL
#define PAC_KEY_HI	0x5555666677778888ULL

static void guest_code(void)
{
	GUEST_DONE();
}

struct pac_samples {
	u64 values[4];
};

static void guest_pac(void)
{
	struct pac_samples pac;

	write_sysreg_s(PAC_KEY_LO, SYS_APIAKEYLO_EL1);
	write_sysreg_s(PAC_KEY_HI, SYS_APIAKEYHI_EL1);
	write_sysreg(read_sysreg(sctlr_el1) | SCTLR_ELx_ENIA, sctlr_el1);
	isb();

	for (int i = 0; i < ARRAY_SIZE(pac.values); i++) {
		register u64 ptr asm("x17") = PAC_PTR;
		register u64 modifier asm("x16") = PAC_MODIFIER + i;

		asm volatile("hint #8" : "+r"(ptr) : "r"(modifier));
		pac.values[i] = ptr;
	}
	GUEST_SYNC4(pac.values[0], pac.values[1], pac.values[2], pac.values[3]);
}

static bool reg_listed(const struct kvm_reg_list *list, u64 id)
{
	for (u64 i = 0; i < list->n; i++)
		if (list->reg[i] == id)
			return true;
	return false;
}

static void test_listed(struct kvm_vcpu *vcpu, bool expected)
{
	struct kvm_reg_list *list = vcpu_get_reg_list(vcpu);

	for (int i = 0; i < ARRAY_SIZE(apple_regs); i++)
		TEST_ASSERT(reg_listed(list, apple_regs[i].id) == expected,
			    "%s %s in KVM_GET_REG_LIST", apple_regs[i].name,
			    expected ? "missing" : "present");
	free(list);
	ksft_test_result_pass("%s\n", expected ? "listed" : "not_listed");
}

static void test_hidden(struct kvm_vcpu *vcpu)
{
	for (int i = 0; i < ARRAY_SIZE(apple_regs); i++) {
		u64 val;
		int ret;

		ret = __vcpu_get_reg(vcpu, apple_regs[i].id, &val);
		TEST_ASSERT(ret == -1 && errno == ENOENT,
			    "KVM_GET_ONE_REG %s: %d (errno %d), expected ENOENT",
			    apple_regs[i].name, ret, errno);
		ret = __vcpu_set_reg(vcpu, apple_regs[i].id, 0);
		TEST_ASSERT(ret == -1 && errno == ENOENT,
			    "KVM_SET_ONE_REG %s: %d (errno %d), expected ENOENT",
			    apple_regs[i].name, ret, errno);
	}
	ksft_test_result_pass("one_reg_enoent\n");
}

static void test_reset_and_round_trip(struct kvm_vcpu *vcpu)
{
	struct ucall uc;

	for (int i = 0; i < ARRAY_SIZE(apple_regs); i++)
		TEST_ASSERT_EQ(vcpu_get_reg(vcpu, apple_regs[i].id), 0);
	ksft_test_result_pass("reset_to_zero\n");

	for (int i = 0; i < ARRAY_SIZE(apple_regs); i++)
		vcpu_set_reg(vcpu, apple_regs[i].id, apple_regs[i].val);

	vcpu_run(vcpu);
	switch (get_ucall(vcpu, &uc)) {
	case UCALL_DONE:
		break;
	case UCALL_ABORT:
		REPORT_GUEST_ASSERT(uc);
		break;
	default:
		TEST_FAIL("Unexpected ucall %lu", uc.cmd);
	}

	for (int i = 0; i < ARRAY_SIZE(apple_regs); i++)
		TEST_ASSERT(vcpu_get_reg(vcpu, apple_regs[i].id) == apple_regs[i].val,
			    "%s did not survive a run", apple_regs[i].name);
	ksft_test_result_pass("round_trip_across_run\n");
}

static void test_enable_refused(struct kvm_vm *vm, const char *name)
{
	int ret = __vm_enable_cap(vm, KVM_CAP_ARM_APPLE_PAUTH, 0);

	TEST_ASSERT(ret == -1 && errno == EINVAL,
		    "KVM_ENABLE_CAP(KVM_CAP_ARM_APPLE_PAUTH): %d (errno %d), expected EINVAL",
		    ret, errno);
	ksft_test_result_pass("%s\n", name);
}

static struct pac_samples run_pac(bool apple_pauth, u64 apctl)
{
	struct kvm_vcpu_init init;
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	struct ucall uc;
	struct pac_samples pac = {};

	vm = vm_create(1);
	if (apple_pauth)
		vm_enable_cap(vm, KVM_CAP_ARM_APPLE_PAUTH, 0);
	vm_ioctl(vm, KVM_ARM_PREFERRED_TARGET, &init);
	init.features[0] |= BIT(KVM_ARM_VCPU_PTRAUTH_ADDRESS) |
			    BIT(KVM_ARM_VCPU_PTRAUTH_GENERIC);
	vcpu = aarch64_vcpu_add(vm, 0, &init, guest_pac);
	kvm_arch_vm_finalize_vcpus(vm);

	if (apple_pauth) {
		vcpu_set_reg(vcpu, APCTL_EL12, apctl);
		vcpu_set_reg(vcpu, KERNKEYLO_EL12, 0x0123456789abcdefULL);
		vcpu_set_reg(vcpu, KERNKEYHI_EL12, 0xfedcba9876543210ULL);
	}

	vcpu_run(vcpu);
	switch (get_ucall(vcpu, &uc)) {
	case UCALL_SYNC:
		memcpy(pac.values, uc.args, sizeof(pac.values));
		break;
	case UCALL_ABORT:
		REPORT_GUEST_ASSERT(uc);
		break;
	default:
		TEST_FAIL("Unexpected ucall %lu", uc.cmd);
	}

	kvm_vm_free(vm);
	return pac;
}

static void test_pac(void)
{
	struct pac_samples plain, apple_on, apple_second, plain_after, apple_off;

	if (!kvm_has_cap(KVM_CAP_ARM_PTRAUTH_ADDRESS) ||
	    !kvm_has_cap(KVM_CAP_ARM_PTRAUTH_GENERIC)) {
		ksft_test_result_skip("apple_mode_changes_pac (no ptrauth)\n");
		ksft_test_result_skip("distinct_apple_vm_keys (no ptrauth)\n");
		ksft_test_result_skip("no_leak_to_plain_vm (no ptrauth)\n");
		ksft_test_result_skip("apctl_off_matches_plain (no ptrauth)\n");
		return;
	}

	pin_self_to_cpu(sched_getcpu());
	plain = run_pac(false, 0);
	apple_on = run_pac(true, 1);
	apple_second = run_pac(true, 1);
	plain_after = run_pac(false, 0);
	apple_off = run_pac(true, 0);

	/* A single truncated PAC can collide even with distinct VM keys. */
	TEST_ASSERT(memcmp(apple_on.values, plain.values, sizeof(plain.values)),
		    "All Apple PACs match the plain VM");
	ksft_test_result_pass("apple_mode_changes_pac\n");

	TEST_ASSERT(memcmp(apple_on.values, apple_second.values, sizeof(apple_on.values)),
		    "All PACs match across two Apple-enabled VMs");
	ksft_test_result_pass("distinct_apple_vm_keys\n");

	for (int i = 0; i < ARRAY_SIZE(plain.values); i++)
		TEST_ASSERT_EQ(plain_after.values[i], plain.values[i]);
	ksft_test_result_pass("no_leak_to_plain_vm\n");

	for (int i = 0; i < ARRAY_SIZE(plain.values); i++)
		TEST_ASSERT_EQ(apple_off.values[i], plain.values[i]);
	ksft_test_result_pass("apctl_off_matches_plain\n");
}

int main(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	bool supported;

	supported = kvm_has_cap(KVM_CAP_ARM_APPLE_PAUTH);

	ksft_print_header();
	ksft_set_plan(supported ? 10 : 3);
	ksft_print_msg("KVM_CAP_ARM_APPLE_PAUTH %s\n",
		       supported ? "supported" : "not supported");

	vm = vm_create_with_one_vcpu(&vcpu, guest_code);
	test_listed(vcpu, false);
	test_hidden(vcpu);
	test_enable_refused(vm, supported ? "enable_after_vcpu_refused" :
					    "enable_unsupported_refused");
	kvm_vm_free(vm);

	if (supported) {
		vm = vm_create(1);
		vm_enable_cap(vm, KVM_CAP_ARM_APPLE_PAUTH, 0);
		vcpu = vm_vcpu_add(vm, 0, guest_code);
		kvm_arch_vm_finalize_vcpus(vm);
		test_listed(vcpu, true);
		test_reset_and_round_trip(vcpu);
		kvm_vm_free(vm);

		test_pac();
	}

	ksft_finished();
}
