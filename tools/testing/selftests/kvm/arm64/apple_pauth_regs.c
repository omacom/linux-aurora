// SPDX-License-Identifier: GPL-2.0-only
/*
 * apple_pauth_regs - Check the Apple PAuth registers KVM gives userspace.
 *
 * kvm.apple_pauth reads back Y only when KVM really handles Apple's PAuth
 * state (the parameter was set, on an M1 or M2 host in VHE mode on bare
 * metal). Then KERNKEYLO_EL12, KERNKEYHI_EL12 and APCTL_EL12 must be listed
 * by KVM_GET_REG_LIST, reset to 0 and round trip through KVM_SET_ONE_REG and
 * KVM_GET_ONE_REG, also across a guest run, which loads them into the CPU
 * and saves them back on the way out. When it reads N (the default, and the
 * only value on any other host) they must be absent from the list and
 * KVM_GET_ONE_REG and KVM_SET_ONE_REG must fail with ENOENT.
 *
 * APCTL stays 0 in the run, so the guest never uses the keys. The test
 * skips when the parameter does not exist.
 */

#include <errno.h>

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

static void guest_code(void)
{
	GUEST_DONE();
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

int main(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	bool on;

	on = get_kvm_param_bool("apple_pauth");

	ksft_print_header();
	ksft_set_plan(on ? 3 : 2);
	ksft_print_msg("kvm.apple_pauth=%c\n", on ? 'Y' : 'N');

	vm = vm_create_with_one_vcpu(&vcpu, guest_code);

	test_listed(vcpu, on);
	if (on)
		test_reset_and_round_trip(vcpu);
	else
		test_hidden(vcpu);

	kvm_vm_free(vm);
	ksft_finished();
}
