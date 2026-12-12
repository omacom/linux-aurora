// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the LOCK key that tipd derives from the machine compatible
 */

#include <kunit/test.h>
#include <linux/module.h>

#include "tps6598x.h"

static void tipd_board_lock_key_test(struct kunit *test)
{
	static const struct {
		const char *compatible;
		const char *key;
	} boards[] = {
		/* As the DTs of these boards give it */
		{ "apple,j714s", "417J" },
		{ "apple,j575c", "575J" },
		{ "apple,j700", "007J" },
		/* With and without a variant, of one letter or more */
		{ "apple,j414c", "414J" },
		{ "apple,j516s", "615J" },
		{ "apple,j613", "316J" },
		{ "apple,j833ct", "338J" },
		{ "apple,k114s", "411K" },
	};
	unsigned int i;
	u8 key[4];

	for (i = 0; i < ARRAY_SIZE(boards); i++) {
		KUNIT_EXPECT_EQ_MSG(test, tipd_board_lock_key(boards[i].compatible, key), 0,
				    "%s", boards[i].compatible);
		KUNIT_EXPECT_MEMEQ_MSG(test, key, boards[i].key, sizeof(key),
				       "%s", boards[i].compatible);
	}
}

static void tipd_board_lock_key_not_a_board_test(struct kunit *test)
{
	static const char * const others[] = {
		"", "apple,", "apple,j", "apple,j71", "apple,j71b",
		/* A SoC, the platform, a device of another maker */
		"apple,t8132", "apple,arm-platform", "apple,s8001", "linux,dummy-virt",
		"pine64,j714s",
	};
	unsigned int i;
	u8 key[4] = { 'n', 'o', 'n', 'e' };

	for (i = 0; i < ARRAY_SIZE(others); i++)
		KUNIT_EXPECT_EQ_MSG(test, tipd_board_lock_key(others[i], key), -EOPNOTSUPP,
				    "%s", others[i]);
	KUNIT_EXPECT_MEMEQ(test, key, "none", sizeof(key));
}

static struct kunit_case tipd_key_cases[] = {
	KUNIT_CASE(tipd_board_lock_key_test),
	KUNIT_CASE(tipd_board_lock_key_not_a_board_test),
	{}
};

static struct kunit_suite tipd_key_suite = {
	.name = "tipd-key",
	.test_cases = tipd_key_cases,
};

kunit_test_suite(tipd_key_suite);
MODULE_DESCRIPTION("KUnit tests for the TIPD LOCK key");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
