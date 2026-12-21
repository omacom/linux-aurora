// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>

#include "mt7932/s2idle.h"

static const u8 mac[] = { 2, 3, 4, 5, 6, 7 };

static void magic_fill(u8 *p)
{
	int i;

	memset(p, 0xff, ETH_ALEN);
	for (i = 1; i <= 16; i++)
		memcpy(p + i * ETH_ALEN, mac, ETH_ALEN);
}

static void magic_raw(struct kunit *test)
{
	u8 buf[1 + ETH_HLEN + 7 + MT7932_MAGIC_LEN] = {};
	u8 *p = buf + 1, *payload = p + ETH_HLEN + 7;
	size_t len = sizeof(buf) - 1;
	int i;

	memcpy(p, mac, ETH_ALEN);
	put_unaligned_be16(MT7932_ETH_P_WOL, p + 12);
	magic_fill(payload);
	KUNIT_EXPECT_TRUE(test, mt7932_magic_packet(p, len, mac));
	memset(p, 0xff, ETH_ALEN);
	memset(p + ETH_HLEN, 0xff, 7);
	KUNIT_EXPECT_TRUE(test, mt7932_magic_packet(p, len, mac));
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, len, p));
	for (i = 0; i < len; i++)
		KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, i, mac));
	for (i = 1; i <= 16; i++) {
		payload[i * ETH_ALEN] ^= 1;
		KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, len, mac));
		payload[i * ETH_ALEN] ^= 1;
	}
	put_unaligned_be16(ETH_P_ARP, p + 12);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, len, mac));
}

static void magic_ipv4(struct kunit *test)
{
	u8 p[ETH_HLEN + 4 + 24 + 8 + 3 + MT7932_MAGIC_LEN] = {};
	u8 *ip = p + ETH_HLEN + 4, *udp = ip + 24;
	unsigned int total = sizeof(p) - ETH_HLEN - 4;
	int i;

	put_unaligned_be16(ETH_P_8021Q, p + 12);
	put_unaligned_be16(ETH_P_IP, p + 16);
	ip[0] = 0x46;
	ip[9] = IPPROTO_UDP;
	put_unaligned_be16(total, ip + 2);
	put_unaligned_be16(0x4000, ip + 6);
	put_unaligned_be16(12345, udp + 2);
	put_unaligned_be16(total - 24, udp + 4);
	magic_fill(udp + 11);
	KUNIT_EXPECT_TRUE(test, mt7932_magic_packet(p, sizeof(p), mac));
	for (i = 0; i < sizeof(p); i++)
		KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, i, mac));
	ip[9] = IPPROTO_ICMP;
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	ip[9] = IPPROTO_UDP;
	put_unaligned_be16(0x2000, ip + 6);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	put_unaligned_be16(1, ip + 6);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	put_unaligned_be16(0, ip + 6);
	ip[0] = 0x44;
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	ip[0] = 0x46;
	put_unaligned_be16(23, ip + 2);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	put_unaligned_be16(total - 1, ip + 2);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	put_unaligned_be16(total, ip + 2);
	put_unaligned_be16(7, udp + 4);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	put_unaligned_be16(8, udp + 4);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	put_unaligned_be16(32, ip + 2);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
}

static void magic_ipv6(struct kunit *test)
{
	u8 p[ETH_HLEN + 40 + 8 + MT7932_MAGIC_LEN] = {};
	u8 *ip = p + ETH_HLEN, *udp = ip + 40;
	int i;

	put_unaligned_be16(ETH_P_IPV6, p + 12);
	ip[0] = 0x60;
	ip[6] = IPPROTO_UDP;
	put_unaligned_be16(8 + MT7932_MAGIC_LEN, ip + 4);
	put_unaligned_be16(8 + MT7932_MAGIC_LEN, udp + 4);
	magic_fill(udp + 8);
	KUNIT_EXPECT_TRUE(test, mt7932_magic_packet(p, sizeof(p), mac));
	for (i = 0; i < sizeof(p); i++)
		KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, i, mac));
	ip[6] = 44; /* Fragment header */
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
	ip[6] = IPPROTO_UDP;
	put_unaligned_be16(0, ip + 4);
	KUNIT_EXPECT_FALSE(test, mt7932_magic_packet(p, sizeof(p), mac));
}

static void magic_once(struct kunit *test)
{
	struct mt7932_s2idle s = {};

	KUNIT_EXPECT_FALSE(test, mt7932_s2idle_latch(&s));
	s.match_enabled = true;
	KUNIT_EXPECT_TRUE(test, mt7932_s2idle_latch(&s));
	KUNIT_EXPECT_FALSE(test, mt7932_s2idle_latch(&s));
	KUNIT_EXPECT_EQ(test, s.match_hits, 1);
	s.match_enabled = false;
	KUNIT_EXPECT_TRUE(test, mt7932_s2idle_report(&s));
	KUNIT_EXPECT_FALSE(test, mt7932_s2idle_report(&s));
	s.match_enabled = true;
	KUNIT_EXPECT_FALSE(test, mt7932_s2idle_report(&s));
	KUNIT_EXPECT_FALSE(test, mt7932_s2idle_latch(&s));
	s.match_enabled = true;
	KUNIT_EXPECT_TRUE(test, mt7932_s2idle_latch(&s));
}

static struct kunit_case mt7932_s2idle_cases[] = {
	KUNIT_CASE(magic_raw),
	KUNIT_CASE(magic_ipv4),
	KUNIT_CASE(magic_ipv6),
	KUNIT_CASE(magic_once),
	{}
};

static struct kunit_suite mt7932_s2idle_suite = {
	.name = "mt7932-s2idle",
	.test_cases = mt7932_s2idle_cases,
};

kunit_test_suite(mt7932_s2idle_suite);

MODULE_LICENSE("GPL");
