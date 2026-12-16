/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT7932_S2IDLE_H
#define MT7932_S2IDLE_H

#include <linux/if_ether.h>
#include <linux/in.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#define MT7932_ETH_P_WOL	0x0842
#define MT7932_MAGIC_LEN	(17 * ETH_ALEN)

struct mt7932_s2idle {
	bool requested;
	bool filtering;
	bool match_enabled;
	bool matched;
	bool irq_held;
	u32 noirq_drain;
	u32 irq_thread;
	u32 rx_validated;
	u32 match_hits;
	u32 pm_wakeup_calls;
};

static inline bool mt7932_magic_payload(const u8 *p, size_t len, const u8 *mac)
{
	static const u8 sync[ETH_ALEN] = { [0 ... ETH_ALEN - 1] = 0xff };
	unsigned int i;

	for (; len >= MT7932_MAGIC_LEN; len--, p++) {
		if (memcmp(p, sync, ETH_ALEN))
			continue;
		for (i = 1; i <= 16; i++)
			if (memcmp(p + i * ETH_ALEN, mac, ETH_ALEN))
				break;
		if (i == 17)
			return true;
	}
	return false;
}

/* One optional VLAN tag. Only search the declared transport payload. */
static inline bool mt7932_magic_packet(const u8 *p, size_t len, const u8 *mac)
{
	unsigned int proto, ihl, total, udp;

	if (len < ETH_HLEN)
		return false;
	proto = get_unaligned_be16(p + 12);
	p += ETH_HLEN;
	len -= ETH_HLEN;
	if (proto == ETH_P_8021Q || proto == ETH_P_8021AD) {
		if (len < 4)
			return false;
		proto = get_unaligned_be16(p + 2);
		p += 4;
		len -= 4;
	}

	switch (proto) {
	case MT7932_ETH_P_WOL:
		return mt7932_magic_payload(p, len, mac);
	case ETH_P_IP:
		/* Only DF is allowed in the flags and fragment offset. */
		if (len < 20 || p[0] >> 4 != 4 || p[9] != IPPROTO_UDP ||
		    (get_unaligned_be16(p + 6) & 0xbfff))
			return false;
		ihl = (p[0] & 15) * 4;
		total = get_unaligned_be16(p + 2);
		if (ihl < 20 || total < ihl || total > len)
			return false;
		len = total - ihl;
		p += ihl;
		break;
	case ETH_P_IPV6:
		if (len < 40 || p[0] >> 4 != 6 || p[6] != IPPROTO_UDP)
			return false;
		total = get_unaligned_be16(p + 4);
		if (total > len - 40)
			return false;
		len = total;
		p += 40;
		break;
	default:
		return false;
	}
	if (len < 8)
		return false;
	udp = get_unaligned_be16(p + 4);
	return udp >= 8 && udp <= len && mt7932_magic_payload(p + 8, udp - 8, mac);
}

/* Serialized by response_lock. Closing admission preserves a pending report. */
static inline bool mt7932_s2idle_latch(struct mt7932_s2idle *s)
{
	if (!s->match_enabled || s->matched)
		return false;
	s->matched = true;
	s->match_hits++;
	return true;
}

static inline bool mt7932_s2idle_report(struct mt7932_s2idle *s)
{
	bool matched = s->matched;

	s->matched = false;
	s->match_enabled = false;
	return matched;
}

/* Return true only when the PCI callback owns a depth transition. */
static inline bool mt7932_idle_irq_change(struct mt7932_s2idle *s, bool hold)
{
	if (s->irq_held == hold)
		return false;
	s->irq_held = hold;
	return true;
}

#endif
