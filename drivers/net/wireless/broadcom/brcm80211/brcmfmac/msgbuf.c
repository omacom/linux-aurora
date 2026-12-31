// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2014 Broadcom Corporation
 */

/*******************************************************************************
 * Communicates with the dongle by using dcmd codes.
 * For certain dcmd codes, the dongle interprets string data from the host.
 ******************************************************************************/

#include <linux/types.h>
#include <linux/netdevice.h>
#include <linux/pci.h>
#include <linux/etherdevice.h>
#include <linux/ratelimit.h>

#include <brcm_hw_ids.h>
#include <brcmu_utils.h>
#include <brcmu_wifi.h>

#include "core.h"
#include "debug.h"
#include "proto.h"
#include "msgbuf.h"
#include "commonring.h"
#include "flowring.h"
#include "bus.h"
#include "tracepoint.h"


#define MSGBUF_IOCTL_RESP_TIMEOUT		msecs_to_jiffies(2000)

#define MSGBUF_TYPE_GEN_STATUS			0x1
#define MSGBUF_TYPE_RING_STATUS			0x2
#define MSGBUF_TYPE_FLOW_RING_CREATE		0x3
#define MSGBUF_TYPE_FLOW_RING_CREATE_CMPLT	0x4
#define MSGBUF_TYPE_FLOW_RING_DELETE		0x5
#define MSGBUF_TYPE_FLOW_RING_DELETE_CMPLT	0x6
#define MSGBUF_TYPE_FLOW_RING_FLUSH		0x7
#define MSGBUF_TYPE_FLOW_RING_FLUSH_CMPLT	0x8
#define MSGBUF_TYPE_IOCTLPTR_REQ		0x9
#define MSGBUF_TYPE_IOCTLPTR_REQ_ACK		0xA
#define MSGBUF_TYPE_IOCTLRESP_BUF_POST		0xB
#define MSGBUF_TYPE_IOCTL_CMPLT			0xC
#define MSGBUF_TYPE_EVENT_BUF_POST		0xD
#define MSGBUF_TYPE_WL_EVENT			0xE
#define MSGBUF_TYPE_TX_POST			0xF
#define MSGBUF_TYPE_TX_STATUS			0x10
#define MSGBUF_TYPE_RXBUF_POST			0x11
#define MSGBUF_TYPE_RX_CMPLT			0x12
#define MSGBUF_TYPE_LPBK_DMAXFER		0x13
#define MSGBUF_TYPE_LPBK_DMAXFER_CMPLT		0x14
#define MSGBUF_TYPE_FLOW_RING_RESUME		0x15
#define MSGBUF_TYPE_FLOW_RING_RESUME_CMPLT	0x16
#define MSGBUF_TYPE_FLOW_RING_SUSPEND		0x17
#define MSGBUF_TYPE_FLOW_RING_SUSPEND_CMPLT	0x18
#define MSGBUF_TYPE_INFO_BUF_POST		0x19
#define MSGBUF_TYPE_INFO_BUF_CMPLT		0x1A
#define MSGBUF_TYPE_H2D_RING_CREATE		0x1B
#define MSGBUF_TYPE_D2H_RING_CREATE		0x1C
#define MSGBUF_TYPE_H2D_RING_CREATE_CMPLT	0x1D
#define MSGBUF_TYPE_D2H_RING_CREATE_CMPLT	0x1E
#define MSGBUF_TYPE_H2D_RING_CONFIG		0x1F
#define MSGBUF_TYPE_D2H_RING_CONFIG		0x20
#define MSGBUF_TYPE_H2D_RING_CONFIG_CMPLT	0x21
#define MSGBUF_TYPE_D2H_RING_CONFIG_CMPLT	0x22
#define MSGBUF_TYPE_H2D_MAILBOX_DATA		0x23
#define MSGBUF_TYPE_D2H_MAILBOX_DATA		0x24
#define MSGBUF_TYPE_TIMSTAMP_BUFPOST		0x25
#define MSGBUF_TYPE_HOSTTIMSTAMP		0x26
#define MSGBUF_TYPE_HOSTTIMSTAMP_CMPLT		0x27
#define MSGBUF_TYPE_FIRMWARE_TIMESTAMP		0x28
#define MSGBUF_TYPE_SNAPSHOT_UPLOAD		0x29
#define MSGBUF_TYPE_SNAPSHOT_CMPLT		0x2A
#define MSGBUF_TYPE_H2D_RING_DELETE		0x2B
#define MSGBUF_TYPE_D2H_RING_DELETE		0x2C
#define MSGBUF_TYPE_H2D_RING_DELETE_CMPLT	0x2D
#define MSGBUF_TYPE_D2H_RING_DELETE_CMPLT	0x2E

#define NR_TX_PKTIDS				2048
#define NR_RX_PKTIDS				2048

#define BRCMF_IOCTL_REQ_PKTID			0xFFFE

#define BRCMF_MSGBUF_MAX_PKT_SIZE		2048
#define BRCMF_MSGBUF_MAX_CTL_PKT_SIZE           8192
#define BRCMF_MSGBUF_RXBUFPOST_THRESHOLD	32
#define BRCMF_MSGBUF_MAX_IOCTLRESPBUF_POST	8
#define BRCMF_MSGBUF_MAX_EVENTBUF_POST		8

#define BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_3	0x01
#define BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_11	0x02
#define BRCMF_MSGBUF_PKT_FLAGS_FRAME_MASK	0x07
#define BRCMF_MSGBUF_PKT_FLAGS_PRIO_SHIFT	5

#define BRCMF_MSGBUF_TX_FLUSH_CNT1		32
#define BRCMF_MSGBUF_TX_FLUSH_CNT2		96

#define BRCMF_MSGBUF_DELAY_TXWORKER_THRS	96
#define BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS	32
#define BRCMF_MSGBUF_UPDATE_RX_PTR_THRS		48

#define BRCMF_MAX_TXSTATUS_WAIT_RETRIES		10

#define BRCMF_MSGBUF_TXS_FW_DROPPED		7
#define BRCMF_MSGBUF_HOLD_PROBE_DELAY		msecs_to_jiffies(20)
#define BRCMF_MSGBUF_HOLD_MAX_PARKED		1024
/* Most frames posted and not completed on a ring that can be held. */
#define BRCMF_MSGBUF_HOLD_CAP			64
/* One more than Ethernet, the AWDL wrapper, IPv6 and the longest TCP header:
 * every bare ACK is under it.
 */
#define BRCMF_MSGBUF_HOLD_MIN_LEN		131

struct msgbuf_common_hdr {
	u8				msgtype;
	u8				ifidx;
	u8				flags;
	u8				rsvd0;
	__le32				request_id;
};

struct msgbuf_ioctl_req_hdr {
	struct msgbuf_common_hdr	msg;
	__le32				cmd;
	__le16				trans_id;
	__le16				input_buf_len;
	__le16				output_buf_len;
	__le16				rsvd0[3];
	struct msgbuf_buf_addr		req_buf_addr;
	__le32				rsvd1[2];
};

struct msgbuf_tx_msghdr {
	struct msgbuf_common_hdr	msg;
	u8				txhdr[ETH_HLEN];
	u8				flags;
	u8				seg_cnt;
	struct msgbuf_buf_addr		metadata_buf_addr;
	struct msgbuf_buf_addr		data_buf_addr;
	__le16				metadata_buf_len;
	__le16				data_len;
	__le32				rsvd0;
};

struct msgbuf_rx_bufpost {
	struct msgbuf_common_hdr	msg;
	__le16				metadata_buf_len;
	__le16				data_buf_len;
	__le32				rsvd0;
	struct msgbuf_buf_addr		metadata_buf_addr;
	struct msgbuf_buf_addr		data_buf_addr;
};

struct msgbuf_rx_ioctl_resp_or_event {
	struct msgbuf_common_hdr	msg;
	__le16				host_buf_len;
	__le16				rsvd0[3];
	struct msgbuf_buf_addr		host_buf_addr;
	__le32				rsvd1[4];
};

struct msgbuf_completion_hdr {
	__le16				status;
	__le16				flow_ring_id;
};

/* Data struct for the MSGBUF_TYPE_GEN_STATUS */
struct msgbuf_gen_status {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				write_idx;
	__le32				rsvd0[3];
};

/* Data struct for the MSGBUF_TYPE_RING_STATUS */
struct msgbuf_ring_status {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				write_idx;
	__le16				rsvd0[5];
};

struct msgbuf_rx_event {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				event_data_len;
	__le16				seqnum;
	__le16				rsvd0[4];
};

struct msgbuf_ioctl_resp_hdr {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				resp_len;
	__le16				trans_id;
	__le32				cmd;
	__le32				rsvd0;
};

struct msgbuf_tx_status {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				metadata_len;
	__le16				tx_status;
};

struct msgbuf_rx_complete {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				metadata_len;
	__le16				data_len;
	__le16				data_offset;
	__le16				flags;
	__le32				rx_status_0;
	__le32				rx_status_1;
	__le32				rsvd0;
};

struct msgbuf_tx_flowring_create_req {
	struct msgbuf_common_hdr	msg;
	u8				da[ETH_ALEN];
	u8				sa[ETH_ALEN];
	u8				tid;
	u8				if_flags;
	__le16				flow_ring_id;
	u8				tc;
	u8				priority;
	__le16				int_vector;
	__le16				max_items;
	__le16				len_item;
	struct msgbuf_buf_addr		flow_ring_addr;
};

struct msgbuf_tx_flowring_delete_req {
	struct msgbuf_common_hdr	msg;
	__le16				flow_ring_id;
	__le16				reason;
	__le32				rsvd0[7];
};

struct msgbuf_flowring_create_resp {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				rsvd0[3];
};

struct msgbuf_flowring_delete_resp {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				rsvd0[3];
};

struct msgbuf_flowring_flush_resp {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				rsvd0[3];
};

struct msgbuf_h2d_mailbox_data {
	struct msgbuf_common_hdr	msg;
	__le32				data;
	__le32				rsvd0[7];
};

struct msgbuf_d2h_mailbox_data {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				data;
	__le32				rsvd0[2];
};

struct brcmf_msgbuf_work_item {
	struct list_head queue;
	u32 flowid;
	int ifidx;
	u8 sa[ETH_ALEN];
	u8 da[ETH_ALEN];
};

/*
 * DMA buffers of one size, in pages that hold nothing else and stay mapped
 * while the rings exist. An IOMMU maps whole pages, so a device that reads or
 * writes past the length it was given still reaches only other buffers of the
 * pool, never an skb or other host memory. A frame is copied into a buffer to
 * be sent, and out of one when it was received; the buffer then goes back to
 * the pool.
 */
struct brcmf_msgbuf_pool {
	struct device *dev;
	enum dma_data_direction direction;
	u32 buf_size;
	u32 chunk_size;
	u32 bufs_per_chunk;
	u32 nr_chunks;
	void **chunk_cpu;
	dma_addr_t *chunk_dma;
	spinlock_t lock;	/* protects free, nr_free and busy */
	u32 *free;
	u32 nr_free;
	unsigned long *busy;	/* posted, until its completion */
};

struct brcmf_msgbuf {
	struct brcmf_pub *drvr;

	struct brcmf_commonring **commonrings;
	struct brcmf_commonring **flowrings;
	dma_addr_t *flowring_dma_handle;

	u16 max_flowrings;
	u16 max_submissionrings;
	u16 max_completionrings;

	u16 rx_dataoffset;
	u32 max_rxbufpost;
	u16 rx_metadata_offset;
	u32 rxbufpost;

	u32 max_ioctlrespbuf;
	u32 cur_ioctlrespbuf;
	u32 max_eventbuf;
	u32 cur_eventbuf;

	void *ioctbuf;
	dma_addr_t ioctbuf_handle;
	u32 ioctbuf_phys_hi;
	u32 ioctbuf_phys_lo;
	int ioctl_resp_status;
	u32 ioctl_resp_ret_len;
	struct sk_buff *ioctl_resp;

	u16 data_seq_no;
	u16 ioctl_seq_no;
	u32 reqid;
	wait_queue_head_t ioctl_resp_wait;
	bool ctl_completed;
	u32 ctl_stalls;

	struct brcmf_msgbuf_pktids *tx_pktids;
	struct brcmf_msgbuf_pktids *rx_pktids;
	struct brcmf_msgbuf_pool tx_pool;
	struct brcmf_msgbuf_pool rx_data_pool;
	struct brcmf_msgbuf_pool rx_ctl_pool;
	struct brcmf_flowring *flow;

	struct workqueue_struct *txflow_wq;
	struct work_struct txflow_work;
	bool tx_suspended;
	unsigned long *flow_map;
	unsigned long *txstatus_done_map;

	struct work_struct flowring_work;
	spinlock_t flowring_work_lock;
	struct list_head work_queue;

	/* hold_lock also covers the next three fields and arming the work. */
	spinlock_t hold_lock;
	struct delayed_work hold_dwork;
	bool hold_stopped;
	DECLARE_BITMAP(hold_closed_ifs, BRCMF_MAX_IFS);
	u32 hold_epoch[BRCMF_MAX_IFS];

	struct brcmf_msgbuf_hold *holds;
	/* Frames parked on all holds; under hold_lock. */
	u32 hold_parked;
};

/* One ring's hold: the frames the firmware dropped, in the order first posted. */
struct brcmf_msgbuf_hold {
	/* Under hold_lock; held is also read under the commonring lock. */
	struct sk_buff_head parked;
	unsigned long first;
	unsigned long due;
	u32 gen;
	u16 count;
	u8 ifidx;
	bool held;
	bool probing;
	bool resuming;
	/* The last hold ended without an acknowledged probe. */
	bool lapsed;

	/* Under the ring's commonring lock. */
	u32 post_gen;
	u32 seq;
	bool unicast;
};

/* Where the host queued a frame, in skb->cb, to put it back there. */
struct brcmf_msgbuf_hold_cb {
	u32 gen;
	u32 epoch;
	u32 seq;
	u16 flowid;
	u16 holdcnt;
	u8 ifidx;
	u8 tries;
	u8 awdl:1;
	u8 hold:1;
	u8 probe:1;
};

static struct brcmf_msgbuf_hold_cb *brcmf_msgbuf_rq(struct sk_buff *skb)
{
	BUILD_BUG_ON(sizeof(struct brcmf_msgbuf_hold_cb) > sizeof(skb->cb));
	return (struct brcmf_msgbuf_hold_cb *)skb->cb;
}

static bool brcmf_msgbuf_hold_on(void)
{
	return READ_ONCE(brcmf_awdl_hold_ms) > 0;
}

/* 0 for a ring that is not capped. */
static u32 brcmf_msgbuf_hold_cap(const struct brcmf_msgbuf_hold *hold)
{
	if (!READ_ONCE(hold->unicast) || !brcmf_msgbuf_hold_on())
		return 0;
	return BRCMF_MSGBUF_HOLD_CAP;
}

/* False for a parked frame that is off, or older than its interface's last close. */
static bool brcmf_msgbuf_hold_live(struct brcmf_msgbuf *msgbuf,
				   struct sk_buff *skb)
{
	struct brcmf_msgbuf_hold_cb *rq = brcmf_msgbuf_rq(skb);

	return brcmf_msgbuf_hold_on() && !READ_ONCE(msgbuf->tx_suspended) &&
	       rq->epoch == READ_ONCE(msgbuf->hold_epoch[rq->ifidx]);
}

/* True for a queued frame that is not to be posted: one a hold has had that is
 * no longer live, or an AWDL frame queued before its interface's last close.
 */
static bool brcmf_msgbuf_hold_stale(struct brcmf_msgbuf *msgbuf,
				    struct sk_buff *skb)
{
	struct brcmf_msgbuf_hold_cb *rq = brcmf_msgbuf_rq(skb);

	if (rq->hold)
		return !brcmf_msgbuf_hold_live(msgbuf, skb);
	return rq->awdl && brcmf_msgbuf_hold_on() &&
	       rq->epoch != READ_ONCE(msgbuf->hold_epoch[rq->ifidx]);
}

/*
 * pktid->allocated: a slot is claimed (FREE -> RESERVED) before its fields
 * are filled and only published (RESERVED -> READY, release) once they are.
 * A completion reads the fields only after it sees READY (acquire), and a
 * completion for a RESERVED slot is stray: it names a packet id the device
 * was not given yet, so the slot is left to its owner. A TX slot stays
 * RESERVED until its message has a place in the ring, so the TX worker can
 * still take it back when the ring is full.
 *
 * A completion takes a READY slot over with READY -> CLAIMED (cmpxchg,
 * acquire) before it reads the fields, so only one consumer ever gets the
 * slot's skb and buffer; a second completion for the same id finds CLAIMED
 * or FREE and does nothing.
 */
#define BRCMF_MSGBUF_PKTID_FREE		0
#define BRCMF_MSGBUF_PKTID_RESERVED	1
#define BRCMF_MSGBUF_PKTID_READY	2
#define BRCMF_MSGBUF_PKTID_CLAIMED	3

struct brcmf_msgbuf_pktid {
	atomic_t  allocated;
	u16 data_offset;
	struct sk_buff *skb;
	dma_addr_t physaddr;
	/* the posted buffer, physaddr being its DMA address */
	struct brcmf_msgbuf_pool *pool;
	u32 buf;
};

struct brcmf_msgbuf_pktids {
	u32 array_size;
	u32 last_allocated_idx;
	enum dma_data_direction direction;
	struct brcmf_msgbuf_pktid *array;
};

static void brcmf_msgbuf_rxbuf_ioctlresp_post(struct brcmf_msgbuf *msgbuf);


/*
 * BCM4378, BCM4387 and BCM4388 firmware can read buffers posted for receive.
 * Since the packet-ID direction is now honored, DMA_FROM_DEVICE makes those
 * buffers write-only on permission-enforcing IOMMUs. Keep RX data, event and
 * ioctl-response buffers readable, with the same direction used for mapping
 * and unmapping.
 */
static enum dma_data_direction
brcmf_msgbuf_rx_dma_direction(struct device *dev)
{
	struct pci_dev *pdev;

	if (!dev_is_pci(dev))
		return DMA_FROM_DEVICE;

	pdev = to_pci_dev(dev);
	if (pdev->vendor == PCI_VENDOR_ID_BROADCOM &&
	    (pdev->device == BRCM_PCIE_4378_DEVICE_ID ||
	     pdev->device == BRCM_PCIE_4387_DEVICE_ID ||
	     pdev->device == BRCM_PCIE_4388_DEVICE_ID)) {
		dev_info(dev, "using bidirectional receive DMA\n");
		return DMA_BIDIRECTIONAL;
	}

	return DMA_FROM_DEVICE;
}

static struct brcmf_msgbuf_pktids *
brcmf_msgbuf_init_pktids(u32 nr_array_entries,
			 enum dma_data_direction direction)
{
	struct brcmf_msgbuf_pktid *array;
	struct brcmf_msgbuf_pktids *pktids;

	array = kzalloc_objs(*array, nr_array_entries);
	if (!array)
		return NULL;

	pktids = kzalloc_obj(*pktids);
	if (!pktids) {
		kfree(array);
		return NULL;
	}
	pktids->array = array;
	pktids->array_size = nr_array_entries;
	pktids->direction = direction;

	return pktids;
}


static int
brcmf_msgbuf_claim_pktid(struct brcmf_msgbuf_pktids *pktids, u32 *idx)
{
	struct brcmf_msgbuf_pktid *array;
	u32 count;

	array = pktids->array;
	*idx = pktids->last_allocated_idx;

	count = 0;
	do {
		(*idx)++;
		if (*idx == pktids->array_size)
			*idx = 0;
		if (atomic_read(&array[*idx].allocated) ==
		    BRCMF_MSGBUF_PKTID_FREE &&
		    atomic_cmpxchg(&array[*idx].allocated,
				   BRCMF_MSGBUF_PKTID_FREE,
				   BRCMF_MSGBUF_PKTID_RESERVED) ==
		    BRCMF_MSGBUF_PKTID_FREE)
			break;
		count++;
	} while (count < pktids->array_size);

	if (count == pktids->array_size)
		return -ENOMEM;

	pktids->last_allocated_idx = *idx;

	return 0;
}


static void brcmf_msgbuf_pool_free(struct brcmf_msgbuf_pool *pool)
{
	u32 i;

	for (i = 0; pool->chunk_cpu && i < pool->nr_chunks; i++)
		if (pool->chunk_cpu[i])
			dma_free_noncoherent(pool->dev, pool->chunk_size,
					     pool->chunk_cpu[i],
					     pool->chunk_dma[i],
					     pool->direction);
	kfree(pool->chunk_cpu);
	kfree(pool->chunk_dma);
	kfree(pool->free);
	bitmap_free(pool->busy);
	pool->chunk_cpu = NULL;
	pool->chunk_dma = NULL;
	pool->free = NULL;
	pool->busy = NULL;
	pool->nr_free = 0;
}


static int brcmf_msgbuf_pool_init(struct device *dev,
				  struct brcmf_msgbuf_pool *pool,
				  u32 nr_bufs, u32 buf_size,
				  enum dma_data_direction direction)
{
	u32 i;

	pool->dev = dev;
	pool->direction = direction;
	pool->buf_size = buf_size;
	pool->chunk_size = PAGE_ALIGN(buf_size);
	pool->bufs_per_chunk = pool->chunk_size / buf_size;
	pool->nr_chunks = DIV_ROUND_UP(nr_bufs, pool->bufs_per_chunk);
	spin_lock_init(&pool->lock);

	pool->chunk_cpu = kcalloc(pool->nr_chunks, sizeof(*pool->chunk_cpu),
				  GFP_KERNEL);
	pool->chunk_dma = kcalloc(pool->nr_chunks, sizeof(*pool->chunk_dma),
				  GFP_KERNEL);
	pool->free = kcalloc(nr_bufs, sizeof(*pool->free), GFP_KERNEL);
	pool->busy = bitmap_zalloc(nr_bufs, GFP_KERNEL);
	if (!pool->chunk_cpu || !pool->chunk_dma || !pool->free || !pool->busy)
		goto fail;

	for (i = 0; i < pool->nr_chunks; i++) {
		pool->chunk_cpu[i] = dma_alloc_noncoherent(dev,
							   pool->chunk_size,
							   &pool->chunk_dma[i],
							   direction,
							   GFP_KERNEL);
		if (!pool->chunk_cpu[i])
			goto fail;
		/* The device sees the zeroed pages, not what was there. */
		dma_sync_single_for_device(dev, pool->chunk_dma[i],
					   pool->chunk_size, direction);
	}

	for (i = 0; i < nr_bufs; i++)
		pool->free[i] = nr_bufs - 1 - i;
	pool->nr_free = nr_bufs;

	return 0;

fail:
	brcmf_msgbuf_pool_free(pool);
	return -ENOMEM;
}


static dma_addr_t brcmf_msgbuf_buf_dma(struct brcmf_msgbuf_pool *pool,
				       u32 buf)
{
	return pool->chunk_dma[buf / pool->bufs_per_chunk] +
	       (buf % pool->bufs_per_chunk) * pool->buf_size;
}


static void *brcmf_msgbuf_buf_cpu(struct brcmf_msgbuf_pool *pool, u32 buf)
{
	return pool->chunk_cpu[buf / pool->bufs_per_chunk] +
	       (buf % pool->bufs_per_chunk) * pool->buf_size;
}


static int brcmf_msgbuf_buf_get(struct brcmf_msgbuf_pool *pool, u32 *buf)
{
	unsigned long flags;

	spin_lock_irqsave(&pool->lock, flags);
	if (!pool->nr_free) {
		spin_unlock_irqrestore(&pool->lock, flags);
		return -ENOMEM;
	}
	*buf = pool->free[--pool->nr_free];
	__set_bit(*buf, pool->busy);
	spin_unlock_irqrestore(&pool->lock, flags);

	return 0;
}


/*
 * A completion the firmware sends for a packet id being posted can name a
 * buffer already back in the pool: it is not returned twice.
 */
static void brcmf_msgbuf_buf_put(struct brcmf_msgbuf_pool *pool, u32 buf)
{
	unsigned long flags;

	spin_lock_irqsave(&pool->lock, flags);
	if (__test_and_clear_bit(buf, pool->busy))
		pool->free[pool->nr_free++] = buf;
	spin_unlock_irqrestore(&pool->lock, flags);
}


/* Post a receive buffer whose data starts data_offset bytes into it. */
static int
brcmf_msgbuf_alloc_rx_pktid(struct brcmf_msgbuf_pktids *pktids,
			    struct brcmf_msgbuf_pool *pool, u16 data_offset,
			    dma_addr_t *physaddr, u32 *idx)
{
	struct brcmf_msgbuf_pktid *pktid;
	u32 buf;

	if (brcmf_msgbuf_buf_get(pool, &buf))
		return -ENOMEM;
	if (brcmf_msgbuf_claim_pktid(pktids, idx)) {
		brcmf_msgbuf_buf_put(pool, buf);
		return -ENOMEM;
	}

	*physaddr = brcmf_msgbuf_buf_dma(pool, buf);
	dma_sync_single_for_device(pool->dev, *physaddr, pool->buf_size,
				   pool->direction);

	pktid = &pktids->array[*idx];
	pktid->data_offset = data_offset;
	pktid->physaddr = *physaddr;
	pktid->skb = NULL;
	pktid->pool = pool;
	pktid->buf = buf;
	atomic_set_release(&pktid->allocated, BRCMF_MSGBUF_PKTID_READY);

	return 0;
}


/*
 * Fill a slot for a frame to be sent: copy it, from data_offset on, into a
 * buffer of the pool. -EMSGSIZE if it does not fit one. The slot is left
 * RESERVED: the caller publishes it with brcmf_msgbuf_post_tx_pktid() once
 * the message is in the ring, or gives it back with
 * brcmf_msgbuf_unclaim_tx_pktid().
 */
static int
brcmf_msgbuf_alloc_tx_pktid(struct brcmf_msgbuf_pktids *pktids,
			    struct brcmf_msgbuf_pool *pool,
			    struct sk_buff *skb, u16 data_offset,
			    dma_addr_t *physaddr, u32 *idx)
{
	struct brcmf_msgbuf_pktid *pktid;
	u32 len = skb->len - data_offset;
	u32 buf;

	if (len > pool->buf_size)
		return -EMSGSIZE;
	if (brcmf_msgbuf_buf_get(pool, &buf))
		return -ENOMEM;
	if (brcmf_msgbuf_claim_pktid(pktids, idx)) {
		brcmf_msgbuf_buf_put(pool, buf);
		return -ENOMEM;
	}

	*physaddr = brcmf_msgbuf_buf_dma(pool, buf);
	memcpy(brcmf_msgbuf_buf_cpu(pool, buf), skb->data + data_offset, len);
	dma_sync_single_for_device(pool->dev, *physaddr, len, pool->direction);

	pktid = &pktids->array[*idx];
	pktid->data_offset = data_offset;
	pktid->physaddr = *physaddr;
	pktid->skb = skb;
	pktid->pool = pool;
	pktid->buf = buf;

	return 0;
}


/*
 * Publish a filled TX slot: from here on its skb belongs to the completion,
 * which reads the slot after an acquire.
 */
static void
brcmf_msgbuf_post_tx_pktid(struct brcmf_msgbuf_pktids *pktids, u32 idx)
{
	atomic_set_release(&pktids->array[idx].allocated,
			   BRCMF_MSGBUF_PKTID_READY);
}


/*
 * Give back a TX slot that was never posted. It is still RESERVED, so no
 * completion has touched it, and the caller keeps the skb.
 */
static void
brcmf_msgbuf_unclaim_tx_pktid(struct brcmf_msgbuf_pktids *pktids, u32 idx)
{
	struct brcmf_msgbuf_pktid *pktid = &pktids->array[idx];

	pktid->skb = NULL;
	brcmf_msgbuf_buf_put(pktid->pool, pktid->buf);
	atomic_set_release(&pktid->allocated, BRCMF_MSGBUF_PKTID_FREE);
}


/*
 * Take a completed receive buffer back from the device. Copy len bytes from
 * offset into the data as posted to a new skb, and return the buffer to its
 * pool. A range outside the buffer is cut at its end; one that starts past it
 * drops the buffer.
 */
static struct sk_buff *
brcmf_msgbuf_get_rx_pktid(struct brcmf_msgbuf_pktids *pktids, u32 idx,
			  u32 offset, u32 len)
{
	struct brcmf_msgbuf_pktid *pktid;
	struct brcmf_msgbuf_pool *pool;
	struct sk_buff *skb = NULL;
	u32 size;

	if (idx >= pktids->array_size) {
		brcmf_err("Invalid packet id %d (max %d)\n", idx,
			  pktids->array_size);
		return NULL;
	}
	pktid = &pktids->array[idx];
	switch (atomic_cmpxchg_acquire(&pktid->allocated,
				       BRCMF_MSGBUF_PKTID_READY,
				       BRCMF_MSGBUF_PKTID_CLAIMED)) {
	case BRCMF_MSGBUF_PKTID_READY:
		break;
	case BRCMF_MSGBUF_PKTID_RESERVED:
		brcmf_err("packet id %d: completion before the slot was posted\n",
			  idx);
		return NULL;
	case BRCMF_MSGBUF_PKTID_CLAIMED:
		brcmf_err("packet id %d: already being completed\n", idx);
		return NULL;
	default:
		brcmf_err("Invalid packet id %d (not in use)\n", idx);
		return NULL;
	}

	pool = pktid->pool;
	size = pool->buf_size - pktid->data_offset;
	if (offset > size) {
		brcmf_err("packet id %d: data offset %u past its %u bytes\n",
			  idx, offset, size);
		goto release;
	}
	offset += pktid->data_offset;
	len = min(len, pool->buf_size - offset);

	dma_sync_single_for_cpu(pool->dev, pktid->physaddr + offset, len,
				pool->direction);
	skb = brcmu_pkt_buf_get_skb(len);
	if (skb)
		memcpy(skb->data,
		       brcmf_msgbuf_buf_cpu(pool, pktid->buf) + offset, len);
	else
		brcmf_err("Failed to alloc SKB\n");

release:
	brcmf_msgbuf_buf_put(pool, pktid->buf);
	atomic_set_release(&pktid->allocated, BRCMF_MSGBUF_PKTID_FREE);
	return skb;
}


static struct sk_buff *
brcmf_msgbuf_get_pktid(struct brcmf_msgbuf_pktids *pktids, u32 idx)
{
	struct brcmf_msgbuf_pktid *pktid;
	struct brcmf_msgbuf_pool *pool;
	struct sk_buff *skb;
	u32 buf;

	if (idx >= pktids->array_size) {
		brcmf_err("Invalid packet id %d (max %d)\n", idx,
			  pktids->array_size);
		return NULL;
	}
	pktid = &pktids->array[idx];
	switch (atomic_cmpxchg_acquire(&pktid->allocated,
				       BRCMF_MSGBUF_PKTID_READY,
				       BRCMF_MSGBUF_PKTID_CLAIMED)) {
	case BRCMF_MSGBUF_PKTID_READY:
		break;
	case BRCMF_MSGBUF_PKTID_RESERVED:
		/*
		 * Still being filled by brcmf_msgbuf_alloc_tx_pktid(): the
		 * completion is stray. Leave the slot alone rather than free
		 * the previous skb again.
		 */
		WARN_ON_ONCE(1);
		brcmf_err("packet id %d: completion before the slot was posted\n",
			  idx);
		return NULL;
	case BRCMF_MSGBUF_PKTID_CLAIMED:
		brcmf_err("packet id %d: already being completed\n", idx);
		return NULL;
	default:
		brcmf_err("Invalid packet id %d (not in use)\n", idx);
		return NULL;
	}

	/*
	 * The slot is ours now (CLAIMED). Read everything out of it before it
	 * is released: once allocated drops to FREE the TX worker may claim the slot again and
	 * overwrite it.
	 */
	skb = pktid->skb;
	pool = pktid->pool;
	buf = pktid->buf;
	pktid->skb = NULL;
	brcmf_msgbuf_buf_put(pool, buf);
	atomic_set_release(&pktid->allocated, BRCMF_MSGBUF_PKTID_FREE);
	return skb;
}


static void
brcmf_msgbuf_release_array(struct brcmf_msgbuf_pktids *pktids)
{
	struct brcmf_msgbuf_pktid *array;
	u32 count;

	array = pktids->array;
	count = 0;
	do {
		/* The buffers go with their pools; a frame not sent is freed. */
		if (atomic_read(&array[count].allocated) ==
		    BRCMF_MSGBUF_PKTID_READY)
			brcmu_pkt_buf_free_skb(array[count].skb);
		count++;
	} while (count < pktids->array_size);

	kfree(array);
	kfree(pktids);
}


static void brcmf_msgbuf_release_pktids(struct brcmf_msgbuf *msgbuf)
{
	if (msgbuf->rx_pktids)
		brcmf_msgbuf_release_array(msgbuf->rx_pktids);
	brcmf_msgbuf_pool_free(&msgbuf->rx_data_pool);
	brcmf_msgbuf_pool_free(&msgbuf->rx_ctl_pool);
	brcmu_pkt_buf_free_skb(msgbuf->ioctl_resp);
	msgbuf->ioctl_resp = NULL;
	if (msgbuf->tx_pktids)
		brcmf_msgbuf_release_array(msgbuf->tx_pktids);
	brcmf_msgbuf_pool_free(&msgbuf->tx_pool);
}


static int brcmf_msgbuf_tx_ioctl(struct brcmf_pub *drvr, int ifidx,
				 uint cmd, void *buf, uint len)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	struct msgbuf_ioctl_req_hdr *request;
	u16 buf_len;
	void *ret_ptr;
	int err;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		return -ENOMEM;
	}

	msgbuf->reqid++;

	request = (struct msgbuf_ioctl_req_hdr *)ret_ptr;
	request->msg.msgtype = MSGBUF_TYPE_IOCTLPTR_REQ;
	request->msg.ifidx = (u8)ifidx;
	request->msg.flags = 0;
	request->msg.request_id = cpu_to_le32(BRCMF_IOCTL_REQ_PKTID);
	request->cmd = cpu_to_le32(cmd);
	request->output_buf_len = cpu_to_le16(len);
	request->trans_id = cpu_to_le16(msgbuf->reqid);

	buf_len = min_t(u16, len, BRCMF_TX_IOCTL_MAX_MSG_SIZE);
	request->input_buf_len = cpu_to_le16(buf_len);
	request->req_buf_addr.high_addr = cpu_to_le32(msgbuf->ioctbuf_phys_hi);
	request->req_buf_addr.low_addr = cpu_to_le32(msgbuf->ioctbuf_phys_lo);
	if (buf)
		memcpy(msgbuf->ioctbuf, buf, buf_len);
	else
		memset(msgbuf->ioctbuf, 0, buf_len);

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);

	return err;
}


static int brcmf_msgbuf_ioctl_resp_wait(struct brcmf_msgbuf *msgbuf)
{
	return wait_event_timeout(msgbuf->ioctl_resp_wait,
				  msgbuf->ctl_completed,
				  MSGBUF_IOCTL_RESP_TIMEOUT);
}


static void brcmf_msgbuf_ioctl_resp_wake(struct brcmf_msgbuf *msgbuf)
{
	msgbuf->ctl_completed = true;
	wake_up(&msgbuf->ioctl_resp_wait);
}


static int brcmf_msgbuf_query_dcmd_len(struct brcmf_pub *drvr, int ifidx,
				   uint cmd, void *buf, uint len, int *fwerr,
				    u32 *ret_len)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct sk_buff *skb = NULL;
	int timeout;
	int err;

	brcmf_dbg(MSGBUF, "ifidx=%d, cmd=%d, len=%d\n", ifidx, cmd, len);
	*fwerr = 0;
	if (ret_len)
		*ret_len = 0;
	/* A response that came after its request timed out is not this one. */
	brcmu_pkt_buf_free_skb(xchg(&msgbuf->ioctl_resp, NULL));
	msgbuf->ctl_completed = false;
	err = brcmf_msgbuf_tx_ioctl(drvr, ifidx, cmd, buf, len);
	if (err) {
		/* A full control ring means the dongle stopped consuming it. */
		if (err == -ENOMEM)
			brcmf_bus_ctl_stall(drvr->bus_if, ++msgbuf->ctl_stalls);
		return err;
	}

	timeout = brcmf_msgbuf_ioctl_resp_wait(msgbuf);
	if (!timeout) {
		bphy_err(drvr, "Timeout on response for query command\n");
		brcmf_bus_ctl_stall(drvr->bus_if, ++msgbuf->ctl_stalls);
		return -EIO;
	}
	msgbuf->ctl_stalls = 0;

	skb = xchg(&msgbuf->ioctl_resp, NULL);
	if (msgbuf->ioctl_resp_ret_len != 0) {
		if (!skb)
			return -EBADF;

		if (ret_len && msgbuf->ioctl_resp_ret_len > skb->len) {
			brcmu_pkt_buf_free_skb(skb);
			return -EBADMSG;
		}
		memcpy(buf, skb->data, min_t(u32, len, skb->len));
	}
	brcmu_pkt_buf_free_skb(skb);

	if (ret_len)
		*ret_len = min_t(u32, len, msgbuf->ioctl_resp_ret_len);
	*fwerr = msgbuf->ioctl_resp_status;
	return 0;
}


static int brcmf_msgbuf_query_dcmd(struct brcmf_pub *drvr, int ifidx,
				 uint cmd, void *buf, uint len, int *fwerr)
{
	return brcmf_msgbuf_query_dcmd_len(drvr, ifidx, cmd, buf, len,
					 fwerr, NULL);
}


static int brcmf_msgbuf_set_dcmd(struct brcmf_pub *drvr, int ifidx,
				 uint cmd, void *buf, uint len, int *fwerr)
{
	return brcmf_msgbuf_query_dcmd(drvr, ifidx, cmd, buf, len, fwerr);
}


static int brcmf_msgbuf_hdrpull(struct brcmf_pub *drvr, bool do_fws,
				struct sk_buff *skb, struct brcmf_if **ifp)
{
	return -ENODEV;
}

static void brcmf_msgbuf_rxreorder(struct brcmf_if *ifp, struct sk_buff *skb)
{
}

/* Free the host state of a flowring. The ring's commonring lock, which the tx
 * flow worker holds while it uses the ring, also orders this with the tx
 * status lookup in brcmf_msgbuf_flowring_ifidx(). A commonring that was never
 * configured has no initialized lock; no frame was ever posted on it, so no tx
 * status can refer to it.
 */
static void
brcmf_msgbuf_flowring_delete(struct brcmf_msgbuf *msgbuf, u16 flowid)
{
	struct brcmf_commonring *commonring = msgbuf->flowrings[flowid];

	if (!commonring->inited) {
		brcmf_flowring_delete(msgbuf->flow, flowid);
		return;
	}

	brcmf_commonring_lock(commonring);
	brcmf_flowring_delete(msgbuf->flow, flowid);
	brcmf_commonring_unlock(commonring);
}

/* The interface index the host gave a flowring, or 0 once the ring is gone. */
static u8
brcmf_msgbuf_flowring_ifidx(struct brcmf_msgbuf *msgbuf, u16 flowid)
{
	struct brcmf_commonring *commonring = msgbuf->flowrings[flowid];
	u8 ifidx = 0;

	if (!commonring->inited)
		return 0;

	brcmf_commonring_lock(commonring);
	if (msgbuf->flow->rings[flowid])
		ifidx = brcmf_flowring_ifidx_get(msgbuf->flow, flowid);
	brcmf_commonring_unlock(commonring);

	return ifidx;
}

static void
brcmf_msgbuf_remove_flowring(struct brcmf_msgbuf *msgbuf, u16 flowid)
{
	u32 dma_sz;
	void *dma_buf;

	brcmf_dbg(MSGBUF, "Removing flowring %d\n", flowid);

	dma_sz = BRCMF_H2D_TXFLOWRING_MAX_ITEM * BRCMF_H2D_TXFLOWRING_ITEMSIZE;
	dma_buf = msgbuf->flowrings[flowid]->buf_addr;
	dma_free_coherent(msgbuf->drvr->bus_if->dev, dma_sz, dma_buf,
			  msgbuf->flowring_dma_handle[flowid]);

	brcmf_msgbuf_flowring_delete(msgbuf, flowid);
}

static bool brcmf_msgbuf_get_flowid(struct brcmf_msgbuf *msgbuf,
				    u16 flow_ring_id, u16 *flowid)
{
	u32 id = flow_ring_id;

	if (id < BRCMF_H2D_MSGRING_FLOWRING_IDSTART) {
		bphy_err(msgbuf->drvr, "invalid flowring id %u\n",
			 flow_ring_id);
		return false;
	}

	id -= BRCMF_H2D_MSGRING_FLOWRING_IDSTART;
	if (id >= msgbuf->max_flowrings) {
		bphy_err(msgbuf->drvr, "invalid flowring id %u\n",
			 flow_ring_id);
		return false;
	}

	*flowid = id;
	return true;
}


static struct brcmf_msgbuf_work_item *
brcmf_msgbuf_dequeue_work(struct brcmf_msgbuf *msgbuf)
{
	struct brcmf_msgbuf_work_item *work = NULL;
	ulong flags;

	spin_lock_irqsave(&msgbuf->flowring_work_lock, flags);
	if (!list_empty(&msgbuf->work_queue)) {
		work = list_first_entry(&msgbuf->work_queue,
					struct brcmf_msgbuf_work_item, queue);
		list_del(&work->queue);
	}
	spin_unlock_irqrestore(&msgbuf->flowring_work_lock, flags);

	return work;
}


static u32
brcmf_msgbuf_flowring_create_worker(struct brcmf_msgbuf *msgbuf,
				    struct brcmf_msgbuf_work_item *work)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_tx_flowring_create_req *create;
	struct brcmf_commonring *commonring;
	struct brcmf_if *ifp;
	void *ret_ptr;
	u32 flowid;
	void *dma_buf;
	u32 dma_sz;
	u64 address;
	int err;

	flowid = work->flowid;
	ifp = brcmf_get_ifp(drvr, work->ifidx);
	if (!ifp || !ifp->ndev || !netif_carrier_ok(ifp->ndev)) {
		brcmf_dbg(MSGBUF, "Drop flowring %d create on down interface %d\n",
			  flowid, work->ifidx);
		brcmf_msgbuf_flowring_delete(msgbuf, flowid);
		return BRCMF_FLOWRING_INVALID_ID;
	}

	dma_sz = BRCMF_H2D_TXFLOWRING_MAX_ITEM * BRCMF_H2D_TXFLOWRING_ITEMSIZE;
	dma_buf = dma_alloc_coherent(msgbuf->drvr->bus_if->dev, dma_sz,
				     &msgbuf->flowring_dma_handle[flowid],
				     GFP_KERNEL);
	if (!dma_buf) {
		bphy_err(drvr, "dma_alloc_coherent failed\n");
		brcmf_msgbuf_flowring_delete(msgbuf, flowid);
		return BRCMF_FLOWRING_INVALID_ID;
	}

	/* A new ring has nothing in flight, whatever the previous ring on
	 * this flowid left behind.
	 */
	atomic_set(&msgbuf->flowrings[flowid]->outstanding_tx, 0);
	brcmf_commonring_config(msgbuf->flowrings[flowid],
				BRCMF_H2D_TXFLOWRING_MAX_ITEM,
				BRCMF_H2D_TXFLOWRING_ITEMSIZE, dma_buf);

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return BRCMF_FLOWRING_INVALID_ID;
	}

	create = (struct msgbuf_tx_flowring_create_req *)ret_ptr;
	create->msg.msgtype = MSGBUF_TYPE_FLOW_RING_CREATE;
	create->msg.ifidx = work->ifidx;
	create->msg.request_id = 0;
	create->tid = brcmf_flowring_tid(msgbuf->flow, flowid);
	create->flow_ring_id = cpu_to_le16(flowid +
					   BRCMF_H2D_MSGRING_FLOWRING_IDSTART);
	memcpy(create->sa, work->sa, ETH_ALEN);
	memcpy(create->da, work->da, ETH_ALEN);
	address = (u64)msgbuf->flowring_dma_handle[flowid];
	create->flow_ring_addr.high_addr = cpu_to_le32(address >> 32);
	create->flow_ring_addr.low_addr = cpu_to_le32(address & 0xffffffff);
	create->max_items = cpu_to_le16(BRCMF_H2D_TXFLOWRING_MAX_ITEM);
	create->len_item = cpu_to_le16(BRCMF_H2D_TXFLOWRING_ITEMSIZE);

	brcmf_dbg(MSGBUF, "Send Flow Create Req flow ID %d for peer %pM prio %d ifindex %d\n",
		  flowid, work->da, create->tid, work->ifidx);

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);
	if (err) {
		bphy_err(drvr, "Failed to write commonring\n");
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return BRCMF_FLOWRING_INVALID_ID;
	}

	return flowid;
}


static void brcmf_msgbuf_flowring_worker(struct work_struct *work)
{
	struct brcmf_msgbuf *msgbuf;
	struct brcmf_msgbuf_work_item *create;

	msgbuf = container_of(work, struct brcmf_msgbuf, flowring_work);

	if (READ_ONCE(msgbuf->tx_suspended))
		return;

	while ((create = brcmf_msgbuf_dequeue_work(msgbuf))) {
		brcmf_msgbuf_flowring_create_worker(msgbuf, create);
		kfree(create);
	}
}


static u32 brcmf_msgbuf_flowring_create(struct brcmf_msgbuf *msgbuf, int ifidx,
					struct sk_buff *skb)
{
	struct brcmf_msgbuf_work_item *create;
	struct ethhdr *eh = (struct ethhdr *)(skb->data);
	u32 flowid;
	ulong flags;

	create = kzalloc_obj(*create, GFP_ATOMIC);
	if (create == NULL)
		return BRCMF_FLOWRING_INVALID_ID;

	flowid = brcmf_flowring_create(msgbuf->flow, eh->h_dest,
				       skb->priority, ifidx);
	if (flowid == BRCMF_FLOWRING_INVALID_ID) {
		kfree(create);
		return flowid;
	}

	create->flowid = flowid;
	create->ifidx = ifidx;
	memcpy(create->sa, eh->h_source, ETH_ALEN);
	memcpy(create->da, eh->h_dest, ETH_ALEN);

	spin_lock_irqsave(&msgbuf->flowring_work_lock, flags);
	list_add_tail(&create->queue, &msgbuf->work_queue);
	spin_unlock_irqrestore(&msgbuf->flowring_work_lock, flags);
	schedule_work(&msgbuf->flowring_work);

	return flowid;
}


/* Post one frame to its ring, whose commonring lock the caller holds.
 * 0: posted, the caller completes the write. -EAGAIN: not posted, the frame
 * is still the caller's. -EMSGSIZE: finalized here.
 */
static int brcmf_msgbuf_txflow_post(struct brcmf_msgbuf *msgbuf, u16 flowid,
				    struct brcmf_commonring *commonring,
				    struct sk_buff *skb)
{
	struct brcmf_flowring *flow = msgbuf->flow;
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct brcmf_msgbuf_hold_cb *rq = brcmf_msgbuf_rq(skb);
	struct brcmf_msgbuf_hold *hold = &msgbuf->holds[flowid];
	struct msgbuf_tx_msghdr *tx_msghdr;
	dma_addr_t physaddr;
	void *ret_ptr;
	u64 address;
	u32 pktid;
	u8 ifidx;
	int ret;

	skb_orphan(skb);
	if (hold->post_gen != flow->rings[flowid]->gen) {
		hold->seq = 0;
		WRITE_ONCE(hold->unicast, false);
		hold->post_gen = flow->rings[flowid]->gen;
	}
	if (!rq->tries)
		rq->seq = hold->seq++;
	rq->flowid = flowid;
	rq->gen = flow->rings[flowid]->gen;
	rq->ifidx = brcmf_flowring_ifidx_get(flow, flowid);
	rq->holdcnt = READ_ONCE(hold->count);
	ret = brcmf_msgbuf_alloc_tx_pktid(msgbuf->tx_pktids, &msgbuf->tx_pool,
					  skb, ETH_HLEN, &physaddr, &pktid);
	if (ret == -EMSGSIZE) {
		bphy_err(drvr, "Frame of %u bytes too long to send\n",
			 skb->len);
		ifidx = brcmf_flowring_ifidx_get(flow, flowid);
		brcmf_txfinalize(brcmf_get_ifp(drvr, ifidx), skb, false);
		return -EMSGSIZE;
	}
	if (ret) {
		bphy_err(drvr, "No PKTID available !!\n");
		return -EAGAIN;
	}
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		/* Not posted: the slot is still RESERVED, skb is ours. */
		brcmf_msgbuf_unclaim_tx_pktid(msgbuf->tx_pktids, pktid);
		return -EAGAIN;
	}

	tx_msghdr = (struct msgbuf_tx_msghdr *)ret_ptr;

	tx_msghdr->msg.msgtype = MSGBUF_TYPE_TX_POST;
	tx_msghdr->msg.request_id = cpu_to_le32(pktid + 1);
	tx_msghdr->msg.ifidx = brcmf_flowring_ifidx_get(flow, flowid);
	tx_msghdr->flags = BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_3;
	tx_msghdr->flags |= (skb->priority & 0x07) <<
			    BRCMF_MSGBUF_PKT_FLAGS_PRIO_SHIFT;
	tx_msghdr->seg_cnt = 1;
	memcpy(tx_msghdr->txhdr, skb->data, ETH_HLEN);
	tx_msghdr->data_len = cpu_to_le16(skb->len - ETH_HLEN);
	address = (u64)physaddr;
	tx_msghdr->data_buf_addr.high_addr = cpu_to_le32(address >> 32);
	tx_msghdr->data_buf_addr.low_addr =
		cpu_to_le32(address & 0xffffffff);
	tx_msghdr->metadata_buf_len = 0;
	tx_msghdr->metadata_buf_addr.high_addr = 0;
	tx_msghdr->metadata_buf_addr.low_addr = 0;
	if (rq->awdl && !is_multicast_ether_addr(skb->data))
		WRITE_ONCE(hold->unicast, true);
	atomic_inc(&commonring->outstanding_tx);
	/* skb is not touched after this: a completion may free it. */
	brcmf_msgbuf_post_tx_pktid(msgbuf->tx_pktids, pktid);
	return 0;
}


static void brcmf_msgbuf_txflow(struct brcmf_msgbuf *msgbuf, u16 flowid)
{
	struct brcmf_flowring *flow = msgbuf->flow;
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct brcmf_msgbuf_hold *hold = &msgbuf->holds[flowid];
	struct brcmf_commonring *commonring;
	struct sk_buff *skb;
	u32 count;
	u32 cap;
	int ret;

	commonring = msgbuf->flowrings[flowid];
	if (!brcmf_commonring_write_available(commonring))
		return;

	brcmf_commonring_lock(commonring);

	count = BRCMF_MSGBUF_TX_FLUSH_CNT2 - BRCMF_MSGBUF_TX_FLUSH_CNT1;
	while (brcmf_flowring_qlen(flow, flowid)) {
		/* Cleared only once the parked frames are back at the head: nothing passes them. */
		if (READ_ONCE(hold->held))
			break;
		cap = brcmf_msgbuf_hold_cap(hold);
		if (cap && atomic_read(&commonring->outstanding_tx) >= cap)
			break;
		skb = brcmf_flowring_dequeue(flow, flowid);
		if (skb == NULL) {
			bphy_err(drvr, "No SKB, but qlen %d\n",
				 brcmf_flowring_qlen(flow, flowid));
			break;
		}
		if (brcmf_msgbuf_hold_stale(msgbuf, skb)) {
			brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_DROPPED]++;
			brcmu_pkt_buf_free_skb(skb);
			continue;
		}
		ret = brcmf_msgbuf_txflow_post(msgbuf, flowid, commonring, skb);
		if (ret == -EMSGSIZE)
			continue;
		if (ret) {
			brcmf_flowring_reinsert(flow, flowid, skb);
			break;
		}
		count++;
		if (count >= BRCMF_MSGBUF_TX_FLUSH_CNT2) {
			brcmf_commonring_write_complete(commonring);
			count = 0;
		}
	}
	if (count)
		brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);
}


static void brcmf_msgbuf_txflow_worker(struct work_struct *worker)
{
	struct brcmf_msgbuf *msgbuf;
	u32 flowid;

	msgbuf = container_of(worker, struct brcmf_msgbuf, txflow_work);
	if (READ_ONCE(msgbuf->tx_suspended))
		return;

	for_each_set_bit(flowid, msgbuf->flow_map, msgbuf->max_flowrings) {
		clear_bit(flowid, msgbuf->flow_map);
		brcmf_msgbuf_txflow(msgbuf, flowid);
	}
}


static int brcmf_msgbuf_schedule_txdata(struct brcmf_msgbuf *msgbuf, u32 flowid,
					bool force)
{
	struct brcmf_commonring *commonring;

	set_bit(flowid, msgbuf->flow_map);
	commonring = msgbuf->flowrings[flowid];
	if ((force) || (atomic_read(&commonring->outstanding_tx) <
			BRCMF_MSGBUF_DELAY_TXWORKER_THRS))
		queue_work(msgbuf->txflow_wq, &msgbuf->txflow_work);

	return 0;
}


static void brcmf_msgbuf_hold_free(struct sk_buff_head *gone)
{
	struct sk_buff *skb;

	while ((skb = __skb_dequeue(gone)))
		brcmu_pkt_buf_free_skb(skb);
}


/* End a hold; under hold_lock. A drop stamped before this is a late one. */
static void brcmf_msgbuf_hold_end(struct brcmf_msgbuf_hold *hold)
{
	WRITE_ONCE(hold->held, false);
	hold->probing = false;
	hold->resuming = false;
	WRITE_ONCE(hold->count, hold->count + 1);
}


/* Serve one ring's hold: post its probe, put its frames back, or give them up.
 * Lock order: the ring's commonring lock, then hold_lock, never the reverse.
 */
static void brcmf_msgbuf_hold_work(struct brcmf_msgbuf *msgbuf, u16 flowid,
				   unsigned long now)
{
	struct brcmf_msgbuf_hold *hold = &msgbuf->holds[flowid];
	struct brcmf_commonring *commonring = msgbuf->flowrings[flowid];
	struct brcmf_flowring *flow = msgbuf->flow;
	static const u16 ms_edges[] = { 32, 64, 128, 256 };
	struct brcmf_flowring_ring *ring;
	struct sk_buff_head gone;
	struct sk_buff *probe = NULL;
	struct sk_buff *skb;
	unsigned long flags;
	unsigned int ms = 0, back = 0, i;
	unsigned int end = BRCMF_AWDL_HOLD_ABORTED;
	bool reopen = false;
	bool expire;
	bool live;
	unsigned int budget = READ_ONCE(brcmf_awdl_hold_ms);
	int ret;

	__skb_queue_head_init(&gone);

	/* brcmf_msgbuf_delete_flowring() closes the ring under this lock. */
	brcmf_commonring_lock(commonring);
	ring = flow->rings[flowid];
	spin_lock_irqsave(&msgbuf->hold_lock, flags);
	/* brcmf_msgbuf_open_if() moves the epoch on without purging: the head may be stale. */
	skb = skb_peek(&hold->parked);
	live = ring && ring->gen == hold->gen && ring->status == RING_OPEN &&
	       brcmf_msgbuf_hold_on() && !READ_ONCE(msgbuf->tx_suspended) &&
	       !msgbuf->hold_stopped &&
	       (!skb || brcmf_msgbuf_hold_live(msgbuf, skb));
	expire = hold->held && (!live || (!hold->resuming &&
					  time_after(now, hold->first +
						     msecs_to_jiffies(budget))));
	if (expire || (!hold->held && !live)) {
		msgbuf->hold_parked -= min(msgbuf->hold_parked,
					   skb_queue_len(&hold->parked));
		skb_queue_splice_init(&hold->parked, &gone);
		reopen = expire;
		if (live)
			end = BRCMF_AWDL_HOLD_EXPIRED;
	} else if (!hold->held || hold->resuming ||
		   (!hold->probing && skb_queue_empty(&hold->parked))) {
		/* Late drops, or a resume. Highest number first: the lowest ends at the head.
		 * All under hold_lock, so no drop can be parked behind the ones going back.
		 */
		while ((skb = __skb_dequeue_tail(&hold->parked))) {
			brcmf_flowring_reinsert(flow, flowid, skb);
			back++;
		}
		msgbuf->hold_parked -= min(msgbuf->hold_parked, back);
		reopen = hold->held;
		if (hold->resuming)
			end = BRCMF_AWDL_HOLD_RESUMED;
	} else if (!hold->probing && !time_before(now, hold->due)) {
		probe = __skb_dequeue(&hold->parked);
		msgbuf->hold_parked -= min(msgbuf->hold_parked, 1U);
		brcmf_msgbuf_rq(probe)->probe = 1;
		hold->probing = true;
	}
	if (reopen) {
		ms = jiffies_to_msecs(now - hold->first);
		/* With the frames back and the commonring lock held: txflow sees them first. */
		brcmf_msgbuf_hold_end(hold);
		hold->lapsed = end != BRCMF_AWDL_HOLD_RESUMED;
	}
	spin_unlock_irqrestore(&msgbuf->hold_lock, flags);

	brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_REINSERTED] += back;
	if (reopen) {
		brcmf_awdl_hold_stats[end]++;
		for (i = 0; i < ARRAY_SIZE(ms_edges) && ms > ms_edges[i]; i++)
			;
		brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_MS + i]++;
	}

	if (probe) {
		ret = brcmf_msgbuf_txflow_post(msgbuf, flowid, commonring,
					       probe);
		if (!ret) {
			brcmf_commonring_write_complete(commonring);
			brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_PROBES]++;
		} else {
			brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_PROBES_UNPOSTED]++;
			spin_lock_irqsave(&msgbuf->hold_lock, flags);
			/* A close in between has ended the hold: the frame goes with it. */
			if (ret == -EAGAIN && hold->held && hold->probing) {
				brcmf_msgbuf_rq(probe)->probe = 0;
				__skb_queue_head(&hold->parked, probe);
				msgbuf->hold_parked++;
				probe = NULL;
			}
			hold->probing = false;
			hold->due = now + BRCMF_MSGBUF_HOLD_PROBE_DELAY;
			spin_unlock_irqrestore(&msgbuf->hold_lock, flags);
			if (ret == -EAGAIN && probe)
				__skb_queue_tail(&gone, probe);
		}
	}
	brcmf_commonring_unlock(commonring);

	brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_DROPPED] +=
		skb_queue_len(&gone);
	brcmf_msgbuf_hold_free(&gone);
	if (reopen || back)
		brcmf_msgbuf_schedule_txdata(msgbuf, flowid, true);
}


/* A completion for a unicast frame of an AWDL ring while holds are on, or for
 * a frame a hold has had. True if the frame was kept: the caller has lost it.
 */
static bool brcmf_msgbuf_hold_txstatus(struct brcmf_msgbuf *msgbuf, u16 flowid,
				       struct sk_buff *skb, u16 status,
				       unsigned long now)
{
	struct brcmf_msgbuf_hold_cb *rq = brcmf_msgbuf_rq(skb);
	struct brcmf_msgbuf_hold *hold = &msgbuf->holds[flowid];
	struct sk_buff_head gone;
	struct sk_buff *pos;
	unsigned long flags;
	bool taken = false;
	bool mine;
	u32 len;

	__skb_queue_head_init(&gone);
	spin_lock_irqsave(&msgbuf->hold_lock, flags);
	/* A late completion from the flowid's previous ring says nothing about this one. */
	if ((s32)(rq->gen - hold->gen) < 0)
		goto out;
	if (rq->gen != hold->gen) {
		msgbuf->hold_parked -= min(msgbuf->hold_parked,
					   skb_queue_len(&hold->parked));
		brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_DROPPED] +=
			skb_queue_len(&hold->parked);
		skb_queue_splice_init(&hold->parked, &gone);
		/* The count stays: the new ring's frames already carry it. */
		WRITE_ONCE(hold->held, false);
		hold->probing = false;
		hold->resuming = false;
		hold->gen = rq->gen;
	}
	/* The probe is known by its flag, its ring and its hold, not by where it was queued. */
	mine = rq->probe && hold->held && hold->probing &&
	       rq->holdcnt == hold->count;
	rq->probe = 0;
	if (mine)
		hold->probing = false;
	if (!status) {
		if (mine) {
			/* The worker puts the frames back; the ring stays held until it has. */
			hold->resuming = true;
			mod_delayed_work(msgbuf->txflow_wq,
					 &msgbuf->hold_dwork, 0);
		}
		goto out;
	}
	if (mine) {
		brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_PROBES_DROPPED]++;
		hold->due = now + BRCMF_MSGBUF_HOLD_PROBE_DELAY;
	}
	if (status != BRCMF_MSGBUF_TXS_FW_DROPPED)
		goto out;
	if (!brcmf_msgbuf_hold_on() || msgbuf->hold_stopped ||
	    test_bit(rq->ifidx, msgbuf->hold_closed_ifs) ||
	    rq->epoch != msgbuf->hold_epoch[rq->ifidx] ||
	    rq->tries == U8_MAX ||
	    /* Posted before a hold that ran out: it gets no second budget. */
	    (rq->holdcnt != hold->count && hold->lapsed) ||
	    msgbuf->hold_parked >= BRCMF_MSGBUF_HOLD_MAX_PARKED ||
	    /* A lost ACK is covered by the next: a hold for it only delays them all. */
	    (!hold->held && skb->len < BRCMF_MSGBUF_HOLD_MIN_LEN)) {
		brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_REFUSED]++;
		goto out;
	}

	if (hold->held) {
		/* Nothing more: the hold's own timer serves it. */
	} else if (rq->holdcnt == hold->count) {
		WRITE_ONCE(hold->held, true);
		hold->first = now;
		hold->due = now + BRCMF_MSGBUF_HOLD_PROBE_DELAY;
		brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_STARTED]++;
	} else {
		/* Posted before the last resume: no proof against a ring that delivers. */
		brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_LATE]++;
		mod_delayed_work(msgbuf->txflow_wq, &msgbuf->hold_dwork, 0);
	}
	rq->tries++;
	rq->hold = 1;
	hold->ifidx = rq->ifidx;
	skb_queue_reverse_walk(&hold->parked, pos)
		if ((s32)(rq->seq - brcmf_msgbuf_rq(pos)->seq) > 0)
			break;
	__skb_queue_after(&hold->parked, pos, skb);
	msgbuf->hold_parked++;
	brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_PARKED]++;
	len = skb_queue_len(&hold->parked);
	if (len > brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_MAX_PARKED])
		brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_MAX_PARKED] = len;
	taken = true;
out:
	if (hold->held && !msgbuf->hold_stopped)
		queue_delayed_work(msgbuf->txflow_wq, &msgbuf->hold_dwork,
				   BRCMF_MSGBUF_HOLD_PROBE_DELAY);
	spin_unlock_irqrestore(&msgbuf->hold_lock, flags);

	brcmf_msgbuf_hold_free(&gone);
	return taken;
}


static void brcmf_msgbuf_hold_worker(struct work_struct *work)
{
	struct brcmf_msgbuf *msgbuf = container_of(to_delayed_work(work),
						   struct brcmf_msgbuf,
						   hold_dwork);
	unsigned long now = jiffies;
	unsigned long flags;
	bool held = false;
	u16 flowid;

	for (flowid = 0; flowid < msgbuf->max_flowrings; flowid++) {
		struct brcmf_msgbuf_hold *hold = &msgbuf->holds[flowid];

		if (!READ_ONCE(hold->held) &&
		    skb_queue_empty_lockless(&hold->parked))
			continue;
		brcmf_msgbuf_hold_work(msgbuf, flowid, now);
		held |= READ_ONCE(hold->held);
	}
	if (!held)
		return;
	spin_lock_irqsave(&msgbuf->hold_lock, flags);
	if (!msgbuf->hold_stopped)
		queue_delayed_work(msgbuf->txflow_wq, &msgbuf->hold_dwork,
				   BRCMF_MSGBUF_HOLD_PROBE_DELAY);
	spin_unlock_irqrestore(&msgbuf->hold_lock, flags);
}


/* True if a hold kept the frame: the caller has lost it. */
static bool brcmf_msgbuf_awdl_txstatus(struct brcmf_msgbuf *msgbuf, u16 flowid,
				       struct sk_buff *skb, u16 status)
{
	struct brcmf_msgbuf_hold_cb *rq = brcmf_msgbuf_rq(skb);

	if (!rq->awdl || skb->len < ETH_HLEN ||
	    is_multicast_ether_addr(skb->data))
		return false;
	brcmf_awdl_txs_stats[min_t(u16, status, BRCMF_AWDL_TXS_NSTATS - 1)]++;
	if (rq->flowid != flowid ||
	    !(brcmf_msgbuf_hold_on() || rq->hold || rq->probe))
		return false;
	return brcmf_msgbuf_hold_txstatus(msgbuf, flowid, skb, status, jiffies);
}


/* Close holds for one interface, or for all if ifidx is negative. */
static void brcmf_msgbuf_hold_close(struct brcmf_msgbuf *msgbuf, int ifidx)
{
	struct sk_buff_head gone;
	unsigned long flags;
	u16 flowid;
	int i;

	__skb_queue_head_init(&gone);
	spin_lock_irqsave(&msgbuf->hold_lock, flags);
	if (ifidx < 0)
		msgbuf->hold_stopped = true;
	else
		__set_bit(ifidx, msgbuf->hold_closed_ifs);
	/* Frames the host queued before now are never put back, wherever they are. */
	for (i = 0; i < BRCMF_MAX_IFS; i++) {
		if (ifidx >= 0 && i != ifidx)
			continue;
		WRITE_ONCE(msgbuf->hold_epoch[i], msgbuf->hold_epoch[i] + 1);
	}
	for (flowid = 0; flowid < msgbuf->max_flowrings; flowid++) {
		struct brcmf_msgbuf_hold *hold = &msgbuf->holds[flowid];

		if (ifidx >= 0 && hold->ifidx != ifidx)
			continue;
		skb_queue_splice_init(&hold->parked, &gone);
		if (!hold->held)
			continue;
		brcmf_msgbuf_hold_end(hold);
		/* The flow worker cleared it at the hold: the frames queued behind wait for it. */
		set_bit(flowid, msgbuf->flow_map);
	}
	msgbuf->hold_parked -= min(msgbuf->hold_parked, skb_queue_len(&gone));
	brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_DROPPED] +=
		skb_queue_len(&gone);
	spin_unlock_irqrestore(&msgbuf->hold_lock, flags);

	brcmf_msgbuf_hold_free(&gone);
}


/* A ring being deleted gives up its hold; what its frames complete as later is refused. */
static void brcmf_msgbuf_hold_purge(struct brcmf_msgbuf *msgbuf, u16 flowid,
				    u32 gen)
{
	struct brcmf_msgbuf_hold *hold = &msgbuf->holds[flowid];
	struct sk_buff_head gone;
	unsigned long flags;

	__skb_queue_head_init(&gone);
	spin_lock_irqsave(&msgbuf->hold_lock, flags);
	msgbuf->hold_parked -= min(msgbuf->hold_parked,
				   skb_queue_len(&hold->parked));
	skb_queue_splice_init(&hold->parked, &gone);
	if (hold->held)
		brcmf_msgbuf_hold_end(hold);
	/* Past this ring: a drop still to come from it must not start a hold for the next. */
	if ((s32)(gen - hold->gen) >= 0)
		hold->gen = gen + 1;
	WRITE_ONCE(hold->unicast, false);
	brcmf_awdl_hold_stats[BRCMF_AWDL_HOLD_DROPPED] +=
		skb_queue_len(&gone);
	spin_unlock_irqrestore(&msgbuf->hold_lock, flags);
	brcmf_msgbuf_hold_free(&gone);
}


/* The caller cancels txflow_work after this, not before: the worker feeds it. */
static void brcmf_msgbuf_hold_stop(struct brcmf_msgbuf *msgbuf)
{
	brcmf_msgbuf_hold_close(msgbuf, -1);
	cancel_delayed_work_sync(&msgbuf->hold_dwork);
}


/* An interface is added, or brought up. */
static void brcmf_msgbuf_open_if(struct brcmf_if *ifp)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)ifp->drvr->proto->pd;
	unsigned long flags;

	spin_lock_irqsave(&msgbuf->hold_lock, flags);
	__clear_bit(ifp->ifidx, msgbuf->hold_closed_ifs);
	/* A frame queued after the close on the old interface carries its epoch. */
	WRITE_ONCE(msgbuf->hold_epoch[ifp->ifidx],
		   msgbuf->hold_epoch[ifp->ifidx] + 1);
	spin_unlock_irqrestore(&msgbuf->hold_lock, flags);
}


/* An interface is deleted, or brought down. */
static void brcmf_msgbuf_close_if(struct brcmf_if *ifp)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)ifp->drvr->proto->pd;

	brcmf_msgbuf_hold_close(msgbuf, ifp->ifidx);
	queue_work(msgbuf->txflow_wq, &msgbuf->txflow_work);
	/* Wait out a post that chose its frame before the close: every post runs on this queue. */
	flush_workqueue(msgbuf->txflow_wq);
}


static int brcmf_msgbuf_tx_queue_data(struct brcmf_pub *drvr, int ifidx,
				      struct sk_buff *skb)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_flowring *flow = msgbuf->flow;
	struct ethhdr *eh = (struct ethhdr *)(skb->data);
	struct brcmf_if *ifp = brcmf_get_ifp(drvr, ifidx);
	u32 flowid;
	u32 queue_count;
	bool force;

	brcmf_msgbuf_rq(skb)->tries = 0;
	brcmf_msgbuf_rq(skb)->hold = 0;
	brcmf_msgbuf_rq(skb)->probe = 0;
	brcmf_msgbuf_rq(skb)->awdl = ifp && ifp->is_awdl;
	brcmf_msgbuf_rq(skb)->ifidx = ifidx;
	brcmf_msgbuf_rq(skb)->epoch = READ_ONCE(msgbuf->hold_epoch[ifidx]);
	flowid = brcmf_flowring_lookup(flow, eh->h_dest, skb->priority, ifidx);
	if (flowid == BRCMF_FLOWRING_INVALID_ID) {
		flowid = brcmf_msgbuf_flowring_create(msgbuf, ifidx, skb);
		if (flowid == BRCMF_FLOWRING_INVALID_ID) {
			return -ENOMEM;
		} else {
			brcmf_flowring_enqueue(flow, flowid, skb);
			return 0;
		}
	}
	queue_count = brcmf_flowring_enqueue(flow, flowid, skb);
	force = ((queue_count % BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS) == 0);
	brcmf_msgbuf_schedule_txdata(msgbuf, flowid, force);

	return 0;
}


static void
brcmf_msgbuf_configure_addr_mode(struct brcmf_pub *drvr, int ifidx,
				 enum proto_addr_mode addr_mode)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;

	brcmf_flowring_configure_addr_mode(msgbuf->flow, ifidx, addr_mode);
}


static void
brcmf_msgbuf_delete_peer(struct brcmf_pub *drvr, int ifidx, u8 peer[ETH_ALEN])
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;

	brcmf_flowring_delete_peer(msgbuf->flow, ifidx, peer);
}


static void
brcmf_msgbuf_add_tdls_peer(struct brcmf_pub *drvr, int ifidx, u8 peer[ETH_ALEN])
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;

	brcmf_flowring_add_tdls_peer(msgbuf->flow, ifidx, peer);
}


static void
brcmf_msgbuf_process_ioctl_complete(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct msgbuf_ioctl_resp_hdr *ioctl_resp;
	struct sk_buff *skb;

	ioctl_resp = (struct msgbuf_ioctl_resp_hdr *)buf;

	msgbuf->ioctl_resp_status =
			(s16)le16_to_cpu(ioctl_resp->compl_hdr.status);
	msgbuf->ioctl_resp_ret_len = le16_to_cpu(ioctl_resp->resp_len);
	/* Take the buffer back now: a waiter that timed out never will. */
	skb = brcmf_msgbuf_get_rx_pktid(msgbuf->rx_pktids,
					le32_to_cpu(ioctl_resp->msg.request_id),
					0, msgbuf->ioctl_resp_ret_len);
	brcmu_pkt_buf_free_skb(xchg(&msgbuf->ioctl_resp, skb));

	brcmf_msgbuf_ioctl_resp_wake(msgbuf);

	if (msgbuf->cur_ioctlrespbuf)
		msgbuf->cur_ioctlrespbuf--;
	brcmf_msgbuf_rxbuf_ioctlresp_post(msgbuf);
}


/* Firmware-reported completion status of AWDL data frames. brcmfmac never
 * looks at tx_status; it is the WLFC_CTL_PKTFLAG_* fate of the frame
 * (0 acked, 4 sent-no-ack i.e. multicast on air, 7 dropped by the firmware).
 * Observed: awdl0 multicast completes ~1:3 sent:dropped, template or not.
 * Logged for every frame queued on a non-primary flowring. 2000/s so a
 * 200-frame burst at 1000/s is logged in full and in order -- the sequence
 * of fates is the measurement.
 */
static DEFINE_RATELIMIT_STATE(brcmf_awdl_txs_rs, HZ, 2000);

static void
brcmf_msgbuf_process_txstatus(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct brcmf_commonring *commonring;
	struct msgbuf_tx_status *tx_status;
	struct brcmf_if *ifp;
	u32 idx;
	struct sk_buff *skb;
	u16 flow_ring_id;
	u16 flowid;
	u8 ring_ifidx;

	tx_status = (struct msgbuf_tx_status *)buf;
	idx = le32_to_cpu(tx_status->msg.request_id) - 1;
	flow_ring_id = le16_to_cpu(tx_status->compl_hdr.flow_ring_id);
	skb = brcmf_msgbuf_get_pktid(msgbuf->tx_pktids, idx);
	if (!skb)
		return;

	if (!brcmf_msgbuf_get_flowid(msgbuf, flow_ring_id, &flowid)) {
		brcmf_txfinalize(brcmf_get_ifp(msgbuf->drvr, tx_status->msg.ifidx),
				 skb, false);
		return;
	}

	set_bit(flowid, msgbuf->txstatus_done_map);
	commonring = msgbuf->flowrings[flowid];
	/* brcmf_msgbuf_delete_flowring() zeroes the count when it stops
	 * waiting, and the firmware completes those frames later, when it
	 * flushes the ring. Don't let them take the count below zero: a
	 * negative count outlives the ring, and the next delete on this
	 * flowid then waits out its full timeout.
	 */
	atomic_dec_if_positive(&commonring->outstanding_tx);

	ifp = brcmf_get_ifp(msgbuf->drvr, tx_status->msg.ifidx);
	/* Key on the flowring's ifidx, which the host assigned when it queued
	 * the frame, not on what the firmware echoes: repeated runs
	 * logged nothing for 1227 awdl0 frames each, and a completion
	 * echoed under ifidx 0 would have been invisible to both filters.
	 *
	 * The ring may already be gone: brcmf_msgbuf_delete_flowring() gives up
	 * on outstanding frames after ~75 ms and the firmware completes them
	 * (0x0006 EXPIRED) after the ring was freed -- awdl0's VO multicast
	 * never completes while the ring is open (observed as a NULL deref
	 * here on `awdl-if destroy`). The skb and its pktid are unaffected.
	 * Only the trace looks the ring up, under the ring's lock, so that a
	 * ring removed from another context is not read while it is freed.
	 */
	if (READ_ONCE(brcmf_awdl_trace)) {
		ring_ifidx = brcmf_msgbuf_flowring_ifidx(msgbuf, flowid);
		if (ring_ifidx && __ratelimit(&brcmf_awdl_txs_rs))
			pr_info("brcmfmac: awdl txstatus ring_ifidx=%u msg_ifidx=%u awdl=%d flow=%u status=%d tx_status=0x%04x meta=%u dst=%pM\n",
				ring_ifidx, tx_status->msg.ifidx,
				ifp ? ifp->is_awdl : -1, flowid,
				(int)(s16)le16_to_cpu(tx_status->compl_hdr.status),
				le16_to_cpu(tx_status->tx_status),
				le16_to_cpu(tx_status->metadata_len),
				skb->len >= ETH_ALEN ? skb->data : (u8 *)"\0\0\0\0\0\0");
	}

	if (brcmf_msgbuf_awdl_txstatus(msgbuf, flowid, skb,
				       le16_to_cpu(tx_status->tx_status)))
		return;

	brcmf_txfinalize(ifp, skb, true);
}


static u32 brcmf_msgbuf_rxbuf_data_post(struct brcmf_msgbuf *msgbuf, u32 count)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct brcmf_commonring *commonring;
	void *ret_ptr;
	u16 alloced;
	u32 pktlen;
	dma_addr_t physaddr;
	struct msgbuf_rx_bufpost *rx_bufpost;
	u64 address;
	u32 pktid;
	u32 i;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_RXPOST_SUBMIT];
	ret_ptr = brcmf_commonring_reserve_for_write_multiple(commonring,
							      count,
							      &alloced);
	if (!ret_ptr) {
		brcmf_dbg(MSGBUF, "Failed to reserve space in commonring\n");
		return 0;
	}

	for (i = 0; i < alloced; i++) {
		rx_bufpost = (struct msgbuf_rx_bufpost *)ret_ptr;
		memset(rx_bufpost, 0, sizeof(*rx_bufpost));

		if (brcmf_msgbuf_alloc_rx_pktid(msgbuf->rx_pktids,
						&msgbuf->rx_data_pool,
						msgbuf->rx_metadata_offset,
						&physaddr, &pktid)) {
			bphy_err(drvr, "No PKTID available !!\n");
			brcmf_commonring_write_cancel(commonring, alloced - i);
			break;
		}

		pktlen = BRCMF_MSGBUF_MAX_PKT_SIZE;
		if (msgbuf->rx_metadata_offset) {
			address = (u64)physaddr;
			rx_bufpost->metadata_buf_len =
				cpu_to_le16(msgbuf->rx_metadata_offset);
			rx_bufpost->metadata_buf_addr.high_addr =
				cpu_to_le32(address >> 32);
			rx_bufpost->metadata_buf_addr.low_addr =
				cpu_to_le32(address & 0xffffffff);

			pktlen -= msgbuf->rx_metadata_offset;
			physaddr += msgbuf->rx_metadata_offset;
		}
		rx_bufpost->msg.msgtype = MSGBUF_TYPE_RXBUF_POST;
		rx_bufpost->msg.request_id = cpu_to_le32(pktid);

		address = (u64)physaddr;
		rx_bufpost->data_buf_len = cpu_to_le16((u16)pktlen);
		rx_bufpost->data_buf_addr.high_addr =
			cpu_to_le32(address >> 32);
		rx_bufpost->data_buf_addr.low_addr =
			cpu_to_le32(address & 0xffffffff);

		ret_ptr += brcmf_commonring_len_item(commonring);
	}

	if (i)
		brcmf_commonring_write_complete(commonring);

	return i;
}


static void
brcmf_msgbuf_rxbuf_data_fill(struct brcmf_msgbuf *msgbuf)
{
	u32 fillbufs;
	u32 retcount;

	fillbufs = msgbuf->max_rxbufpost - msgbuf->rxbufpost;

	while (fillbufs) {
		retcount = brcmf_msgbuf_rxbuf_data_post(msgbuf, fillbufs);
		if (!retcount)
			break;
		msgbuf->rxbufpost += retcount;
		fillbufs -= retcount;
	}
}


static void
brcmf_msgbuf_update_rxbufpost_count(struct brcmf_msgbuf *msgbuf, u16 rxcnt)
{
	msgbuf->rxbufpost -= rxcnt;
	if (msgbuf->rxbufpost <= (msgbuf->max_rxbufpost -
				  BRCMF_MSGBUF_RXBUFPOST_THRESHOLD))
		brcmf_msgbuf_rxbuf_data_fill(msgbuf);
}


static u32
brcmf_msgbuf_rxbuf_ctrl_post(struct brcmf_msgbuf *msgbuf, bool event_buf,
			     u32 count)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct brcmf_commonring *commonring;
	void *ret_ptr;
	u16 alloced;
	u32 pktlen;
	dma_addr_t physaddr;
	struct msgbuf_rx_ioctl_resp_or_event *rx_bufpost;
	u64 address;
	u32 pktid;
	u32 i;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write_multiple(commonring,
							      count,
							      &alloced);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		return 0;
	}

	for (i = 0; i < alloced; i++) {
		rx_bufpost = (struct msgbuf_rx_ioctl_resp_or_event *)ret_ptr;
		memset(rx_bufpost, 0, sizeof(*rx_bufpost));

		if (brcmf_msgbuf_alloc_rx_pktid(msgbuf->rx_pktids,
						&msgbuf->rx_ctl_pool, 0,
						&physaddr, &pktid)) {
			bphy_err(drvr, "No PKTID available !!\n");
			brcmf_commonring_write_cancel(commonring, alloced - i);
			break;
		}
		pktlen = BRCMF_MSGBUF_MAX_CTL_PKT_SIZE;
		if (event_buf)
			rx_bufpost->msg.msgtype = MSGBUF_TYPE_EVENT_BUF_POST;
		else
			rx_bufpost->msg.msgtype =
				MSGBUF_TYPE_IOCTLRESP_BUF_POST;
		rx_bufpost->msg.request_id = cpu_to_le32(pktid);

		address = (u64)physaddr;
		rx_bufpost->host_buf_len = cpu_to_le16((u16)pktlen);
		rx_bufpost->host_buf_addr.high_addr =
			cpu_to_le32(address >> 32);
		rx_bufpost->host_buf_addr.low_addr =
			cpu_to_le32(address & 0xffffffff);

		ret_ptr += brcmf_commonring_len_item(commonring);
	}

	if (i)
		brcmf_commonring_write_complete(commonring);

	brcmf_commonring_unlock(commonring);

	return i;
}


static void brcmf_msgbuf_rxbuf_ioctlresp_post(struct brcmf_msgbuf *msgbuf)
{
	u32 count;

	count = msgbuf->max_ioctlrespbuf - msgbuf->cur_ioctlrespbuf;
	count = brcmf_msgbuf_rxbuf_ctrl_post(msgbuf, false, count);
	msgbuf->cur_ioctlrespbuf += count;
}


static void brcmf_msgbuf_rxbuf_event_post(struct brcmf_msgbuf *msgbuf)
{
	u32 count;

	count = msgbuf->max_eventbuf - msgbuf->cur_eventbuf;
	count = brcmf_msgbuf_rxbuf_ctrl_post(msgbuf, true, count);
	msgbuf->cur_eventbuf += count;
}


/*
 * A received frame is at least ETH_HLEN long: eth_type_trans() pulls that
 * header, and a monitor frame holds a 10-byte 802.11 header and the 4 bytes
 * brcmf_netif_mon_rx() trims. Drop and count a shorter one, and one the
 * firmware says is longer than the buffer it came in, which the copy cut.
 */
static bool brcmf_msgbuf_rx_len_ok(struct brcmf_if *ifp, struct sk_buff *skb,
				   u16 len)
{
	if (skb->len >= ETH_HLEN && skb->len == len)
		return true;

	ifp->ndev->stats.rx_errors++;
	ifp->ndev->stats.rx_length_errors++;
	if (net_ratelimit())
		netdev_warn(ifp->ndev, "dropped a received frame of %u bytes\n",
			    len);
	brcmu_pkt_buf_free_skb(skb);
	return false;
}


static void brcmf_msgbuf_process_event(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_rx_event *event;
	u32 idx;
	u16 buflen;
	struct sk_buff *skb;
	struct brcmf_if *ifp;

	event = (struct msgbuf_rx_event *)buf;
	idx = le32_to_cpu(event->msg.request_id);
	buflen = le16_to_cpu(event->event_data_len);

	skb = brcmf_msgbuf_get_rx_pktid(msgbuf->rx_pktids, idx,
					msgbuf->rx_dataoffset, buflen);

	if (msgbuf->cur_eventbuf)
		msgbuf->cur_eventbuf--;
	brcmf_msgbuf_rxbuf_event_post(msgbuf);

	if (!skb)
		return;

	ifp = brcmf_get_ifp(msgbuf->drvr, event->msg.ifidx);
	if (!ifp || !ifp->ndev) {
		bphy_err(drvr, "Received pkt for invalid ifidx %d\n",
			 event->msg.ifidx);
		goto exit;
	}
	if (!brcmf_msgbuf_rx_len_ok(ifp, skb, buflen))
		return;

	skb->protocol = eth_type_trans(skb, ifp->ndev);

	brcmf_fweh_process_skb(ifp->drvr, skb, 0, GFP_KERNEL);

exit:
	brcmu_pkt_buf_free_skb(skb);
}


static void
brcmf_msgbuf_process_rx_complete(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_rx_complete *rx_complete;
	struct sk_buff *skb;
	u16 data_offset;
	u16 buflen;
	u16 flags;
	u32 idx;
	struct brcmf_if *ifp;

	rx_complete = (struct msgbuf_rx_complete *)buf;
	data_offset = le16_to_cpu(rx_complete->data_offset);
	buflen = le16_to_cpu(rx_complete->data_len);
	idx = le32_to_cpu(rx_complete->msg.request_id);
	flags = le16_to_cpu(rx_complete->flags);

	skb = brcmf_msgbuf_get_rx_pktid(msgbuf->rx_pktids, idx,
					data_offset ?: msgbuf->rx_dataoffset,
					buflen);
	/* After the copy, so that the refill can post this buffer again. */
	brcmf_msgbuf_update_rxbufpost_count(msgbuf, 1);
	if (!skb)
		return;

	if ((flags & BRCMF_MSGBUF_PKT_FLAGS_FRAME_MASK) ==
	    BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_11) {
		ifp = msgbuf->drvr->mon_if;

		if (!ifp) {
			bphy_err(drvr, "Received unexpected monitor pkt\n");
			brcmu_pkt_buf_free_skb(skb);
			return;
		}
		if (!brcmf_msgbuf_rx_len_ok(ifp, skb, buflen))
			return;

		brcmf_netif_mon_rx(ifp, skb);
		return;
	}

	ifp = brcmf_get_ifp(msgbuf->drvr, rx_complete->msg.ifidx);
	if (!ifp || !ifp->ndev) {
		bphy_err(drvr, "Received pkt for invalid ifidx %d\n",
			 rx_complete->msg.ifidx);
		brcmu_pkt_buf_free_skb(skb);
		return;
	}
	if (!brcmf_msgbuf_rx_len_ok(ifp, skb, buflen))
		return;

	skb->protocol = brcmf_rx_eth_type_trans(ifp, skb);
	brcmf_netif_rx(ifp, skb);
}

static void brcmf_msgbuf_process_gen_status(struct brcmf_msgbuf *msgbuf,
					    void *buf)
{
	struct msgbuf_gen_status *gen_status = buf;
	struct brcmf_pub *drvr = msgbuf->drvr;
	int err;

	err = le16_to_cpu(gen_status->compl_hdr.status);
	if (err)
		bphy_err(drvr, "Firmware reported general error: %d\n", err);
}

static void brcmf_msgbuf_process_ring_status(struct brcmf_msgbuf *msgbuf,
					     void *buf)
{
	struct msgbuf_ring_status *ring_status = buf;
	struct brcmf_pub *drvr = msgbuf->drvr;
	int err;

	err = le16_to_cpu(ring_status->compl_hdr.status);
	if (err) {
		int ring = le16_to_cpu(ring_status->compl_hdr.flow_ring_id);

		bphy_err(drvr, "Firmware reported ring %d error: %d\n", ring,
			 err);
	}
}

static void
brcmf_msgbuf_process_flow_ring_create_response(struct brcmf_msgbuf *msgbuf,
					       void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_flowring_create_resp *flowring_create_resp;
	u16 status;
	u16 flowid;
	u16 flow_ring_id;

	flowring_create_resp = (struct msgbuf_flowring_create_resp *)buf;

	flow_ring_id = le16_to_cpu(flowring_create_resp->compl_hdr.flow_ring_id);
	status =  le16_to_cpu(flowring_create_resp->compl_hdr.status);

	if (!brcmf_msgbuf_get_flowid(msgbuf, flow_ring_id, &flowid))
		return;

	if (status) {
		bphy_err(drvr, "Flowring creation failed, code %d\n", status);
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return;
	}
	brcmf_dbg(MSGBUF, "Flowring %d Create response status %d\n", flowid,
		  status);

	brcmf_flowring_open(msgbuf->flow, flowid);

	brcmf_msgbuf_schedule_txdata(msgbuf, flowid, true);
}


static void
brcmf_msgbuf_process_flow_ring_delete_response(struct brcmf_msgbuf *msgbuf,
					       void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_flowring_delete_resp *flowring_delete_resp;
	u16 status;
	u16 flowid;
	u16 flow_ring_id;

	flowring_delete_resp = (struct msgbuf_flowring_delete_resp *)buf;

	flow_ring_id = le16_to_cpu(flowring_delete_resp->compl_hdr.flow_ring_id);
	status =  le16_to_cpu(flowring_delete_resp->compl_hdr.status);

	if (!brcmf_msgbuf_get_flowid(msgbuf, flow_ring_id, &flowid))
		return;

	if (status) {
		bphy_err(drvr, "Flowring deletion failed, code %d\n", status);
		brcmf_msgbuf_flowring_delete(msgbuf, flowid);
		return;
	}
	brcmf_dbg(MSGBUF, "Flowring %d Delete response status %d\n", flowid,
		  status);

	brcmf_msgbuf_remove_flowring(msgbuf, flowid);
}


static void brcmf_msgbuf_process_d2h_mailbox_data(struct brcmf_msgbuf *msgbuf,
						  void *buf)
{
	struct msgbuf_d2h_mailbox_data *d2h_mb_data = buf;
	struct brcmf_pub *drvr = msgbuf->drvr;

	brcmf_bus_d2h_mb_rx(drvr->bus_if, le32_to_cpu(d2h_mb_data->data));
}


static void brcmf_msgbuf_process_msgtype(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_common_hdr *msg;

	msg = (struct msgbuf_common_hdr *)buf;
	switch (msg->msgtype) {
	case MSGBUF_TYPE_GEN_STATUS:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_GEN_STATUS\n");
		brcmf_msgbuf_process_gen_status(msgbuf, buf);
		break;
	case MSGBUF_TYPE_RING_STATUS:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_RING_STATUS\n");
		brcmf_msgbuf_process_ring_status(msgbuf, buf);
		break;
	case MSGBUF_TYPE_FLOW_RING_CREATE_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_FLOW_RING_CREATE_CMPLT\n");
		brcmf_msgbuf_process_flow_ring_create_response(msgbuf, buf);
		break;
	case MSGBUF_TYPE_FLOW_RING_DELETE_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_FLOW_RING_DELETE_CMPLT\n");
		brcmf_msgbuf_process_flow_ring_delete_response(msgbuf, buf);
		break;
	case MSGBUF_TYPE_IOCTLPTR_REQ_ACK:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_IOCTLPTR_REQ_ACK\n");
		break;
	case MSGBUF_TYPE_IOCTL_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_IOCTL_CMPLT\n");
		brcmf_msgbuf_process_ioctl_complete(msgbuf, buf);
		break;
	case MSGBUF_TYPE_WL_EVENT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_WL_EVENT\n");
		brcmf_msgbuf_process_event(msgbuf, buf);
		break;
	case MSGBUF_TYPE_TX_STATUS:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_TX_STATUS\n");
		brcmf_msgbuf_process_txstatus(msgbuf, buf);
		break;
	case MSGBUF_TYPE_RX_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_RX_CMPLT\n");
		brcmf_msgbuf_process_rx_complete(msgbuf, buf);
		break;
	case MSGBUF_TYPE_D2H_MAILBOX_DATA:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_D2H_MAILBOX_DATA\n");
		brcmf_msgbuf_process_d2h_mailbox_data(msgbuf, buf);
		break;
	default:
		bphy_err(drvr, "Unsupported msgtype %d\n", msg->msgtype);
		break;
	}
}


static void brcmf_msgbuf_process_rx(struct brcmf_msgbuf *msgbuf,
				    struct brcmf_commonring *commonring)
{
	void *buf;
	u16 count;
	u16 processed;

again:
	buf = brcmf_commonring_get_read_ptr(commonring, &count);
	if (buf == NULL)
		return;

	processed = 0;
	while (count) {
		brcmf_msgbuf_process_msgtype(msgbuf,
					     buf + msgbuf->rx_dataoffset);
		buf += brcmf_commonring_len_item(commonring);
		processed++;
		if (processed == BRCMF_MSGBUF_UPDATE_RX_PTR_THRS) {
			brcmf_commonring_read_complete(commonring, processed);
			processed = 0;
		}
		count--;
	}
	if (processed)
		brcmf_commonring_read_complete(commonring, processed);

	if (commonring->r_ptr == 0)
		goto again;
}


int brcmf_proto_msgbuf_rx_trigger(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pub *drvr = bus_if->drvr;
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	void *buf;
	u32 flowid;
	u32 cap;
	int qlen;

	buf = msgbuf->commonrings[BRCMF_D2H_MSGRING_RX_COMPLETE];
	brcmf_msgbuf_process_rx(msgbuf, buf);
	buf = msgbuf->commonrings[BRCMF_D2H_MSGRING_TX_COMPLETE];
	brcmf_msgbuf_process_rx(msgbuf, buf);
	buf = msgbuf->commonrings[BRCMF_D2H_MSGRING_CONTROL_COMPLETE];
	brcmf_msgbuf_process_rx(msgbuf, buf);

	for_each_set_bit(flowid, msgbuf->txstatus_done_map,
			 msgbuf->max_flowrings) {
		clear_bit(flowid, msgbuf->txstatus_done_map);
		commonring = msgbuf->flowrings[flowid];
		qlen = brcmf_flowring_qlen(msgbuf->flow, flowid);
		cap = brcmf_msgbuf_hold_cap(&msgbuf->holds[flowid]);
		/* The stock rule alone lets a capped ring drain to 31 before it posts again. */
		if ((qlen > BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS) ||
		    ((qlen) && (atomic_read(&commonring->outstanding_tx) <
				BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS)) ||
		    (cap && qlen && atomic_read(&commonring->outstanding_tx) <
				    cap - min_t(u32, 16, cap / 4)))
			brcmf_msgbuf_schedule_txdata(msgbuf, flowid, true);
	}

	return 0;
}


void brcmf_msgbuf_delete_flowring(struct brcmf_pub *drvr, u16 flowid)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct msgbuf_tx_flowring_delete_req *delete;
	struct brcmf_commonring *commonring;
	struct brcmf_commonring *commonring_del = msgbuf->flowrings[flowid];
	struct brcmf_flowring *flow = msgbuf->flow;
	void *ret_ptr;
	u32 gen;
	u8 ifidx;
	int err;
	int retry = BRCMF_MAX_TXSTATUS_WAIT_RETRIES;

	/* make sure it is not in txflow */
	brcmf_commonring_lock(commonring_del);
	flow->rings[flowid]->status = RING_CLOSING;
	gen = flow->rings[flowid]->gen;
	brcmf_commonring_unlock(commonring_del);
	brcmf_msgbuf_hold_purge(msgbuf, flowid, gen);

	/* wait for commonring txflow finished */
	while (retry && atomic_read(&commonring_del->outstanding_tx)) {
		usleep_range(5000, 10000);
		retry--;
	}
	if (!retry) {
		/* Expected when the peer is gone (disconnect, suspend): the
		 * firmware completes these frames only when it flushes the
		 * ring for the delete request below.
		 */
		brcmf_dbg(MSGBUF, "flowring %u: %d tx outstanding, deleting it anyway\n",
			  flowid, atomic_read(&commonring_del->outstanding_tx));
		atomic_set(&commonring_del->outstanding_tx, 0);
	}

	/* no need to submit if firmware can not be reached */
	if (drvr->bus_if->state != BRCMF_BUS_UP) {
		brcmf_dbg(MSGBUF, "bus down, flowring will be removed\n");
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return;
	}

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "FW unaware, flowring will be removed !!\n");
		brcmf_commonring_unlock(commonring);
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return;
	}

	delete = (struct msgbuf_tx_flowring_delete_req *)ret_ptr;

	ifidx = brcmf_flowring_ifidx_get(msgbuf->flow, flowid);

	delete->msg.msgtype = MSGBUF_TYPE_FLOW_RING_DELETE;
	delete->msg.ifidx = ifidx;
	delete->msg.request_id = 0;

	delete->flow_ring_id = cpu_to_le16(flowid +
					   BRCMF_H2D_MSGRING_FLOWRING_IDSTART);
	delete->reason = 0;

	brcmf_dbg(MSGBUF, "Send Flow Delete Req flow ID %d, ifindex %d\n",
		  flowid, ifidx);

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);
	if (err) {
		bphy_err(drvr, "Failed to submit RING_DELETE, flowring will be removed\n");
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
	}
}


int brcmf_msgbuf_h2d_mb_write(struct brcmf_pub *drvr, u32 data)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	struct msgbuf_h2d_mailbox_data *request;
	void *ret_ptr;
	int err;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		return -ENOMEM;
	}

	request = (struct msgbuf_h2d_mailbox_data *)ret_ptr;
	request->msg.msgtype = MSGBUF_TYPE_H2D_MAILBOX_DATA;
	request->msg.ifidx = -1;
	request->msg.flags = 0;
	request->msg.request_id = 0;
	request->data = cpu_to_le32(data);

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);

	return err;
}


#ifdef DEBUG
static int brcmf_msgbuf_stats_read(struct seq_file *seq, void *data)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(seq->private);
	struct brcmf_pub *drvr = bus_if->drvr;
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	u16 i;
	struct brcmf_flowring_ring *ring;
	struct brcmf_flowring_hash *hash;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	seq_printf(seq, "h2d_ctl_submit: rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_RXPOST_SUBMIT];
	seq_printf(seq, "h2d_rx_submit:  rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_D2H_MSGRING_CONTROL_COMPLETE];
	seq_printf(seq, "d2h_ctl_cmplt:  rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_D2H_MSGRING_TX_COMPLETE];
	seq_printf(seq, "d2h_tx_cmplt:   rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_D2H_MSGRING_RX_COMPLETE];
	seq_printf(seq, "d2h_rx_cmplt:   rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);

	seq_printf(seq, "\nh2d_flowrings: depth %u\n",
		   BRCMF_H2D_TXFLOWRING_MAX_ITEM);
	seq_puts(seq, "Active flowrings:\n");
	for (i = 0; i < msgbuf->flow->nrofrings; i++) {
		if (!msgbuf->flow->rings[i])
			continue;
		ring = msgbuf->flow->rings[i];
		hash = &msgbuf->flow->hash[ring->hash_id];
		if (ring->status != RING_OPEN) {
			/* A ring the firmware has not acknowledged holds every
			 * frame queued to it, invisibly, while tx_packets
			 * advances. Show it rather than skip it.
			 */
			seq_printf(seq, "id %3u: status %d (not open), qlen %4u\n"
					"        ifidx %u, fifo %u, da %pM\n",
					i, ring->status,
					skb_queue_len(&ring->skblist),
					hash->ifidx, hash->fifo, hash->mac);
			continue;
		}
		commonring = msgbuf->flowrings[i];
		seq_printf(seq, "id %3u: rp %4u, wp %4u, qlen %4u, blocked %u, outstanding_tx %d\n"
				"        ifidx %u, fifo %u, da %pM\n",
				i, commonring->r_ptr, commonring->w_ptr,
				skb_queue_len(&ring->skblist), ring->blocked,
				atomic_read(&commonring->outstanding_tx),
				hash->ifidx, hash->fifo, hash->mac);
	}

	return 0;
}
#else
static int brcmf_msgbuf_stats_read(struct seq_file *seq, void *data)
{
	return 0;
}
#endif

static void brcmf_msgbuf_debugfs_create(struct brcmf_pub *drvr)
{
	brcmf_debugfs_add_entry(drvr, "msgbuf_stats", brcmf_msgbuf_stats_read);
}

int brcmf_proto_msgbuf_attach(struct brcmf_pub *drvr)
{
	struct brcmf_bus_msgbuf *if_msgbuf;
	struct brcmf_msgbuf *msgbuf;
	u64 address;
	u32 count;
	u32 i;

	if_msgbuf = drvr->bus_if->msgbuf;

	if (if_msgbuf->max_flowrings >= BRCMF_FLOWRING_HASHSIZE) {
		bphy_err(drvr, "driver not configured for this many flowrings %d\n",
			 if_msgbuf->max_flowrings);
		if_msgbuf->max_flowrings = BRCMF_FLOWRING_HASHSIZE - 1;
	}

	msgbuf = kzalloc_obj(*msgbuf);
	if (!msgbuf)
		goto fail;

	msgbuf->txflow_wq = create_singlethread_workqueue("msgbuf_txflow");
	if (msgbuf->txflow_wq == NULL) {
		bphy_err(drvr, "workqueue creation failed\n");
		goto fail;
	}
	INIT_WORK(&msgbuf->txflow_work, brcmf_msgbuf_txflow_worker);
	spin_lock_init(&msgbuf->hold_lock);
	INIT_DELAYED_WORK(&msgbuf->hold_dwork, brcmf_msgbuf_hold_worker);
	count = BITS_TO_LONGS(if_msgbuf->max_flowrings);
	count = count * sizeof(unsigned long);
	msgbuf->flow_map = kzalloc(count, GFP_KERNEL);
	if (!msgbuf->flow_map)
		goto fail;

	msgbuf->holds = kcalloc(if_msgbuf->max_flowrings,
				sizeof(*msgbuf->holds), GFP_KERNEL);
	if (!msgbuf->holds)
		goto fail;
	for (i = 0; i < if_msgbuf->max_flowrings; i++)
		__skb_queue_head_init(&msgbuf->holds[i].parked);
	msgbuf->txstatus_done_map = kzalloc(count, GFP_KERNEL);
	if (!msgbuf->txstatus_done_map)
		goto fail;

	msgbuf->drvr = drvr;
	msgbuf->ioctbuf = dma_alloc_coherent(drvr->bus_if->dev,
					     BRCMF_TX_IOCTL_MAX_MSG_SIZE,
					     &msgbuf->ioctbuf_handle,
					     GFP_KERNEL);
	if (!msgbuf->ioctbuf)
		goto fail;
	address = (u64)msgbuf->ioctbuf_handle;
	msgbuf->ioctbuf_phys_hi = address >> 32;
	msgbuf->ioctbuf_phys_lo = address & 0xffffffff;

	drvr->proto->hdrpull = brcmf_msgbuf_hdrpull;
	drvr->proto->query_dcmd = brcmf_msgbuf_query_dcmd;
	drvr->proto->query_dcmd_len = brcmf_msgbuf_query_dcmd_len;
	drvr->proto->set_dcmd = brcmf_msgbuf_set_dcmd;
	drvr->proto->tx_queue_data = brcmf_msgbuf_tx_queue_data;
	drvr->proto->configure_addr_mode = brcmf_msgbuf_configure_addr_mode;
	drvr->proto->delete_peer = brcmf_msgbuf_delete_peer;
	drvr->proto->add_if = brcmf_msgbuf_open_if;
	drvr->proto->del_if = brcmf_msgbuf_close_if;
	drvr->proto->open_if = brcmf_msgbuf_open_if;
	drvr->proto->stop_if = brcmf_msgbuf_close_if;
	drvr->proto->add_tdls_peer = brcmf_msgbuf_add_tdls_peer;
	drvr->proto->rxreorder = brcmf_msgbuf_rxreorder;
	drvr->proto->debugfs_create = brcmf_msgbuf_debugfs_create;
	drvr->proto->pd = msgbuf;

	init_waitqueue_head(&msgbuf->ioctl_resp_wait);

	msgbuf->commonrings =
		(struct brcmf_commonring **)if_msgbuf->commonrings;
	msgbuf->flowrings = (struct brcmf_commonring **)if_msgbuf->flowrings;
	msgbuf->max_flowrings = if_msgbuf->max_flowrings;
	msgbuf->flowring_dma_handle =
		kzalloc_objs(*msgbuf->flowring_dma_handle,
			     msgbuf->max_flowrings);
	if (!msgbuf->flowring_dma_handle)
		goto fail;

	msgbuf->rx_dataoffset = if_msgbuf->rx_dataoffset;
	msgbuf->max_rxbufpost = if_msgbuf->max_rxbufpost;

	msgbuf->max_ioctlrespbuf = BRCMF_MSGBUF_MAX_IOCTLRESPBUF_POST;
	msgbuf->max_eventbuf = BRCMF_MSGBUF_MAX_EVENTBUF_POST;

	msgbuf->tx_pktids = brcmf_msgbuf_init_pktids(NR_TX_PKTIDS,
						     DMA_TO_DEVICE);
	if (!msgbuf->tx_pktids)
		goto fail;
	msgbuf->rx_pktids = brcmf_msgbuf_init_pktids(NR_RX_PKTIDS,
			brcmf_msgbuf_rx_dma_direction(drvr->bus_if->dev));
	if (!msgbuf->rx_pktids)
		goto fail;
	/* Every packet id can hold a frame being sent, as before. */
	if (brcmf_msgbuf_pool_init(drvr->bus_if->dev, &msgbuf->tx_pool,
				   NR_TX_PKTIDS, BRCMF_MSGBUF_MAX_PKT_SIZE,
				   msgbuf->tx_pktids->direction) ||
	    brcmf_msgbuf_pool_init(drvr->bus_if->dev, &msgbuf->rx_data_pool,
				   min_t(u32, msgbuf->max_rxbufpost,
					 NR_RX_PKTIDS),
				   BRCMF_MSGBUF_MAX_PKT_SIZE,
				   msgbuf->rx_pktids->direction) ||
	    brcmf_msgbuf_pool_init(drvr->bus_if->dev, &msgbuf->rx_ctl_pool,
				   msgbuf->max_ioctlrespbuf +
				   msgbuf->max_eventbuf,
				   BRCMF_MSGBUF_MAX_CTL_PKT_SIZE,
				   msgbuf->rx_pktids->direction))
		goto fail;

	msgbuf->flow = brcmf_flowring_attach(drvr->bus_if->dev,
					     if_msgbuf->max_flowrings);
	if (!msgbuf->flow)
		goto fail;


	brcmf_dbg(MSGBUF, "Feeding buffers, rx data %d, rx event %d, rx ioctl resp %d\n",
		  msgbuf->max_rxbufpost, msgbuf->max_eventbuf,
		  msgbuf->max_ioctlrespbuf);
	count = 0;
	do {
		brcmf_msgbuf_rxbuf_data_fill(msgbuf);
		if (msgbuf->max_rxbufpost != msgbuf->rxbufpost)
			msleep(10);
		else
			break;
		count++;
	} while (count < 10);
	brcmf_msgbuf_rxbuf_event_post(msgbuf);
	brcmf_msgbuf_rxbuf_ioctlresp_post(msgbuf);

	INIT_WORK(&msgbuf->flowring_work, brcmf_msgbuf_flowring_worker);
	spin_lock_init(&msgbuf->flowring_work_lock);
	INIT_LIST_HEAD(&msgbuf->work_queue);

	return 0;

fail:
	if (msgbuf) {
		kfree(msgbuf->flow_map);
		kfree(msgbuf->holds);
		kfree(msgbuf->txstatus_done_map);
		brcmf_msgbuf_release_pktids(msgbuf);
		kfree(msgbuf->flowring_dma_handle);
		if (msgbuf->ioctbuf)
			dma_free_coherent(drvr->bus_if->dev,
					  BRCMF_TX_IOCTL_MAX_MSG_SIZE,
					  msgbuf->ioctbuf,
					  msgbuf->ioctbuf_handle);
		if (msgbuf->txflow_wq)
			destroy_workqueue(msgbuf->txflow_wq);
		kfree(msgbuf);
	}
	return -ENOMEM;
}


/* Called after stopping and draining ndo_start_xmit, while PCIe is still up.
 * IRQ completions may queue more work; workers leave it pending until resume.
 */
void brcmf_msgbuf_suspend(struct brcmf_pub *drvr)
{
	struct brcmf_msgbuf *msgbuf;

	if (!drvr || !drvr->proto || !drvr->proto->pd)
		return;
	msgbuf = drvr->proto->pd;

	WRITE_ONCE(msgbuf->tx_suspended, true);
	brcmf_msgbuf_hold_stop(msgbuf);
	cancel_work_sync(&msgbuf->flowring_work);
	cancel_work_sync(&msgbuf->txflow_work);
}

void brcmf_msgbuf_resume(struct brcmf_pub *drvr)
{
	struct brcmf_msgbuf *msgbuf;

	if (!drvr || !drvr->proto || !drvr->proto->pd)
		return;
	msgbuf = drvr->proto->pd;

	WRITE_ONCE(msgbuf->tx_suspended, false);
	spin_lock_irq(&msgbuf->hold_lock);
	msgbuf->hold_stopped = false;
	spin_unlock_irq(&msgbuf->hold_lock);
	schedule_work(&msgbuf->flowring_work);
	queue_work(msgbuf->txflow_wq, &msgbuf->txflow_work);
}

void brcmf_proto_msgbuf_detach(struct brcmf_pub *drvr)
{
	struct brcmf_msgbuf *msgbuf;
	struct brcmf_msgbuf_work_item *work;

	brcmf_dbg(TRACE, "Enter\n");
	if (drvr->proto->pd) {
		msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
		brcmf_msgbuf_hold_stop(msgbuf);
		cancel_work_sync(&msgbuf->flowring_work);
		cancel_work_sync(&msgbuf->txflow_work);
		while (!list_empty(&msgbuf->work_queue)) {
			work = list_first_entry(&msgbuf->work_queue,
						struct brcmf_msgbuf_work_item,
						queue);
			list_del(&work->queue);
			kfree(work);
		}
		kfree(msgbuf->flow_map);
		kfree(msgbuf->txstatus_done_map);
		if (msgbuf->txflow_wq)
			destroy_workqueue(msgbuf->txflow_wq);

		brcmf_flowring_detach(msgbuf->flow);
		/* After the rings: deleting one purges its hold. */
		kfree(msgbuf->holds);
		dma_free_coherent(drvr->bus_if->dev,
				  BRCMF_TX_IOCTL_MAX_MSG_SIZE,
				  msgbuf->ioctbuf, msgbuf->ioctbuf_handle);
		brcmf_msgbuf_release_pktids(msgbuf);
		kfree(msgbuf->flowring_dma_handle);
		kfree(msgbuf);
		drvr->proto->pd = NULL;
	}
}
