#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the real command sender against synthetic ring and DMA operations.

Covers AFK-v2, legacy reply-length and compact EPIC requests, and the repeat of
a call the firmware has not read.
"""
import pathlib
import re
import sys

source = pathlib.Path(sys.argv[1]).read_text()


header = pathlib.Path(sys.argv[1]).with_name("afk.h").read_text()


def header_inline(name):
    match = re.search(r"^static inline \w+ " + name + r"\([^;]*?\)\n\{", header, re.M)
    if not match:
        raise RuntimeError("production " + name + " not found in afk.h")
    end, depth = match.end(), 1
    while depth:
        depth += (header[end] == "{") - (header[end] == "}")
        end += 1
    return header[match.start():end] + "\n"


def function(pattern, what):
    match = re.search(r"^" + pattern + r"\([^;]*?\)\n\{", source, re.M)
    if not match:
        raise RuntimeError("production " + what + " not found")
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end] + "\n"


prefix = r'''
#undef NDEBUG
#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include "afkv2-codec.h"
#include "afk_reply.h"
#define SZ_1M 1048576U
#define SZ_16K 16384UL
#define SZ_16M (16UL<<20)
#ifndef ALIGN
#define ALIGN(x,a) (((x)+(a)-1)&~((a)-1))
#endif
#define U16_MAX 0xffffU
#define U8_MAX 0xffU
#define U32_MAX 0xffffffffU
#define MSEC_PER_SEC 1000U
#define GFP_KERNEL 0
#define MAX_PENDING_CMDS 16
#define AFKV2_INTERFACES (1U << 16)
#define lockdep_assert_held(l) assert(*(l))
#define IS_ALIGNED(x,a) (((x) & ((a) - 1)) == 0)
#define roundup(x,y) ((((x) + ((y) - 1)) / (y)) * (y))
#define cpu_to_le16(x) (x)
#define le16_to_cpu(x) (x)
#define cpu_to_le32(x) (x)
#define le32_to_cpu(x) (x)
#define cpu_to_le64(x) (x)
#define le64_to_cpu(x) (x)
#define EPIC_SERVICE_CALL_MAGIC 0x69706378
struct epic_service_call {
 u8 _pad0[2]; u16 group; u32 command, data_len, magic; u8 _pad1[48];
};
#define kmalloc(n,f) malloc(n)
#define kfree(p) free(p)
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define ESHUTDOWN 108
#ifndef EBUSY
#define EBUSY 16
#endif
#define spin_lock(l) do { assert(!*(l)); *(l)=1; } while(0)
#define spin_unlock(l) do { assert(*(l)); *(l)=0; } while(0)
#define spin_lock_irqsave(l,f) do { assert(!*(l)); *(l)=1; (f)=0; } while(0)
#define spin_unlock_irqrestore(l,f) do { assert(*(l)); *(l)=0; (void)(f); } while(0)
#define mutex_lock(l) do { assert(!*(l)); *(l)=1; } while(0)
static void mock_mutex_unlock(int *lock);
#define mutex_unlock(l) mock_mutex_unlock(l)
#define dma_rmb() do {} while(0)
#define dma_wmb() do {} while(0)
#define dev_warn(...) do {} while(0)
#define dev_err(...) do {} while(0)
#define dev_dbg_once(...) do {} while(0)
#define trace_afk_send_rwptr_pre(...) do {} while(0)
#define trace_afk_send_rwptr_post(...) do {} while(0)
#ifndef ESTALE
#define ESTALE 116
#endif
#define complete(p) (*(p)=1)
/* A late reply wakes the waiters for it (afk_late_replies_pending()). */
static unsigned int late_wakes;
#define wake_up_all(q) ((void)(q),late_wakes++)
#define QE_MAGIC 0x20504f49U
#define RBEP_TYPE (0xffffULL << 48)
#define RBEP_SEND 0xa2ULL
#define SEND_WPTR 0xffffffffULL
#define FIELD_PREP(mask,val) (((u64)(val) << __builtin_ctzll(mask)) & (mask))
#define DCP_FIRMWARE_H17P 1
#define DCP_FIRMWARE_V_14_7 2
#define DCP_FIRMWARE_M4 3
#define EPIC_SUBTYPE_STD_SERVICE 0xc0
#define EPIC_SERVICE_CALL_MAGIC 0x69706378
enum epic_type { EPIC_TYPE_NOTIFY = 0, EPIC_TYPE_COMMAND = 3, EPIC_TYPE_REPLY = 4 };
enum epic_category {
 EPIC_CAT_REPORT = 0x00, EPIC_CAT_NOTIFY = 0x10,
 EPIC_CAT_REPLY = 0x20, EPIC_CAT_COMMAND = 0x30
};
struct afk_qe { u32 magic, size, channel, type; u8 data[]; };
struct epic_hdr {
 u8 version; u16 seq; u8 _pad; u32 unk; u64 timestamp;
} __attribute__((packed));
struct epic_sub_hdr {
 u32 length; u8 version, category; u16 type; u64 timestamp; u16 tag, unk; u32 inline_len;
} __attribute__((packed));
struct epic_sub_hdr_h17p {
 u8 type, category; u16 flags; u32 tag;
} __attribute__((packed));
@@RING_HELPERS@@
#define DECLARE_COMPLETION_ONSTACK(n) int n=0
#define init_completion(p) (*(p)=0)
#define msecs_to_jiffies(x) (x)
#define wait_for_completion_timeout(p,t) ((void)(t),deliver_reply(),*(p))
typedef u64 dma_addr_t;
struct epic_cmd { u32 retcode; u64 rxbuf,txbuf; u32 rxlen,txlen; u8 rxcookie,txcookie; };
/* AFK_TICKET */
struct cmd_info {
 u16 tag; u8 type; size_t reply_length; void *rxbuf,*txbuf;
 dma_addr_t rxbuf_dma,txbuf_dma; size_t rxlen,txlen; u32 retcode;
 size_t reply_len; bool reply_len_valid;
 bool done,free_on_ack,keep_on_abort; bool *aborted; int *completion; u64 tx_end;
 struct afk_ticket *ticket; u32 ticket_seq;
 bool service_call, require_full_reply; u16 service_group; u32 service_command;
};
#define epic_cmd_info cmd_info
struct apple_dcp {
 void *dev; int fw_compat;
 bool quiescing,external,crashed,ext26,afk_tx_closed,afk_rx_failed;
 enum { DCP_V27_TX_LIVE, DCP_V27_TX_REPLIES,
        DCP_V27_TX_PANEL_OPEN } sleep_v27_closed;
 int afk_tx_lock; void *rtk;
};
static bool dcp_is_ext26(const struct apple_dcp *dcp) { return dcp->ext26; }
static bool dcp_is_v14_7_external(const struct apple_dcp *dcp)
{ return dcp->fw_compat == DCP_FIRMWARE_V_14_7 && dcp->external; }
struct afk_ringbuffer {
 bool ready; u32 *rptr,*wptr; void *buf; size_t bufsz; u32 stride;
};
struct work_struct { int queued; };
#define schedule_work(w) ((w)->queued++)
struct apple_dcp_afkep {
 struct apple_dcp *dcp;
 int compact_orphan_wq; struct work_struct *late_reply_work;
 bool wire_v2,inline_v2,compact,stopping,tx_paused,rx_paused,rx_failed;
 bool j516s_panel_service;
 int endpoint,lock,tx_lock; unsigned int tx_active; u16 qe_seq; u64 tx_published; u8 *command_tags;
 struct afk_ringbuffer txbfr,rxbfr; size_t ext26_command_bytes; unsigned int ext26_command_count;
};
struct ops { const char *name; };
struct apple_epic_service {
 struct apple_dcp_afkep *ep; struct ops *ops; unsigned int channel; unsigned long cmd_map[1];
 int lock; unsigned int users; bool enabled,torndown; u8 cmd_tag; struct epic_cmd_info cmds[16];
 u8 last_slot;
};
static struct apple_epic_service *active;
static struct apple_dcp_afkep *active_ep;
/*
 * The gate a tunnel connect puts around queueing (dcp_dptx_send_gated()):
 * 0 lets it through, 1 refuses it as the provider does for a revoked
 * binding, 2 runs it under the provider's lock.
 */
static int gate_mode;
static bool in_gate;
static int dcp_dptx_send_gated(struct apple_dcp_afkep *ep,int (*enqueue)(void *),void *arg)
{
 int ret;
 (void)ep;
 if(gate_mode==1) return -ESTALE;
 in_gate=gate_mode==2;ret=enqueue(arg);in_gate=false;
 return ret;
}
static unsigned int frees, sends;
static u64 last_doorbell;
static int wire_fail, timeout, reply_status;
static bool raw_doorbell_mode, inject_overflow_on_alloc, complete_before_doorbell_fail, abort_in_flight, abort_reply_recycle;
static void *recycled_old_tx, *recycled_old_rx;
static u64 recycled_new_tx_end;
static u16 recycled_new_tag;
static u32 tx_consumed_wptr;
static size_t owned_reply_size=32888;
/* Legacy replies can go through the real completer, as from the ring. */
static bool real_reply;
static u32 legacy_rxlen;
static void afk_recv_handle_reply(struct apple_dcp_afkep *ep,u32 channel,u16 tag,void *payload,size_t payload_size);
static int afk_send_command_timeout_len(struct apple_epic_service *service,u8 type,const void *payload,size_t payload_len,void *output,size_t output_len,u32 *retcode,unsigned int timeout_ms,size_t *received);
/* The input of a call to retry while its sender still owns the slot. */
static const u8 *retry;
bool afk_service_call_ring_unread(struct apple_epic_service *s,u16 group,u32 command,const void *data,size_t len);
/* Compact EPIC goes inline through the ring; this mock stands for that transport. */
static bool compact_echo;
static u32 compact_reply,compact_request;
static size_t compact_copied;
static unsigned int compact_sends;
static int afk_send_compact_command(struct apple_epic_service *s,u8 type,const void *payload,size_t payload_len,
 void *output,size_t output_len,u32 request_status,u32 *retcode,size_t *copied,unsigned long to)
{
 (void)to;
 assert(s==active && type==0xc0 && payload_len==112 && ((const u8 *)payload)[0]==0x5a && output_len==32888);
 compact_sends++;compact_request=request_status;
 *retcode=compact_echo?request_status:compact_reply;
 memset(output,0x33,compact_copied);*copied=compact_copied;
 return 0;
}
static struct apple_epic_service *afk_service_get(struct apple_epic_service *s)
{ if(!s->enabled) return NULL; s->users++; return s; }
static void afk_service_put(struct apple_epic_service *s) { assert(s->users); s->users--; }
static struct apple_epic_service *afk_epic_find_service(struct apple_dcp_afkep *ep,u32 channel)
{ return active->ep==ep && active->channel==channel && (active->enabled || active->cmd_map[0]) ? active : NULL; }
static int test_bit(unsigned int bit,const unsigned long *map) { return !!(*map & (1UL<<bit)); }
static void *dma_alloc_coherent(void *dev,size_t n,dma_addr_t *address,int flags)
{
 void *p=calloc(1,n);(void)dev;(void)flags;*address=(uintptr_t)p;
 if(inject_overflow_on_alloc && n==112) {
  inject_overflow_on_alloc=false;
  active_ep->rx_failed=true;active_ep->tx_paused=true;
  active_ep->dcp->afk_rx_failed=true;active_ep->dcp->afk_tx_closed=true;
 }
 return p;
}
static void dma_free_coherent(void *dev,size_t n,void *p,dma_addr_t a)
{ (void)dev;(void)n;assert((uintptr_t)p==a);free(p);frees++; }
static int bitmap_find_free_region(unsigned long *map,unsigned int n,int order)
{ assert(!order);for(unsigned int i=0;i<n;i++) if(!(*map&(1ul<<i))) { *map|=1ul<<i;return i; } return -1; }
static void bitmap_release_region(unsigned long *map,int i,int order)
{ (void)order;*map&=~(1ul<<i); }
static void complete_active_command(struct apple_dcp_afkep *ep)
{
 struct epic_cmd_info *c=&active->cmds[0];
 if(real_reply) {
  struct epic_cmd reply={.retcode=reply_status,.rxlen=legacy_rxlen};
  assert(!ep->wire_v2);
  memset(c->rxbuf,0x77,legacy_rxlen<c->rxlen?legacy_rxlen:c->rxlen);
  afk_recv_handle_reply(ep,active->channel,c->tag,&reply,sizeof(reply));
  assert(c->done && c->reply_len_valid && c->reply_len==legacy_rxlen && *c->completion==1);
  return;
 }
 c->reply_length=ep->inline_v2?4:owned_reply_size;c->retcode=reply_status;
 memset(c->rxbuf,0x77,c->reply_length);c->done=true;*c->completion=1;
}
/* The firmware's answer comes once the sender waits: it takes the service lock. */
static bool reply_due;
static void deliver_reply(void)
{
 assert(!active->lock && !active_ep->lock && !active_ep->tx_lock && !in_gate);
 if (retry) {
  assert(!afk_service_call_ring_unread(active,8,8,retry,20));
  retry=NULL;
 }
 if(!reply_due) return;
 reply_due=false;complete_active_command(active_ep);
}
/* Deliver the existing abort event after publication releases the transport lock. */
static void mock_mutex_unlock(int *lock)
{
 assert(*lock);
 *lock=0;
 if(!abort_in_flight || !active_ep || lock!=&active_ep->tx_lock)
  return;
 assert(!active->lock && !active_ep->lock && !active_ep->dcp->afk_tx_lock);
  struct epic_cmd_info *c=&active->cmds[0];
  int *comp=c->completion;
  abort_in_flight=false;
  c->completion=NULL;
  if(c->aborted) { *c->aborted=true; c->aborted=NULL; }
  c->free_on_ack=!c->keep_on_abort;
  complete(comp);
  if(abort_reply_recycle) {
   struct epic_cmd ans={0};
   u8 req2[112]={0x5a}, rsp2[112]={0};
   u32 st2=0;
   abort_reply_recycle=false;
   recycled_old_tx=c->txbuf;recycled_old_rx=c->rxbuf;
   afk_recv_handle_reply(active_ep,active->channel,c->tag,&ans,sizeof(ans));
   assert(!active->cmd_map[0]);
   timeout=1;
   assert(afk_send_command_timeout_len(active,0xc0,req2,sizeof(req2),rsp2,sizeof(rsp2),&st2,1000,NULL)==-ETIMEDOUT);
   timeout=0;
   assert(active->cmd_map[0]==1);
   recycled_new_tag=active->cmds[0].tag;
   recycled_new_tx_end=active->cmds[0].tx_end;
  }
}

static int dcp_send_message_ret(struct apple_dcp *dcp,u8 endpoint,u64 message)
{
 bool sleepable=(dcp->fw_compat==DCP_FIRMWARE_V_14_7 || dcp->ext26);
 assert(dcp==active_ep->dcp && endpoint==active_ep->endpoint);
 /* A CLOSE cannot retire the service before its command's ring write. */
 if (!raw_doorbell_mode) assert(active->lock==!sleepable);
 if(sleepable) {
  assert(!dcp->afk_tx_lock && !active_ep->lock);
  if(!raw_doorbell_mode) assert(active_ep->tx_lock);
 } else {
  assert(dcp->afk_tx_lock);
  if(!raw_doorbell_mode) assert(active_ep->tx_lock && active_ep->lock);
 }
 sends++;last_doorbell=message;
 if(abort_in_flight) return 0;
 if(raw_doorbell_mode) return wire_fail;
 /* Gated, the command goes out under the gate, its reply waited for after. */
 assert(in_gate==(gate_mode==2));

 assert((message >> 48)==RBEP_SEND);
 u32 wptr=(u32)(message & SEND_WPTR);
 assert(wptr==*active_ep->txbfr.wptr);
 u32 pos=tx_consumed_wptr;
 struct afk_qe *qe=(struct afk_qe *)((u8 *)active_ep->txbfr.buf+pos);
 assert(qe->magic==QE_MAGIC);
 if(pos+sizeof(*qe)+qe->size>active_ep->txbfr.bufsz) {
  pos=0;qe=(struct afk_qe *)((u8 *)active_ep->txbfr.buf+pos);
  assert(qe->magic==QE_MAGIC);
 }
 if(active_ep->wire_v2) {
  struct afkv2_frame frame;struct afkv2_command parsed;
  assert(!qe->channel && !qe->type);
  assert(!afkv2_decode_frame(qe->data,qe->size,false,&frame));
  assert(frame.interface==4 && frame.category==AFKV2_COMMAND && frame.type==0xc0);
  assert(!afkv2_decode_command(frame.payload,frame.payload_size,&parsed));
  assert(parsed.id==active->cmds[0].tag);
  if(active_ep->inline_v2) {
   assert(!parsed.oob && parsed.value==32888 && parsed.inline_size==112);
   assert(parsed.inline_data[0]==0x5a);
  } else {
   assert(parsed.oob && parsed.tx_size==112 && parsed.rx_size==32888);
  }
 } else {
  assert(qe->channel==4 && qe->type==EPIC_TYPE_COMMAND);
  assert(qe->size==sizeof(struct epic_hdr)+sizeof(struct epic_sub_hdr)+sizeof(struct epic_cmd));
  const struct epic_cmd *legacy=(const struct epic_cmd *)(qe->data+sizeof(struct epic_hdr)+sizeof(struct epic_sub_hdr));
  assert(legacy->txlen==112 && legacy->rxlen==32888);
 }
 tx_consumed_wptr=wptr;*active_ep->txbfr.rptr=wptr;
 if(wire_fail) {
  if(dcp->ext26) dcp->crashed=true;
  if(complete_before_doorbell_fail) complete_active_command(active_ep);
  return wire_fail;
 }
 if(timeout) return 0;
 reply_due=true;
 return 0;
}
'''
suffix = r'''
int main(void)
{
 u8 tags[AFKV2_INTERFACES]={0};
 u8 tx_ring_buf[4096]={0};u32 tx_rptr=0,tx_wptr=0;
 struct apple_dcp dcp={.fw_compat=DCP_FIRMWARE_M4};
 struct apple_dcp_afkep ep={
  .dcp=&dcp,.endpoint=0x2a,.wire_v2=true,.inline_v2=true,.command_tags=tags,
  .txbfr={.ready=true,.rptr=&tx_rptr,.wptr=&tx_wptr,.buf=tx_ring_buf,.bufsz=sizeof(tx_ring_buf),.stride=64}
 };
 struct ops ops={.name="test"};
 struct apple_epic_service s={.ep=&ep,.ops=&ops,.channel=4,.enabled=true,.users=1};
 struct work_struct late_work={0};ep.late_reply_work=&late_work;
 u8 request[112]={0x5a},*output=calloc(1,32888);size_t received;u32 status=99;
 active=&s;active_ep=&ep;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(received==4 && status==0 && output[0]==0x77 && frees==2 && sends==1 && !s.cmd_map[0] && !ep.tx_active);
 /* Existing strict callers still reject a short inline result. */
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,NULL)==-EMSGSIZE);
 reply_status=5;received=99;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(status==5 && received==0);reply_status=0;
 /* S5: early-RX overflow injected between admission and send must abort before publication. */
 unsigned int before_ovf_frees=frees,before_ovf_sends=sends;u32 before_ovf_wptr=tx_wptr;
 inject_overflow_on_alloc=true;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ENOSPC);
 assert(tx_wptr==before_ovf_wptr && sends==before_ovf_sends && frees==before_ovf_frees+2 && !s.cmd_map[0] && !ep.tx_active);
 ep.rx_failed=false;ep.tx_paused=false;dcp.afk_rx_failed=false;dcp.afk_tx_closed=false;
 /* S5: raw retained-session doorbell checks overflow under afk_tx_lock; 14.7 sleeps unlocked. */
 raw_doorbell_mode=true;
 assert(!afk_send_ret(&ep,0x1234ULL));
 assert(sends==before_ovf_sends+1);
 dcp.afk_rx_failed=true;
 assert(afk_send_ret(&ep,0x1234ULL)==-ENOSPC && sends==before_ovf_sends+1);
 dcp.afk_rx_failed=false;dcp.fw_compat=DCP_FIRMWARE_V_14_7;
 assert(!afk_send_ret(&ep,0x1234ULL) && sends==before_ovf_sends+2);
 dcp.fw_compat=DCP_FIRMWARE_M4;raw_doorbell_mode=false;
 /* S6: failed doorbell after publication retains slot and DMA until late ACK or quarantine. */
 ep.inline_v2=false;
 unsigned int before_fail_frees=frees;u32 before_fail_wptr=tx_wptr;
 wire_fail=-ETIMEDOUT;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ETIMEDOUT);
 assert(tx_wptr!=before_fail_wptr && sends==before_ovf_sends+3);
 assert(frees==before_fail_frees && s.cmd_map[0] && s.cmds[0].free_on_ack && !s.cmds[0].completion && !ep.tx_active && s.users==1);
 struct epic_cmd late_fail_reply={.retcode=0};
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&late_fail_reply,sizeof(late_fail_reply));
 assert(frees==before_fail_frees+2 && !s.cmd_map[0] && s.cmds[0].done && s.users==1);
 /* Its sender may wait for that reply, or have work for it: as after a timeout. */
 assert(late_wakes==1 && late_work.queued==1);
 /* S6 with a ticket: a published command stays pending after a non-timeout send error. */
 struct afk_ticket doorbell_ticket={0};
 wire_fail=-EIO;timeout=1;
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&doorbell_ticket,false)==-ETIMEDOUT);
 assert(doorbell_ticket.state==AFK_TICKET_LATE && s.cmd_map[0] && s.cmds[0].free_on_ack);
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&late_fail_reply,sizeof(late_fail_reply));
 assert(doorbell_ticket.state==AFK_TICKET_DONE && !s.cmd_map[0] && !s.cmds[0].ticket && s.users==1);
 timeout=0;wire_fail=-ETIMEDOUT;
 /* S6: if firmware already completed the published command before doorbell error returns, free cleanly. */
 dcp.fw_compat=DCP_FIRMWARE_V_14_7;complete_before_doorbell_fail=true;
 unsigned int before_race_frees=frees;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ETIMEDOUT);
 assert(frees==before_race_frees+2 && !s.cmd_map[0] && s.cmds[0].done && !ep.tx_active && s.users==1);
 /* A ticketed command whose reply won the race reports that reply. */
 assert(!afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&doorbell_ticket,false));
 assert(!status && received==32888 && !s.cmd_map[0] && !s.cmds[0].ticket && s.users==1);
 complete_before_doorbell_fail=false;wire_fail=0;dcp.fw_compat=DCP_FIRMWARE_M4;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(received==32888 && status==0);
 /* Length-aware owned OOB callers copy only the bounded actual reply. */
 owned_reply_size=4;memset(output,0x19,32888);
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(received==4 && output[0]==0x77 && output[3]==0x77 && output[4]==0x19 && s.users==1);
 memset(output,0x19,32888);
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,NULL)==-EMSGSIZE);
 assert(output[0]==0x19 && !s.cmd_map[0]);
 owned_reply_size=0;received=99;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(received==0 && output[0]==0x19);
 /* Legacy framing retains its full-buffer copy contract. */
 ep.wire_v2=false;owned_reply_size=4;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(received==32888 && s.users==1);
 /* Legacy EPIC reply lengths: bounded by the buffer, rest of the output zeroed. */
 real_reply=true;legacy_rxlen=4;size_t rlen=99;memset(output,0x19,32888);
 assert(!afk_send_command_with_reply_len(&s,0xc0,request,112,output,32888,&status,&rlen));
 assert(rlen==4 && status==0 && output[0]==0x77 && output[3]==0x77 && !output[4] && !output[32887]);
 assert(!s.cmd_map[0] && s.users==1);
 legacy_rxlen=32889;rlen=99;
 assert(afk_send_command_with_reply_len(&s,0xc0,request,112,output,32888,&status,&rlen)==-EMSGSIZE);
 assert(rlen==0 && !s.cmd_map[0] && s.users==1);
 assert(afk_send_command_with_reply_len(&s,0xc0,request,112,output,32888,&status,NULL)==-EINVAL);
 unsigned int before_sends=sends;
 assert(afk_send_command_with_reply_len(&s,0xc0,request,(size_t)U32_MAX+1,output,32888,&status,&rlen)==-EOVERFLOW);
 /* AFK-v2 reports reply lengths its own way and refuses this interface. */
 ep.wire_v2=true;
 assert(afk_send_command_with_reply_len(&s,0xc0,request,112,output,32888,&status,&rlen)==-EOPNOTSUPP);
 assert(sends==before_sends && s.users==1 && !s.cmd_map[0]);
 real_reply=false;
 /* Compact EPIC: success is the reply echoing the request's own status. */
 ep.compact=true;unsigned int before_frees=frees;status=99;received=99;
 compact_echo=true;compact_copied=20;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(status==0 && received==20 && output[0]==0x33 && compact_sends==1);
 u32 first=compact_request;
 compact_echo=false;compact_reply=0xe00002c2;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(status==0xe00002c2 && compact_request==((((first>>8)+1)&0xff)<<8));
 compact_reply=0;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(compact_request && status==~0U);
 compact_echo=true;compact_copied=8;rlen=99;
 assert(!afk_send_command_with_reply_len(&s,0xc0,request,112,output,32888,&status,&rlen) && rlen==8 && !status);
 assert(compact_sends==4 && sends==before_sends && frees==before_frees && s.users==1 && !s.cmd_map[0]);
 ep.compact=false;
 dcp.external=true;ep.rxbfr.ready=true;
 ep.wire_v2=true;owned_reply_size=32888;timeout=1;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ETIMEDOUT);
 assert(s.cmd_map[0] && s.cmds[0].free_on_ack && !s.cmds[0].completion && !ep.tx_active);
 /* Execute the real late-ACK completer: mismatch/duplicate cannot free DMA. */
 unsigned int before_late=frees,before_wakes=late_wakes;int before_work=late_work.queued;u16 retained_tag=s.cmds[0].tag;
 struct epic_cmd reply={.retcode=0};
 s.enabled=false;s.torndown=true; /* Retired service still owns the pending slot. */
 afk_recv_handle_reply(&ep,4,retained_tag^0x10,&reply,sizeof(reply));
 assert(frees==before_late && s.cmd_map[0] && !s.cmds[0].done && s.users==1 && late_wakes==before_wakes);
 afk_recv_handle_reply(&ep,4,retained_tag,&reply,sizeof(reply));
 assert(frees==before_late+2 && !s.cmd_map[0] && s.cmds[0].done && s.users==1);
 /* Only the late reply of the timed-out command wakes its waiters, and queues their work. */
 assert(late_wakes==before_wakes+1 && late_work.queued==before_work+1);
 afk_recv_handle_reply(&ep,4,retained_tag,&reply,sizeof(reply));
 assert(frees==before_late+2);
 s.enabled=true;s.torndown=false;
 /*
  * A command followed by a ticket (afk_send_command_ticket()): its timeout
  * makes it LATE, its late reply DONE or REFUSED; only the command it
  * follows now writes it.
  */
 struct afk_ticket ticket={0};
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&ticket,false)==-ETIMEDOUT);
 assert(ticket.state==AFK_TICKET_LATE && ticket.seq==1 && s.cmds[0].ticket==&ticket);
 reply.retcode=0xe00002bc;
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(!s.cmd_map[0] && ticket.state==AFK_TICKET_REFUSED && late_work.queued==before_work+2 && !s.cmds[0].ticket);
 reply.retcode=0;
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&ticket,false)==-ETIMEDOUT);
 assert(ticket.state==AFK_TICKET_LATE && ticket.seq==2);
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_DONE && late_work.queued==before_work+3);
 /* The late reply of a command the ticket no longer follows leaves it alone. */
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&ticket,false)==-ETIMEDOUT);
 ticket.seq++;ticket.state=AFK_TICKET_SENT;
 reply.retcode=0xe00002bc;
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_SENT && !s.cmd_map[0]);
 /* Nor does a command without one. */
 ticket.state=AFK_TICKET_LATE;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ETIMEDOUT);
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_LATE && !s.cmd_map[0]);
 reply.retcode=0;timeout=0;
 /* Answered in time: the call returns it, the ticket stays as sent. */
 assert(!afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&ticket,false));
 assert(ticket.state==AFK_TICKET_SENT && !s.cmd_map[0] && !s.cmds[0].ticket);
 /* Late service calls: check reply length and magic/group/command before AFK_TICKET_DONE. */
 struct epic_service_call svc_req={.group=0,.command=7,.data_len=16,.magic=EPIC_SERVICE_CALL_MAGIC};
 memcpy(request,&svc_req,sizeof(svc_req));
 timeout=1;
 /* Valid late reply (strict caller, NULL received): full buffer + matching header -> DONE. */
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,NULL,&ticket,true)==-ETIMEDOUT);
 s.cmds[0].reply_length=32888;
 memcpy(s.cmds[0].rxbuf,&svc_req,sizeof(svc_req));
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_DONE && !s.cmd_map[0]);
 /* Zero transport status with wrong magic -> REFUSED. */
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,NULL,&ticket,true)==-ETIMEDOUT);
 s.cmds[0].reply_length=32888;
 memcpy(s.cmds[0].rxbuf,&svc_req,sizeof(svc_req));
 ((struct epic_service_call *)s.cmds[0].rxbuf)->magic=0;
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_REFUSED && !s.cmd_map[0]);
 /* Zero transport status with wrong group -> REFUSED. */
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,NULL,&ticket,true)==-ETIMEDOUT);
 s.cmds[0].reply_length=32888;
 memcpy(s.cmds[0].rxbuf,&svc_req,sizeof(svc_req));
 ((struct epic_service_call *)s.cmds[0].rxbuf)->group=1;
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_REFUSED && !s.cmd_map[0]);
 /* Zero transport status with wrong command -> REFUSED. */
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,NULL,&ticket,true)==-ETIMEDOUT);
 s.cmds[0].reply_length=32888;
 memcpy(s.cmds[0].rxbuf,&svc_req,sizeof(svc_req));
 ((struct epic_service_call *)s.cmds[0].rxbuf)->command=6;
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_REFUSED && !s.cmd_map[0]);
 /* Zero transport status with short reply_length (< rxlen on strict caller) -> REFUSED. */
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,NULL,&ticket,true)==-ETIMEDOUT);
 s.cmds[0].reply_length=64;
 memcpy(s.cmds[0].rxbuf,&svc_req,sizeof(svc_req));
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_REFUSED && !s.cmd_map[0]);
 /* Length-aware caller: short valid service reply -> DONE; truncated body -> REFUSED. */
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&ticket,true)==-ETIMEDOUT);
 s.cmds[0].reply_length=80;
 memcpy(s.cmds[0].rxbuf,&svc_req,sizeof(svc_req));
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_DONE && !s.cmd_map[0]);
 assert(afk_send_command_ticket(&s,0xc0,request,112,output,32888,&status,1000,&received,&ticket,true)==-ETIMEDOUT);
 s.cmds[0].reply_length=72;
 memcpy(s.cmds[0].rxbuf,&svc_req,sizeof(svc_req));
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&reply,sizeof(reply));
 assert(ticket.state==AFK_TICKET_REFUSED && !s.cmd_map[0]);
 request[0]=0x5a;
 timeout=0;
 /* Gated: refused, nothing queued, no slot kept; allowed, queued under the gate. */
 unsigned int gate_sends=sends,gate_frees=frees;
 gate_mode=1;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ESTALE);
 assert(sends==gate_sends && frees==gate_frees+2 && !s.cmd_map[0] && s.users==1);
 gate_mode=2;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(sends==gate_sends+1 && !s.cmd_map[0] && s.users==1 && !in_gate && !ep.tx_lock);
 gate_mode=0;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(!s.cmd_map[0] && s.users==1);
 /* J613 ext26 keeps every command's DMA: a budget bounds it, a timeout latches crashed. */
 dcp.ext26=true;unsigned int ext_frees=frees,ext_sends=sends;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 size_t charge=ep.ext26_command_bytes;
 assert(received==32888 && frees==ext_frees && sends==ext_sends+1 && !s.cmd_map[0]);
 assert(ep.ext26_command_count==1 && charge==SZ_16K+ALIGN(32888,SZ_16K));
 free(s.cmds[0].rxbuf);free(s.cmds[0].txbuf);
 /* S6 on ext26: failed doorbell after publication latches crashed and keeps slot/DMA. */
 wire_fail=-ETIMEDOUT;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ETIMEDOUT);
 assert(dcp.crashed && s.cmd_map[0] && !s.cmds[0].free_on_ack && !s.cmds[0].completion && !ep.tx_active);
 assert(frees==ext_frees && ep.ext26_command_count==2);
 free(s.cmds[0].rxbuf);free(s.cmds[0].txbuf);s.cmd_map[0]=0;
 ep.ext26_command_count=1;ep.ext26_command_bytes=charge;dcp.crashed=false;wire_fail=0;
 ep.ext26_command_bytes=SZ_16M-charge+1;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ENOSPC);
 assert(ep.ext26_command_count==1 && ep.ext26_command_bytes==SZ_16M-charge+1);
 ep.ext26_command_bytes=SZ_16M-charge;
 assert(!afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received));
 assert(ep.ext26_command_bytes==SZ_16M && ep.ext26_command_count==2 && frees==ext_frees);
 free(s.cmds[0].rxbuf);free(s.cmds[0].txbuf);
 ep.ext26_command_bytes=0;ep.ext26_command_count=255;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ENOSPC);
 assert(ep.ext26_command_count==255);ep.ext26_command_count=0;dcp.crashed=true;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-EIO);
 assert(!ep.ext26_command_count && sends==ext_sends+3 && s.users==1 && !s.cmd_map[0]);
 dcp.crashed=false;timeout=1;
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-ETIMEDOUT);
 assert(dcp.crashed && s.cmd_map[0] && !s.cmds[0].free_on_ack && !s.cmds[0].completion);
 assert(frees==ext_frees && s.users==1 && ep.ext26_command_count==1);
 assert(afk_send_command_timeout_len(&s,0xc0,request,112,output,32888,&status,1000,&received)==-EIO);
 assert(sends==ext_sends+4 && s.users==1);
 free(s.cmds[0].rxbuf);free(s.cmds[0].txbuf);s.cmd_map[0]=0;free(output);

 /* The v27 panel exception only bypasses the sleep gate. */
 dcp.ext26=false;dcp.crashed=false;timeout=0;
 ep.inline_v2=true;raw_doorbell_mode=true;
 tx_rptr=0;tx_wptr=0;
 ep.j516s_panel_service=true;
 dcp.sleep_v27_closed=DCP_V27_TX_REPLIES;
 assert(afk_send_epic(&ep,4,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,AFKV2_OPEN,NULL,0)==-EBUSY);
 dcp.sleep_v27_closed=DCP_V27_TX_PANEL_OPEN;
 ep.j516s_panel_service=false;
 assert(afk_send_epic(&ep,4,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,AFKV2_OPEN,NULL,0)==-EBUSY);
 assert(!tx_wptr);
 ep.j516s_panel_service=true;
 assert(!afk_send_epic(&ep,4,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,AFKV2_OPEN,NULL,0));
 u32 panel_wptr=tx_wptr;
 assert(panel_wptr);
 ep.tx_paused=true;
 assert(afk_send_epic(&ep,4,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,AFKV2_OPEN,NULL,0)==-EBUSY);
 ep.tx_paused=false;dcp.afk_tx_closed=true;
 assert(afk_send_epic(&ep,4,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,AFKV2_OPEN,NULL,0)==-EBUSY);
 dcp.afk_rx_failed=true;
 assert(afk_send_epic(&ep,4,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,AFKV2_OPEN,NULL,0)==-ENOSPC);
 assert(tx_wptr==panel_wptr);
 puts("PASS: v27 panel OPEN exception preserves the independent transmit gates");

 /* Keep the test firmware from consuming the ring during HPD retries. */
 raw_doorbell_mode=true;
 /* The repeat of a call the firmware has not read only rings again. */
 ep.wire_v2=ep.inline_v2=ep.tx_paused=ep.j516s_panel_service=false;
 dcp.afk_tx_closed=dcp.afk_rx_failed=false;dcp.sleep_v27_closed=DCP_V27_TX_LIVE;
 struct { struct epic_service_call call; u8 data[20]; u8 pad[28]; } low={0},high;
 low.call=(struct epic_service_call){.group=8,.command=8,.data_len=32,.magic=EPIC_SERVICE_CALL_MAGIC};
 high=low;high.data[16]=1;
 u8 result[112];
#define RING(group,command,input) afk_service_call_ring_unread(&s,group,command,(input).data,sizeof((input).data))
#define SEND(input) afk_send_command_timeout_len(&s,0xc0,&(input),sizeof(input),result,sizeof(result),&status,1000,NULL)
 assert(sizeof(low)==112 && !RING(8,8,low));
 /* Delivered and timed out, then with its doorbell lost. */
 for(int lost=0;lost<2;lost++) {
  struct epic_cmd late={0};
  tx_rptr=tx_wptr;wire_fail=lost?-ETIMEDOUT:0;retry=lost?NULL:low.data;
  assert(SEND(low)==-ETIMEDOUT && !retry && s.cmd_map[0] && tx_rptr!=tx_wptr);
  wire_fail=0;
  u32 queued=tx_wptr;unsigned int rung=sends;
  for(int i=0;i<32;i++) assert(RING(8,8,low));
  assert(sends==rung+32 && last_doorbell==((RBEP_SEND<<48)|queued));
  assert(tx_wptr==queued && s.cmd_map[0]==1 && !ep.tx_active && !ep.tx_lock);
  /* A revoked provider must refuse the retry without ringing. */
  gate_mode=1;
  assert(!RING(8,8,low) && sends==rung+32 && tx_wptr==queued);
  gate_mode=0;
  /* Another level or call is left to the sender. */
  assert(!RING(8,8,high) && !RING(8,7,low) && !RING(0,8,low));
  /* So is one the sender refuses, with its own error. */
  ep.tx_paused=true;assert(!RING(8,8,low));ep.tx_paused=false;
  ep.stopping=true;assert(!RING(8,8,low));ep.stopping=false;
  dcp.quiescing=true;assert(!RING(8,8,low));dcp.quiescing=false;
  dcp.crashed=true;assert(!RING(8,8,low));dcp.crashed=false;
  dcp.sleep_v27_closed=DCP_V27_TX_REPLIES;assert(!RING(8,8,low));
  dcp.sleep_v27_closed=DCP_V27_TX_PANEL_OPEN;assert(!RING(8,8,low));
  dcp.sleep_v27_closed=DCP_V27_TX_LIVE;
  ep.txbfr.ready=false;assert(!RING(8,8,low));ep.txbfr.ready=true;
  s.enabled=false;assert(!RING(8,8,low));s.enabled=true;
  ep.compact=true;assert(!RING(8,8,low));ep.compact=false;
  /* Nor one its caller still waits for, or that is answered with the slot kept. */
  int waiter=0;
  s.cmds[0].completion=&waiter;assert(!RING(8,8,low));s.cmds[0].completion=NULL;
  s.cmds[0].done=true;assert(!RING(8,8,low));s.cmds[0].done=false;
  /* Read without an answer, or answered: the next one is sent. */
  tx_rptr=tx_wptr;assert(!RING(8,8,low));tx_rptr=0;assert(tx_rptr!=tx_wptr && RING(8,8,low));
  assert(sends==rung+33);
  afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&late,sizeof(late));
  assert(!s.cmd_map[0] && !RING(8,8,low) && sends==rung+33);
 }
 /* Read without an answer, and the unread entry behind it is another's: the next one is sent. */
#define OTHER() assert(!afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,note,sizeof(note)))
 struct epic_cmd gone={0};u8 note[4]={0};
 tx_rptr=tx_wptr;
 assert(SEND(low)==-ETIMEDOUT && RING(8,8,low));
 u32 behind=tx_wptr;
 OTHER();
 unsigned int before=sends;
 assert(RING(8,8,low) && sends==before+1 && last_doorbell==((RBEP_SEND<<48)|tx_wptr));
 tx_rptr=behind;
 assert(tx_rptr!=tx_wptr && !RING(8,8,low) && sends==before+1);
 /* Nor is the entry that comes to lie where it was, a lap of the ring later. */
 for(u32 at=tx_wptr,lap=0;lap<sizeof(tx_ring_buf);at=tx_wptr) {
  tx_rptr=tx_wptr;OTHER();
  lap+=tx_wptr>at?tx_wptr-at:sizeof(tx_ring_buf)-at+tx_wptr;
  assert(!RING(8,8,low));
 }
 assert(sends>before+1 && s.cmd_map[0]==1);
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&gone,sizeof(gone));
 assert(!s.cmd_map[0]);
 /* The same wherever in the ring the entries lie, around its end too. */
 for(int i=0;i<64;i++) {
  tx_rptr=tx_wptr;
  assert(SEND(low)==-ETIMEDOUT);behind=tx_wptr;
  assert(RING(8,8,low));
  OTHER();
  assert(RING(8,8,low));
  tx_rptr=behind;assert(tx_rptr!=tx_wptr && !RING(8,8,low));
  tx_rptr=tx_wptr;assert(!RING(8,8,low));
  afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&gone,sizeof(gone));
  assert(!s.cmd_map[0]);
 }
 /* With both levels unread, only the one queued last is the port's: an edge is never swallowed. */
 tx_rptr=tx_wptr;
 assert(SEND(low)==-ETIMEDOUT && RING(8,8,low) && !RING(8,8,high));
 assert(SEND(high)==-ETIMEDOUT && s.cmd_map[0]==3 && RING(8,8,high) && !RING(8,8,low));
 assert(SEND(low)==-ETIMEDOUT && s.cmd_map[0]==7 && RING(8,8,low) && !RING(8,8,high));
 /* The last one is answered: the one before it, the other level, is not taken for it. */
 struct epic_cmd answer={0};
 afk_recv_handle_reply(&ep,4,s.cmds[2].tag,&answer,sizeof(answer));
 assert(s.cmd_map[0]==3 && !RING(8,8,low) && !RING(8,8,high));
 for(int i=0;i<2;i++) afk_recv_handle_reply(&ep,4,s.cmds[i].tag,&answer,sizeof(answer));
 assert(!s.cmd_map[0]);
 /* An in-flight command aborted on channel supersede/teardown/unplug returns -ENODEV immediately
  * and keeps its DMA buffers until a late reply releases them via free_on_ack. */
 timeout=0;wire_fail=0;abort_in_flight=true;
 unsigned int before_abort_frees=frees;
 assert(SEND(low)==-ENODEV);
 assert(frees==before_abort_frees && s.cmd_map[0]==1 && s.cmds[0].free_on_ack && !s.cmds[0].completion && !s.cmds[0].aborted);
 afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&answer,sizeof(answer));
 assert(!s.cmd_map[0] && frees==before_abort_frees+2);
 /* On ext26, an aborted command keeps its DMA buffers pinned (free_on_ack=false), but a matching
  * reply still releases the command slot so 16+ aborts never exhaust cmd_map with -ENOSPC. */
 dcp.ext26=true;
 before_abort_frees=frees;
 for(int i=0;i<MAX_PENDING_CMDS+1;i++) {
  abort_in_flight=true;
  assert(SEND(low)==-ENODEV);
  assert(!dcp.crashed && frees==before_abort_frees && s.cmd_map[0]==1 && !s.cmds[0].free_on_ack && !s.cmds[0].completion);
  void *kept_tx=s.cmds[0].txbuf,*kept_rx=s.cmds[0].rxbuf;
  afk_recv_handle_reply(&ep,4,s.cmds[0].tag,&answer,sizeof(answer));
  assert(!s.cmd_map[0] && frees==before_abort_frees);
  /* Release mock backing allocations after verifying dma_free_coherent was not called. */
  free(kept_tx);free(kept_rx);
 }
 /* If an aborted ext26 command receives a matching reply and its slot is recycled before the
  * original sender returns from transport, the original sender must not overwrite the new
  * occupant's tx_end metadata. */
 abort_in_flight=true;abort_reply_recycle=true;
 u64 pub_before_recycle=ep.tx_published;
 assert(SEND(low)==-ENODEV);
 assert(s.cmd_map[0]==1 && s.cmds[0].tag==recycled_new_tag);
 assert(recycled_new_tx_end>pub_before_recycle && s.cmds[0].tx_end==recycled_new_tx_end);
 free(recycled_old_tx);free(recycled_old_rx);
 void *s2_tx=s.cmds[0].txbuf,*s2_rx=s.cmds[0].rxbuf;
 afk_recv_handle_reply(&ep,4,recycled_new_tag,&answer,sizeof(answer));
 assert(!s.cmd_map[0]);
 free(s2_tx);free(s2_rx);
 dcp.crashed=false;
 dcp.ext26=false;
 /* Same slot-recycle protection on non-ext26 (where free_on_ack frees both DMA and slot). */
 before_abort_frees=frees;
 abort_in_flight=true;abort_reply_recycle=true;
 pub_before_recycle=ep.tx_published;
 assert(SEND(low)==-ENODEV);
 assert(frees==before_abort_frees+2 && s.cmd_map[0]==1 && s.cmds[0].tag==recycled_new_tag);
 assert(recycled_new_tx_end>pub_before_recycle && s.cmds[0].tx_end==recycled_new_tx_end);
 afk_recv_handle_reply(&ep,4,recycled_new_tag,&answer,sizeof(answer));
 assert(!s.cmd_map[0] && frees==before_abort_frees+4);
 /* Legacy TX accepts non-power-of-two strides; AFKv2 still requires power-of-two. */
 u8 npot_ring_buf[0xc00]={0},npot_large[0x90]={0};
 ep.wire_v2=false;ep.inline_v2=false;raw_doorbell_mode=true;
 ep.txbfr.buf=npot_ring_buf;ep.txbfr.bufsz=sizeof(npot_ring_buf);ep.txbfr.stride=0xc0;
 tx_rptr=0;tx_wptr=0;
 assert(!afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,note,sizeof(note)));
 assert(tx_wptr==0xc0);
 /* One stride into a non-power-of-two ring must not fail alignment with -EPROTO. */
 assert(!afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,note,sizeof(note)));
 assert(tx_wptr==0x180);
 /* Full wrap around end of ring reaches the space check (-ENOMEM), then succeeds when room opens. */
 tx_rptr=0xc0;tx_wptr=0xb40;
 assert(afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,npot_large,sizeof(npot_large))==-ENOMEM);
 assert(tx_wptr==0xb40);
 tx_rptr=0x240;tx_wptr=0xb40;
 assert(!afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,npot_large,sizeof(npot_large)));
 assert(tx_wptr==0x180);
 /* Exact end-of-ring entry wraps wptr back to 0. */
 tx_rptr=0x180;tx_wptr=0xb40;
 assert(!afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,note,sizeof(note)));
 assert(tx_wptr==0);
 /* Misaligned pointers and zero stride still fail with -EPROTO. */
 tx_rptr=0x40;tx_wptr=0;
 assert(afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,note,sizeof(note))==-EPROTO);
 tx_rptr=0;tx_wptr=0x80;
 assert(afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,note,sizeof(note))==-EPROTO);
 ep.txbfr.stride=0;tx_rptr=0;tx_wptr=0;
 assert(afk_send_epic(&ep,5,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,1,note,sizeof(note))==-EPROTO);
 /* AFKv2 keeps its power-of-two stride constraint. */
 ep.wire_v2=true;ep.txbfr.stride=0xc0;tx_rptr=0xc0;tx_wptr=0xc0;
 assert(afk_send_epic(&ep,4,0,EPIC_TYPE_NOTIFY,EPIC_CAT_REPORT,AFKV2_OPEN,NULL,0)==-EPROTO);
 puts("PASS: legacy non-power-of-two TX stride alignment accepted and AFKv2 power-of-two constraint preserved");
 puts("PASS: the repeat of an unread call rings again and takes no second slot");
 puts("PASS: extracted production sender, transport boundary lock assertions, overflow injection, failed doorbell after publication, tickets, gate and ext26 budget");
}
'''
def struct(name):
    match = re.search(r"^struct " + name + r" \{\n.*?^\};\n", source, re.M | re.S)
    if not match:
        raise RuntimeError("production struct " + name + " not found")
    return match.group(0) + "\n"


bodies = [function(r"static void afk_ticket_set", "ticket record"),
          function(r"static enum afk_ticket_state\nafk_late_ticket_state", "late ticket validator"),
          function(r"static bool afk_send_may_sleep", "sleepability check"),
          function(r"static int afk_tx_failed_under_tx_lock", "TX failure check"),
          function(r"static int afk_tx_admit_locked", "TX admission check"),
          function(r"static int afk_send_raw_locked", "locked doorbell helper"),
          function(r"static int afk_send_ret", "doorbell helper"),
          function(r"static void afk_send", "control doorbell"),
          function(r"static void afk_tx_published_locked", "TX publish count"),
          function(r"static int afk_epic_publish_locked", "EPIC ring writer"),
          function(r"static int afk_epic_ring", "EPIC doorbell"),
          function(r"static int afk_send_epic_token", "EPIC ring sender"),
          function(r"int afk_send_epic", "EPIC sender"),
          function(r"static u32 afk_compact_next_status", "compact status allocator"),
          function(r"static u16 afk_command_tag", "interface tag allocator"),
          struct("afk_unread_doorbell"),
          function(r"static int afk_ring_unread", "unread doorbell"),
          function(r"bool afk_service_call_ring_unread", "unread call check"),
          struct("afk_command_send").replace("struct completion *completion;", "int *completion;"),
          function(r"static int afk_command_enqueue", "command queueing"),
          function(r"static int afk_send_command_common", "command sender"),
          function(r"static int afk_send_command_timeout_len", "length-aware sender"),
          function(r"static int afk_send_command_ticket", "ticketed sender"),
          function(r"int afk_send_command_with_reply_len", "legacy reply-length sender"),
          function(r"static void afk_recv_handle_reply", "reply completer")]
ticket = re.sub(r"^#include.*\n", "", pathlib.Path(sys.argv[1]).with_name("afk-ticket.h").read_text(), flags=re.M)
prefix = prefix.replace("@@RING_HELPERS@@",
                        header_inline("afk_ring_advance") +
                        header_inline("afk_ring_tx_has_space") +
                        header_inline("afk_ring_ptrs_valid"))
prefix = prefix.replace("/* AFK_TICKET */", ticket)
pathlib.Path(sys.argv[2]).write_text(prefix + "".join(bodies) + suffix)
