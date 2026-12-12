#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check QSPIMC opcode admission and bounded NVRAM write sequences."""
from pathlib import Path
import argparse
import contextlib
import json
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def function(source, signature):
    start = source.index(signature)
    brace = source.index('{', start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end] + '\n'


PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <stddef.h>
typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64;
#define SZ_2M 0x200000
#define SZ_8M 0x800000
#define EOPNOTSUPP 95
#define GFP_KERNEL 0
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define min_t(t,a,b) ((t)(a)<(t)(b)?(t)(a):(t)(b))
#define SPI_MEM_DATA_IN 1
#define SPI_MEM_DATA_OUT 2
#define SPI_MEM_NO_DATA 0
#define APPLE_QSPI_MAX_DATA 4096
#define SPI_MEM_OP_CMD(o,w) { .opcode=o,.nbytes=1,.buswidth=w }
#define SPI_MEM_OP_ADDR(n,a,w) { .val=a,.nbytes=n,.buswidth=w }
#define SPI_MEM_OP_NO_ADDR {0}
#define SPI_MEM_OP_NO_DUMMY {0}
#define SPI_MEM_OP_DUMMY(n,w) { .nbytes=n,.buswidth=w }
#define get_unaligned_le32(p) ((u32)((const u8*)(p))[0]|(u32)((const u8*)(p))[1]<<8|(u32)((const u8*)(p))[2]<<16|(u32)((const u8*)(p))[3]<<24)
static int info_count;
#define dev_info(device,...) (info_count++)
#define SPI_MEM_OP_DATA_IN(n,b,w) { .nbytes=n,.buf.in=b,.buswidth=w,.dir=SPI_MEM_DATA_IN }
#define SPI_MEM_OP_NO_DATA {0}
#define SPI_MEM_OP(c,a,d,v) { .cmd=c,.addr=a,.dummy=d,.data=v }
static void discard_log(const char *format,...){(void)format;}
#define dev_err(device,...) discard_log(__VA_ARGS__)
#define dev_warn_ratelimited(device,...) discard_log(__VA_ARGS__)
#define mutex_lock(p) assert(!(*(p))++)
#define mutex_unlock(p) assert((*(p))-- == 1)
#define msecs_to_jiffies(x) (x)
#define time_after_eq(a,b) ((long)((a)-(b))>=0)
#define usleep_range(a,b) ((void)(a),(void)(b),jiffies+=100)
static unsigned long jiffies;
static bool runtime_ready, write_fault_latched, read_only=true;
static int apple_qspi_policy_lock;
struct kernel_param { void *arg; };
struct list_head { struct list_head *next, *prev; };
#define LIST_HEAD(n) struct list_head n = { &(n), &(n) }
static void INIT_LIST_HEAD(struct list_head *l){l->next=l->prev=l;}
static void list_add(struct list_head *n,struct list_head *h){n->next=h->next;n->prev=h;h->next->prev=n;h->next=n;}
#define container_of(p,t,m) ((t*)((char*)(p)-offsetof(t,m)))
#define list_for_each_entry(pos,head,member) for(pos=container_of((head)->next,typeof(*pos),member);&pos->member!=(head);pos=container_of(pos->member.next,typeof(*pos),member))
static LIST_HEAD(apple_qspi_writers);
static int apple_qspi_hold_writers(bool hold);
static int kstrtobool(const char*s,bool*v){if(!strcmp(s,"Y"))*v=true;else if(!strcmp(s,"N"))*v=false;else return -EINVAL;return 0;}
static int param_get_bool(char*b,const struct kernel_param*p){b[0]=*(bool*)p->arg?'Y':'N';return 1;}
struct apple_qspi {
 bool nvram_policy, nvram_write_candidate, write_fault, nvram_window;
 int qualified; const char *qualify_denial;
 u64 window_start, window_end, write_start, write_end;
 int irq;
 struct list_head writer; struct device *dev; bool runtime_pm, power_held;
};
/* The flash model admits only the window, which the controls set. */
static struct apple_qspi q;
struct spi_controller;
struct device { struct device *parent; struct spi_controller *controller; };
struct spi_controller { struct apple_qspi *q; bool auto_runtime_pm; struct device dev; };
struct spi_device { struct spi_controller *controller; unsigned int cs; int dev; };
struct spi_mem { struct spi_device *spi; };
struct spi_mem_op {
 struct { unsigned int opcode,nbytes,buswidth,dtr; } cmd;
 struct { unsigned int nbytes,buswidth,dtr; u64 val; } addr;
 struct { unsigned int nbytes,buswidth,dtr; } dummy;
 struct { unsigned int nbytes,buswidth,dtr,ecc,swap16,dir; union {const void*out;void*in;}buf; } data;
 unsigned int max_freq;
};
struct apple_qspi_op_shape {u8 width,shared_count,multi_count,turnaround;};
static struct apple_qspi *spi_controller_get_devdata(struct spi_controller*c){return c->q;}
static unsigned int spi_get_chipselect(struct spi_device*s,int i){return s->cs;}
static bool spi_get_csgpiod(struct spi_device*s,int i){return false;}
static bool spi_mem_default_supports_op(struct spi_mem*m,const struct spi_mem_op*o){return true;}
static bool deny_alloc;
static void *kmalloc(size_t n,int flags){return deny_alloc?NULL:malloc(n);}
#define kfree free
static void *memchr_inv(const void*p,int c,size_t n){const u8*b=p;for(size_t i=0;i<n;i++)if(b[i]!=(u8)c)return (void*)(b+i);return NULL;}
static u8 flash[0x800000], sr[3], jedec[3]={0xef,0x65,0x17};
/* The SFDP space: header, the basic table's header, and at 0x30 its first two DWORDs. */
static u8 sfdp[0x40];static unsigned int sfdp_reads;
static void sfdp_set(u32 dword2){
 memset(sfdp,0xff,sizeof(sfdp));memcpy(sfdp,"SFDP",4);sfdp[4]=6;sfdp[5]=1;sfdp[6]=0;sfdp[7]=0xff;
 sfdp[8]=0;sfdp[9]=6;sfdp[10]=1;sfdp[11]=16;sfdp[12]=0x30;sfdp[13]=0;sfdp[14]=0;sfdp[15]=0xff;
 sfdp[0x30]=0xe5;sfdp[0x31]=0x20;sfdp[0x32]=0xf1;sfdp[0x33]=0xff;
 sfdp[0x34]=dword2;sfdp[0x35]=dword2>>8;sfdp[0x36]=dword2>>16;sfdp[0x37]=dword2>>24;
}
/* A v3 NVRAM store header at the start of a bank. */
static void store_at(u64 at){memset(flash+at,0,24);memcpy(flash+at,"3VVN",4);flash[at+5]=0x40;flash[at+14]=1;}
static unsigned int wire[4096],wire_count,fail_opcode;
static bool corrupt_readback,stuck_busy,programmed;
static unsigned int pm_refs,busy_calls,busy_wire;
/* Genpd model: the block gates when idle with no reference held. */
static unsigned int hold_refs,gates,resumes;static bool gated;static struct device *deny_resume;
static int pm_runtime_resume_and_get(struct device*d){
 assert(d);if(d==deny_resume)return -EIO;if(gated){gated=false;resumes++;}hold_refs++;return 0;
}
static int pm_runtime_put_autosuspend(struct device*d){assert(d&&hold_refs);hold_refs--;return 0;}
static void pm_runtime_mark_last_busy(struct device*d){
 assert(d&&pm_refs);busy_calls++;busy_wire=wire_count;
}
static int apple_qspi_transfer_op(struct spi_mem*m,const struct spi_mem_op*o){
 if(m->spi->controller->auto_runtime_pm)assert(pm_refs);
 assert(!gated);
 assert(wire_count<ARRAY_SIZE(wire));wire[wire_count++]=o->cmd.opcode;
 if(o->cmd.opcode==fail_opcode)return -EIO;
 switch(o->cmd.opcode){
 case 0x9f:memcpy(o->data.buf.in,jedec,o->data.nbytes);break;
 case 0x5a:assert(o->addr.nbytes==3&&o->dummy.nbytes==1&&o->addr.val+o->data.nbytes<=sizeof(sfdp));
  memcpy(o->data.buf.in,sfdp+o->addr.val,o->data.nbytes);sfdp_reads++;break;
 case 0x05:*(u8*)o->data.buf.in=sr[0]|(stuck_busy&&programmed?1:0);break;
 case 0x35:assert(jedec[0]!=0xc2);*(u8*)o->data.buf.in=sr[1];break;
 case 0x15:*(u8*)o->data.buf.in=sr[2];break;
 case 0x03:
  assert(o->addr.val+o->data.nbytes<=sizeof(flash));
  memcpy(o->data.buf.in,flash+o->addr.val,o->data.nbytes);
  if(corrupt_readback&&programmed)((u8*)o->data.buf.in)[0]^=1;
  break;
 case 0x06:assert(!(sr[0]&3));sr[0]|=2;break;
 case 0x04:sr[0]&=~2;break;
 case 0x02:
  assert(sr[0]&2);assert(o->addr.val>=q.window_start&&o->addr.val+o->data.nbytes<=q.window_end);
  for(unsigned int i=0;i<o->data.nbytes;i++)flash[o->addr.val+i]&=((const u8*)o->data.buf.out)[i];
  sr[0]&=~2;programmed=true;break;
 case 0x20:assert(sr[0]&2);assert(o->addr.val>=q.window_start&&o->addr.val+4096<=q.window_end);
  memset(flash+o->addr.val,0xff,4096);sr[0]&=~2;programmed=true;break;
 default:assert(!"forbidden opcode reached the wire");
 }return 0;
}
'''

CONTROLS = r'''
static struct apple_qspi q;
static struct spi_controller ctl={&q};
static struct device parent;
static struct spi_device spi={&ctl};
static struct spi_mem mem={&spi};
static struct kernel_param parameter={&read_only};
static void reset(void){
 memset(flash,0xff,sizeof(flash));memset(sr,0,sizeof(sr));q=(struct apple_qspi){.nvram_policy=true,.nvram_write_candidate=true,.window_start=0x700000,.window_end=0x800000,.write_start=0x700000,.write_end=0x800000,.qualified=1};sfdp_set(0x03ffffff);sfdp_reads=0;info_count=0;
 read_only=true;runtime_ready=false;write_fault_latched=false;wire_count=0;fail_opcode=0;spi.cs=0;
 corrupt_readback=false;stuck_busy=false;programmed=false;deny_alloc=false;jiffies=0;
 jedec[0]=0xef;jedec[1]=0x65;jedec[2]=0x17;
 ctl.auto_runtime_pm=false;ctl.dev.parent=&parent;
 pm_refs=busy_calls=busy_wire=0;
 INIT_LIST_HEAD(&apple_qspi_writers);hold_refs=gates=resumes=0;gated=false;deny_resume=NULL;
}
/* spi-mem: one runtime reference per operation, then an idle gap past the
 * autosuspend delay, in which the block gates unless something holds it. */
static int spimem(struct spi_mem_op*o){
 int r;if(gated){gated=false;resumes++;}pm_refs++;r=apple_qspi_mem_exec_op(&mem,o);pm_refs--;
 if(!hold_refs){gated=true;gates++;}return r;
}
static void writer(struct apple_qspi*w,struct device*d){
 w->dev=d;w->runtime_pm=true;list_add(&w->writer,&apple_qspi_writers);
}
/* A window already qualified with nothing protected, unless a test clears q.qualified. */
static void window(u64 start,u64 end){q.window_start=q.write_start=start;q.window_end=q.write_end=end;}
static struct spi_mem_op program(u64 addr,unsigned int n,const u8*b){
 struct spi_mem_op o=SPI_MEM_OP(SPI_MEM_OP_CMD(0x02,1),SPI_MEM_OP_ADDR(3,addr,1),SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_NO_DATA);
 o.data.nbytes=n;o.data.dir=SPI_MEM_DATA_OUT;o.data.buswidth=1;o.data.buf.out=b;return o;
}
static void arm(void){runtime_ready=true;assert(!apple_qspi_set_read_only("N",&parameter));}
static bool sent(unsigned int o){for(unsigned int i=0;i<wire_count;i++)if(wire[i]==o)return true;return false;}
static void denied(struct spi_mem_op o){wire_count=0;assert(apple_qspi_exec_op(&mem,&o)<0);assert(!wire_count);}
int main(void){
 const u8 known[][3]={{0xef,0x65,0x17},{0xc2,0x2b,0x27},{0xef,0x65,0x15},{0xc8,0x83,0x15},{0xc8,0x83,0x17},{0xef,0x65,0x14}};
 const u32 sizes[]={0x800000,0x800000,0x200000,0x200000,0x800000,0x100000};
 const u32 sfdp_sizes[]={0x800000,0x800000,0x200000,0x200000,0x800000,0x200000};
 const u8 tolerated[]={0,0,0x1c,0x1c,0,0};
 for(unsigned int i=0;i<ARRAY_SIZE(known);i++){
  const struct apple_qspi_part *part=apple_qspi_find_part(known[i]);
  assert(part&&part->size==sizes[i]&&apple_qspi_part_sfdp_size(part)==sfdp_sizes[i]&&part->bp_ok==tolerated[i]);
 }
 const u8 unknown[][3]={{0xef,0x65,0x13},{0xef,0x65,0x16},{0xef,0x65,0x18},{0xc2,0x2b,0x28},{0xc8,0x60,0x15},{0xef,0x40,0x17},{0,0,0},{0xff,0xff,0xff}};
 for(unsigned int i=0;i<ARRAY_SIZE(unknown);i++)assert(!apple_qspi_find_part(unknown[i]));
 puts("PASS part table: W25Q64, Macronix 2B27, W25Q16, GD25UF16E, GD25UF64E and W25Q80 with their size, SFDP size and tolerated BP bits; other IDs refused");
 u8 data[256];memset(data,0x55,sizeof(data));reset();
 struct spi_mem_op wren=SPI_MEM_OP(SPI_MEM_OP_CMD(0x06,1),SPI_MEM_OP_NO_ADDR,SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_NO_DATA);
 /* T8140 (J700) shares the verified policy at its DT nvram window; its data
  * reads pass without the opt-in. This synthetic window shares the flash
  * model's range; KUnit covers the J700 partition's exact bounds. */
 q.nvram_window=true;
 u8 rdbuf[4];struct spi_mem_op t8140_read=SPI_MEM_OP(SPI_MEM_OP_CMD(0x03,1),SPI_MEM_OP_ADDR(3,0x10,1),SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_DATA_IN(4,rdbuf,1));
 assert(!apple_qspi_mem_exec_op(&mem,&t8140_read) && wire_count==1);
 wire_count=0;assert(apple_qspi_mem_exec_op(&mem,&wren)==-EACCES && !wire_count);
 memcpy(jedec,(u8[]){0xef,0x65,0x15},3);window(0x24000,0x1f4000);
 struct spi_mem_op window_program=program(0x24000,256,data);
 assert(apple_qspi_mem_exec_op(&mem,&window_program)==-EACCES && !wire_count);
 arm();sr[0]=4;
 assert(!apple_qspi_mem_exec_op(&mem,&wren) && !wire_count);
 assert(!apple_qspi_mem_exec_op(&mem,&window_program) && sent(0x02) && sr[0]==4);
 assert(!memcmp(flash+0x24000,data,256));
 const u64 outside_window[]={0,0x23fff,0x1f4000,0x100024000ULL};
 for(unsigned int i=0;i<ARRAY_SIZE(outside_window);i++)denied(program(outside_window[i],1,data));
 struct spi_mem_op status_write=wren;status_write.cmd.opcode=0x01;denied(status_write);
 window(0,0);denied(program(0x24000,1,data));
 /* A partition past the end of a 2 MiB part would wrap around into it. */
 window(0x700000,0x800000);sr[0]=0;wire_count=0;
 window_program=program(0x700100,1,data);
 assert(apple_qspi_exec_op(&mem,&window_program)==-ENODEV&&!sent(0x06));
 window(0x1f0000,0x201000);wire_count=0;
 window_program=program(0x1f0000,1,data);
 assert(apple_qspi_exec_op(&mem,&window_program)==-ENODEV&&!sent(0x06));
 /* W25Q64 tolerates no BP bits. */
 memcpy(jedec,(u8[]){0xef,0x65,0x17},3);window(0x700000,0x800000);sr[0]=4;wire_count=0;
 window_program=program(0x700100,1,data);
 assert(apple_qspi_exec_op(&mem,&window_program)==-EACCES&&!sent(0x06));
 puts("PASS T8140 read pass-through, opt-in, verified programs, BP bits the part tolerates, partition within the part, rejected control writes and empty partition");
 reset();
 assert(apple_qspi_mem_exec_op(&mem,&wren)==-EACCES && !wire_count);
 arm();
 assert(!apple_qspi_mem_exec_op(&mem,&wren) && !wire_count && !sr[0]);
 reset();
 assert(apple_qspi_set_read_only("N",&parameter)==-EPERM&&read_only);
 struct spi_mem_op o=program(0x700000,256,data);denied(o);
 u8 id[3];struct spi_mem_op rd=SPI_MEM_OP(SPI_MEM_OP_CMD(0x9f,1),SPI_MEM_OP_NO_ADDR,SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_DATA_IN(3,id,1));
 assert(!apple_qspi_exec_op(&mem,&rd)&&!memcmp(id,jedec,3));
 arm();wire_count=0;assert(!apple_qspi_exec_op(&mem,&o));
 assert(wire_count==14&&wire[0]==0x9f&&wire[4]==0x03&&wire[5]==0x06&&wire[7]==0x02&&wire[9]==0x04&&wire[13]==0x03);
 assert(!memcmp(flash+0x700000,data,256)&&!sr[0]);
 wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&!sent(0x06)&&!sent(0x02));
 memset(data,0xff,sizeof(data));wire_count=0;assert(apple_qspi_exec_op(&mem,&o)==-EINVAL&&!sent(0x06));
 reset();arm();memset(data,0x55,sizeof(data));
 const u64 bad[]={0,0x6fffff,0x800000,0x100700000ULL,UINT64_MAX};
 for(unsigned int i=0;i<ARRAY_SIZE(bad);i++)denied(program(bad[i],1,data));
 denied(program(0x7fffff,2,data));denied(program(0x7000ff,2,data));denied(program(0x700000,257,data));denied(program(0x700000,0,data));
 o=program(0x700000,1,data);o.addr.nbytes=4;denied(o);o=program(0x700000,1,data);o.data.buswidth=4;denied(o);
 o=program(0x700000,1,data);o.dummy.nbytes=1;o.dummy.buswidth=1;denied(o);o=program(0x700000,1,data);spi.cs=1;denied(o);spi.cs=0;
 q.nvram_write_candidate=false;denied(o);q.nvram_write_candidate=true;
 for(unsigned int c=0;c<256;c++){
  if(c==2||c==4||c==6||c==0x20)continue;
  struct spi_mem_op cmd=SPI_MEM_OP(SPI_MEM_OP_CMD(c,1),SPI_MEM_OP_NO_ADDR,SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_NO_DATA);denied(cmd);
 }
 for(unsigned int c=2;c<=0x20;c+=0x1e){struct spi_mem_op cmd=SPI_MEM_OP(SPI_MEM_OP_CMD(c,1),SPI_MEM_OP_NO_ADDR,SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_NO_DATA);denied(cmd);}
 for(unsigned int c=4;c<=6;c+=2){struct spi_mem_op cmd=SPI_MEM_OP(SPI_MEM_OP_CMD(c,1),SPI_MEM_OP_NO_ADDR,SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_NO_DATA);wire_count=0;assert(!apple_qspi_exec_op(&mem,&cmd)&&!wire_count);}
 for(unsigned int i=0;i<3;i++){
  reset();arm();sr[i]=i==0?4:i==1?0x40:4;wire_count=0;o=program(0x700000,1,data);
  assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06));
 }
 reset();arm();jedec[2]^=1;o=program(0x700000,1,data);assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06));
 reset();arm();deny_alloc=true;assert(apple_qspi_exec_op(&mem,&o)==-ENOMEM&&!wire_count);
 reset();arm();memset(flash+0x7ff000,0,4096);
 struct spi_mem_op erase=SPI_MEM_OP(SPI_MEM_OP_CMD(0x20,1),SPI_MEM_OP_ADDR(3,0x7ff000,1),SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_NO_DATA);
 assert(!apple_qspi_exec_op(&mem,&erase));for(unsigned int i=0;i<4096;i++)assert(flash[0x7ff000+i]==0xff);
 erase.addr.val=0x7ff001;denied(erase);erase.addr.val=0x800000;denied(erase);erase.addr.val=0x6ff000;denied(erase);
 for(unsigned int fault=0;fault<4;fault++){
  reset();arm();o=program(0x700000,1,data);
  if(!fault)fail_opcode=0x06;else if(fault==1)fail_opcode=0x02;else if(fault==2)corrupt_readback=true;else stuck_busy=true;
  assert(apple_qspi_exec_op(&mem,&o)<0&&read_only&&q.write_fault&&write_fault_latched);
  assert(sent(0x04)&&apple_qspi_set_read_only("N",&parameter)==-EPERM);denied(o);
 }
 puts("PASS read-only startup, exact opcode/range/page/erase admission, WREN ordering, readback and fault latch");
 /* J616s Macronix part: 35h (EQIO there) never reaches the wire. */
 reset();jedec[0]=0xc2;jedec[1]=0x2b;jedec[2]=0x27;arm();memset(data,0x55,sizeof(data));
 o=program(0x700000,256,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02)&&!sent(0x35)&&sent(0x15));
 assert(!memcmp(flash+0x700000,data,256)&&!sr[0]);
 erase.addr.val=0x701000;
 wire_count=0;assert(!apple_qspi_exec_op(&mem,&erase)&&sent(0x20)&&!sent(0x35));
 struct spi_mem_op rdcr2=SPI_MEM_OP(SPI_MEM_OP_CMD(0x35,1),SPI_MEM_OP_NO_ADDR,SPI_MEM_OP_NO_DUMMY,SPI_MEM_OP_DATA_IN(1,id,1));
 wire_count=0;assert(apple_qspi_exec_op(&mem,&rdcr2)<0&&!sent(0x35));
 for(unsigned int bp=0x04;bp<=0x20;bp<<=1){reset();jedec[0]=0xc2;jedec[1]=0x2b;jedec[2]=0x27;arm();
  sr[0]=bp;wire_count=0;o=program(0x700000,1,data);assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&!sent(0x35));}
 reset();jedec[0]=0xc2;jedec[1]=0x2b;jedec[2]=0x28;arm();wire_count=0;o=program(0x700000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06));
 puts("PASS Macronix J616s part: no 35h on the wire, SR/CR checks, BP0-BP3 refusal and other Macronix IDs refused");
 /* The W25Q64 some J616s read: 35h is its SR2 read. */
 reset();arm();memset(data,0x55,sizeof(data));
 o=program(0x700000,256,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02)&&sent(0x35));
 assert(!memcmp(flash+0x700000,data,256)&&!sr[0]);
 wire_count=0;assert(!apple_qspi_exec_op(&mem,&rdcr2)&&sent(0x35));
 /* The Winbond protection checks. */
 sr[1]=0x40;wire_count=0;o=program(0x700100,1,data);assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06));
 sr[1]=0;jedec[2]^=1;wire_count=0;assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06));
 /* A bus that reads zeroes or ones has no part. */
 reset();memset(jedec,0,3);arm();wire_count=0;o=program(0x700000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06));
 reset();memset(jedec,0xff,3);arm();wire_count=0;o=program(0x700000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06));
 puts("PASS W25Q64 part: admitted with SR2 read and checks; a nearby ID and empty buses refused");
 /* J700 GD25UF16E part: GigaDevice checks, in the J700's partition. */
 const u8 w25q16[3]={0xef,0x65,0x15},gd25uf16e[3]={0xc8,0x83,0x15};
 reset();memcpy(jedec,gd25uf16e,3);window(0x24000,0x1f4000);arm();
 memset(data,0x55,sizeof(data));sr[0]=0x04;sr[1]=0x02;
 o=program(0x24000,256,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02)&&sent(0x35)&&sent(0x15));
 assert(!memcmp(flash+0x24000,data,256)&&sr[0]==0x04&&sr[1]==0x02);
 erase.addr.val=0x25000;memset(flash+0x25000,0,4096);
 wire_count=0;assert(!apple_qspi_exec_op(&mem,&erase)&&sent(0x20));
 for(unsigned int i=0;i<4096;i++)assert(flash[0x25000+i]==0xff);
 wire_count=0;assert(!apple_qspi_exec_op(&mem,&rdcr2)&&sent(0x35));
 /* SRP0, SRP1, LB1-LB3 and the SR3 drive, dummy and low-power bits stay as found. */
 sr[0]=0x84;sr[1]=0x3b;sr[2]=0x67;o=program(0x24200,1,data);wire_count=0;
 assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02)&&flash[0x24200]==0x55);
 /* Refused before WREN: WIP, WEL, BP3, BP4, CMP, SUS1 and SUS2. */
 const u8 gd_refused[][3]={{0x01,0x02,0},{0x02,0x02,0},{0x24,0x02,0},{0x44,0x02,0},
  {0x04,0x42,0},{0x04,0x82,0},{0x04,0x06,0}};
 for(unsigned int i=0;i<ARRAY_SIZE(gd_refused);i++){
  reset();memcpy(jedec,gd25uf16e,3);window(0x24000,0x1f4000);arm();
  memcpy(sr,gd_refused[i],3);wire_count=0;o=program(0x24000,1,data);
  assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&!sent(0x02));
 }
 /* The same SR1 bit 5 is Winbond TB, left as found on the W25Q16. */
 reset();memcpy(jedec,w25q16,3);window(0x24000,0x1f4000);arm();
 sr[0]=0x24;wire_count=0;o=program(0x24000,1,data);assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 /* Other GigaDevice IDs stay refused. */
 reset();memcpy(jedec,gd25uf16e,3);jedec[1]=0x60;window(0x24000,0x1f4000);arm();
 wire_count=0;o=program(0x24000,1,data);assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06));
 puts("PASS GD25UF16E J700 part: GigaDevice SR1/SR2/SR3 checks; WIP, WEL, BP3, BP4, CMP, SUS1, SUS2 and other IDs refused");
 /* J775D GD25UF64E part: GigaDevice checks in its 12-bank partition, as its loader leaves the status. */
 const u8 gd25uf64e[3]={0xc8,0x83,0x17};
 reset();memcpy(jedec,gd25uf64e,3);window(0x700000,0x7c0000);arm();
 memset(data,0x55,sizeof(data));sr[0]=0x00;sr[1]=0x02;sr[2]=0x20;
 o=program(0x700000,256,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02)&&sent(0x35)&&sent(0x15));
 assert(!memcmp(flash+0x700000,data,256)&&sr[0]==0x00&&sr[1]==0x02&&sr[2]==0x20);
 erase.addr.val=0x7bf000;memset(flash+0x7bf000,0,4096);
 wire_count=0;assert(!apple_qspi_exec_op(&mem,&erase)&&sent(0x20));
 for(unsigned int i=0;i<4096;i++)assert(flash[0x7bf000+i]==0xff);
 /* The part tolerates no BP bits: BP0 is refused before WREN. */
 reset();memcpy(jedec,gd25uf64e,3);window(0x700000,0x7c0000);arm();
 sr[0]=0x04;sr[1]=0x02;sr[2]=0x20;wire_count=0;o=program(0x700000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&!sent(0x02));
 /* First-write qualification on the J775D 12-bank GD25UF64E window (SFDP + bank header). */
 reset();q.qualified=0;memcpy(jedec,gd25uf64e,3);window(0x700000,0x7c0000);
 store_at(0x710000);arm();memset(data,0x55,sizeof(data));
 sr[0]=0x00;sr[1]=0x02;sr[2]=0x20;wire_count=0;o=program(0x700000,256,data);
 assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x5a)&&sent(0x02)&&q.qualified);
 puts("PASS GD25UF64E J775D part: GigaDevice SR1/SR2/SR3 checks with SR1 0x00, SR2 0x02, SR3 0x20; qualify and BP0 refusal");
 /* J873g W25Q80 part: 1 MiB die (wraps at 0x100000), factory SFDP 0x00ffffff (2 MiB), 13-bank window. */
 const u8 w25q80[3]={0xef,0x65,0x14};
 reset();q.qualified=0;memcpy(jedec,w25q80,3);sfdp_set(0x00ffffff);window(0x24000,0xf4000);
 store_at(0x34000);arm();memset(data,0x55,sizeof(data));
 sr[0]=0x00;sr[1]=0x02;sr[2]=0x20;wire_count=0;o=program(0x24000,256,data);
 assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x5a)&&sent(0x02)&&q.qualified);
 assert(!memcmp(flash+0x24000,data,256));
 /* BP0 is refused on W25Q80 (no BP bits tolerated). */
 reset();memcpy(jedec,w25q80,3);sfdp_set(0x00ffffff);window(0x24000,0xf4000);arm();
 sr[0]=0x04;sr[1]=0x02;sr[2]=0x20;wire_count=0;o=program(0x24000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&!sent(0x02));
 /* An oversized 2 MiB window past the 1 MiB physical size is refused before WREN or SFDP. */
 reset();q.qualified=0;memcpy(jedec,w25q80,3);sfdp_set(0x00ffffff);window(0x24000,0x1f4000);
 store_at(0x24000);arm();wire_count=0;o=program(0x24000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06)&&!sent(0x5a));
 /* A mismatched SFDP density is refused. */
 reset();q.qualified=0;memcpy(jedec,w25q80,3);sfdp_set(0x03ffffff);window(0x24000,0xf4000);
 store_at(0x24000);arm();wire_count=0;o=program(0x24000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06)&&q.qualified==-ENODEV&&!strcmp(q.qualify_denial,"part-size"));
 puts("PASS W25Q80 J873g part: 1 MiB physical bound, factory 2 MiB SFDP match, SR1 0x00/SR2 0x02/SR3 0x20, BP0 and oversized window refused");
 /* BP0 protects the top 64 KiB of a 2 MiB part, the J700 window's last 16 KiB: refused before WREN there. */
 reset();memcpy(jedec,w25q16,3);window(0x24000,0x1f4000);arm();sr[0]=0x04;
 wire_count=0;o=program(0x1f0000,1,data);assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06));
 erase.addr.val=0x1f3000;wire_count=0;assert(apple_qspi_exec_op(&mem,&erase)==-EACCES&&!sent(0x06));
 o=program(0x1effff,1,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 sr[0]=0x24;o=program(0x1f0000,1,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 sr[0]=0x24;o=program(0x24000,1,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 /* BP0+BP2: the top 1 MiB; TB+SEC+BP0: the bottom 4 KiB, below the window. */
 reset();memcpy(jedec,w25q16,3);window(0x24000,0x1f4000);arm();sr[0]=0x14;
 o=program(0x100000,1,data);wire_count=0;assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06));
 o=program(0xfffff,1,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 sr[0]=0x64;o=program(0x1f3fff,1,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 puts("PASS block protection decoded against the window: BP0 refuses the J700 window's top 16 KiB, TB moves it below, BP0+BP2 the top half");
 /* The window is checked against the flash once, before its first program or erase, and latched. */
 #define FRESH() do{reset();q.qualified=0;arm();memset(data,0x55,sizeof(data));}while(0)
 FRESH();store_at(0x710000);o=program(0x700000,256,data);wire_count=0;
 assert(!apple_qspi_exec_op(&mem,&o)&&sfdp_reads==2&&q.qualified==1&&info_count==1&&!memcmp(flash+0x700000,data,256));
 o=program(0x700100,1,data);assert(!apple_qspi_exec_op(&mem,&o)&&sfdp_reads==2);
 /* No store in any bank: the partition is not NVRAM. */
 FRESH();o=program(0x700000,1,data);wire_count=0;
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&q.qualified==-EACCES&&!strcmp(q.qualify_denial,"window"));
 store_at(0x710000);wire_count=0;assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&!sent(0x5a));
 /* A bank that is neither a store nor erased (firmware, a half-erased bank). */
 FRESH();store_at(0x710000);flash[0x7a0000]=0;o=program(0x700000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&q.qualified==-EACCES);
 FRESH();store_at(0x710000);flash[0x7f0017]=0xfe;o=program(0x700000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&q.qualified==-EACCES);
 /* A wrong window over firmware, as a stale partition from 0 would be. */
 FRESH();memset(flash,0,0x100000);store_at(0x710000);window(0,0x100000);
 erase.addr.val=0;assert(apple_qspi_exec_op(&mem,&erase)==-EACCES&&!sent(0x06)&&!sent(0x20));
 /* The SFDP density must be the part table's: a 16 Mbit part reading as the W25Q64 ID, no SFDP. */
 FRESH();store_at(0x710000);sfdp_set(0x00ffffff);o=program(0x700000,1,data);
 assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06)&&q.qualified==-ENODEV&&!strcmp(q.qualify_denial,"part-size"));
 FRESH();store_at(0x710000);sfdp_set(0x03ffffff);sfdp[0]='X';
 assert(apple_qspi_exec_op(&mem,&o)==-ENODEV&&!sent(0x06)&&!strcmp(q.qualify_denial,"sfdp"));
 FRESH();store_at(0x710000);sfdp_set(0x80000000|26);
 assert(!apple_qspi_exec_op(&mem,&o)&&q.qualified==1);
 /* The J700 window on a 2 MiB part. */
 FRESH();memcpy(jedec,w25q16,3);sfdp_set(0x00ffffff);window(0x24000,0x1f4000);store_at(0x34000);
 o=program(0x24000,1,data);assert(!apple_qspi_exec_op(&mem,&o)&&q.qualified==1);
 /* Blank where a header would be is not enough: padding or an image from partway into a bank. */
 FRESH();store_at(0x710000);flash[0x7a1234]=0;o=program(0x700000,1,data);wire_count=0;
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&q.qualified==-EACCES&&!strcmp(q.qualify_denial,"window"));
 FRESH();store_at(0x710000);flash[0x7fffff]=0x7f;
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&q.qualified==-EACCES);
 /* BP0 on the J700 at qualification: the window's last bank [0x1e4000, 0x1f4000) is a quarter
  * protected and dropped whole, so a bank erase there cannot stop halfway. */
 FRESH();memcpy(jedec,w25q16,3);sfdp_set(0x00ffffff);window(0x24000,0x1f4000);store_at(0x34000);sr[0]=0x04;
 erase.addr.val=0x1e4000;wire_count=0;
 assert(apple_qspi_exec_op(&mem,&erase)==-EACCES&&!sent(0x06)&&q.qualified==1&&q.write_start==0x24000&&q.write_end==0x1e4000);
 erase.addr.val=0x1ef000;wire_count=0;assert(apple_qspi_exec_op(&mem,&erase)==-EACCES&&!sent(0x06));
 erase.addr.val=0x1e3000;wire_count=0;assert(!apple_qspi_exec_op(&mem,&erase)&&sent(0x20));
 o=program(0x1e3fff,1,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 /* Winbond TB with BP0+BP1: the bottom 256 KiB drops the window's first two banks. */
 FRESH();memcpy(jedec,w25q16,3);sfdp_set(0x00ffffff);window(0x24000,0x1f4000);store_at(0x54000);sr[0]=0x2c;
 o=program(0x43fff,1,data);wire_count=0;
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&q.write_start==0x44000&&q.write_end==0x1f4000);
 o=program(0x44000,1,data);wire_count=0;assert(!apple_qspi_exec_op(&mem,&o)&&sent(0x02));
 /* Protection over all of the window admits nothing, latched. */
 FRESH();memcpy(jedec,w25q16,3);sfdp_set(0x00ffffff);window(0x24000,0x1f4000);store_at(0x34000);sr[0]=0x18;
 o=program(0x1e0000,1,data);wire_count=0;
 assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06)&&q.qualified==-EACCES&&!strcmp(q.qualify_denial,"protected"));
 sr[0]=0;wire_count=0;assert(apple_qspi_exec_op(&mem,&o)==-EACCES&&!sent(0x06));
 puts("PASS banks: an erased bank is blank throughout; banks block protection reaches, even in part, are never written");
 /* The device tree's partition rule. */
 assert(apple_qspi_window_valid(1,2,0,0x700000,0x100000)&&apple_qspi_window_valid(1,2,0,0x24000,0x1d0000));
 assert(!apple_qspi_window_valid(1,2,1,0x700000,0x100000)&&!apple_qspi_window_valid(1,2,0,0x700000,0x101000));
 assert(!apple_qspi_window_valid(2,2,0,0x700000,0x100000)&&!apple_qspi_window_valid(1,3,0,0x700000,0x100000));
 puts("PASS window check: SFDP density, NVRAM bank headers (store, erased, neither), latched refusal, read-only and partial-bank partitions");
 /* Model spi-mem's outer reference. Every private JEDEC/status/WREN,
  * completion poll, WRDI and readback must finish before the idle stamp.
  * Hardware tests must still prove genpd and the actual suspend timer. */
 reset();q.nvram_window=true;ctl.auto_runtime_pm=true;pm_refs=1;
 assert(!apple_qspi_mem_exec_op(&mem,&t8140_read));
 assert(busy_calls==1&&busy_wire==wire_count&&wire_count==1);
 wire_count=0;assert(apple_qspi_mem_exec_op(&mem,&wren)==-EACCES);
 assert(busy_calls==2&&!wire_count);
 arm();o=program(0x700000,256,data);stuck_busy=false;
 assert(!apple_qspi_mem_exec_op(&mem,&o));
 assert(busy_calls==3&&busy_wire==wire_count&&wire[wire_count-1]==0x03);
 wire_count=0;fail_opcode=0x03;
 assert(apple_qspi_mem_exec_op(&mem,&t8140_read)==-EIO);
 assert(busy_calls==4&&busy_wire==wire_count);
 fail_opcode=0x02;o.addr.val=0x700100;
 assert(apple_qspi_mem_exec_op(&mem,&o)==-EIO&&q.write_fault&&read_only);
 assert(busy_calls==5&&busy_wire==wire_count&&wire[wire_count-1]==0x04);
 pm_refs=0;
 reset();assert(!apple_qspi_mem_exec_op(&mem,&t8140_read));assert(!busy_calls);
 puts("PASS runtime-PM idle stamp after read, denied write, full verified program and transfer error; other SoCs unchanged");
 /* Armed writes hold the controller: an erase, an idle gap and the programs
  * that refill the sector all run in one power session. */
 reset();ctl.auto_runtime_pm=true;writer(&q,&parent);gated=true;
 assert(!spimem(&t8140_read)&&gates==1&&resumes==1&&!hold_refs);
 arm();memset(flash+0x701000,0,4096);memset(data,0x55,sizeof(data));erase.addr.val=0x701000;
 assert(!spimem(&erase)&&sent(0x20));
 for(unsigned int i=0;i<16;i++){o=program(0x701000+i*256,256,data);assert(!spimem(&o));}
 assert(gates==1&&resumes==2&&!gated);
 assert(hold_refs==1&&q.power_held);
 for(unsigned int i=0;i<4096;i++)assert(flash[0x701000+i]==0x55);
 assert(!apple_qspi_set_read_only("Y",&parameter)&&read_only&&!hold_refs&&!q.power_held);
 assert(!spimem(&t8140_read)&&gates==2);
 /* Disarming twice or arming again keeps one reference. */
 assert(!apple_qspi_set_read_only("Y",&parameter)&&!hold_refs);
 arm();arm();assert(hold_refs==1);
 /* A latched fault releases it, and the block gates again. */
 fail_opcode=0x02;o=program(0x702000,1,data);
 assert(spimem(&o)==-EIO&&q.write_fault&&read_only&&!hold_refs&&!q.power_held&&gated);
 assert(apple_qspi_set_read_only("N",&parameter)==-EPERM&&!hold_refs);
 /* Arm all or none: one controller that cannot resume keeps both read-only. */
 static struct apple_qspi q2;static struct device parent2;
 reset();q2=(struct apple_qspi){0};ctl.auto_runtime_pm=true;writer(&q,&parent);writer(&q2,&parent2);
 runtime_ready=true;deny_resume=&parent;
 assert(apple_qspi_set_read_only("N",&parameter)==-EIO&&read_only&&!hold_refs&&!q.power_held&&!q2.power_held);
 deny_resume=NULL;arm();assert(hold_refs==2);
 assert(!apple_qspi_set_read_only("Y",&parameter)&&!hold_refs);
 /* A controller without runtime PM takes no reference. */
 reset();writer(&q,&parent);q.runtime_pm=false;arm();assert(!hold_refs&&!q.power_held);
 puts("PASS armed writes hold controller power across erase, idle gaps and programs; disarm, fault and failed resume release it");
 return 0;
}
'''


def run(code, path):
    path.write_text(code)
    command = ['clang', '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra',
                    '-Werror', '-Wno-unused-parameter', '-Wno-unused-function',
                    '-Wno-missing-field-initializers', '-Wno-sign-compare',
                    '-fsanitize=address,undefined',
                    str(path), '-o', str(path.with_suffix(''))]
    path.with_suffix('.command.json').write_text(json.dumps(command) + '\n')
    subprocess.run(command, check=True)
    result = subprocess.run([str(path.with_suffix(''))], capture_output=True, text=True)
    path.with_suffix('.stdout').write_text(result.stdout)
    path.with_suffix('.stderr').write_text(result.stderr)
    path.with_suffix('.exit').write_text(str(result.returncode) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='retain generated C and test binaries')
    args = parser.parse_args()
    if args.output:
        args.output.mkdir(parents=True, exist_ok=True)
    source = (ROOT / 'drivers/spi/spi-apple-qspi.c').read_text()
    policy = (ROOT / 'drivers/spi/spi-apple-qspi-policy.h').read_text()
    signatures = ['static int apple_qspi_set_read_only(', 'static int apple_qspi_get_read_only(',
                  'static bool apple_qspi_opcode_is_read(', 'static int apple_qspi_width_mode(',
                  'static int apple_qspi_shape_op(', 'static bool apple_qspi_supports_op(',
                  'static int apple_qspi_read_register(', 'static int apple_qspi_command(',
                  'static int apple_qspi_read_array(',
                  'static int apple_qspi_hold_power(', 'static int apple_qspi_hold_writers(bool hold)\n{',
                  'static int apple_qspi_status(',
                  'static int apple_qspi_read_sfdp(', 'static int apple_qspi_qualify(',
                  'static int apple_qspi_nvram_modify(', 'static int apple_qspi_exec_op(',
                  'static int apple_qspi_mem_exec_op(']
    code = PREFIX + policy + '\n'.join(function(source, s) for s in signatures) + CONTROLS
    output = contextlib.nullcontext(str(args.output)) if args.output else tempfile.TemporaryDirectory(prefix='qspi-nvram-')
    with output as directory:
        current = run(code, Path(directory) / 'current.c')
        print(current.stdout, end='')
        if current.returncode:
            raise SystemExit(current.stderr)
        for name, old, new in [
            ('part-id', 'return &apple_qspi_parts[i];\n\treturn NULL;', 'return &apple_qspi_parts[i];\n\treturn &apple_qspi_parts[0];'),
            ('part-size', '!part || qspi->window_end > part->size', '!part'),
            ('part-bp', 'before[2], part->bp_ok)', 'before[2], 0x1c)'),
            ('w25q16-size', '{ APPLE_QSPI_JEDEC_W25Q16, 0x200000, 0x1c }', '{ APPLE_QSPI_JEDEC_W25Q16, 0x800000, 0x1c }'),
            ('protected', 'op->addr.val < pe && op->addr.val + len > ps', '0'),
            ('bank-invalid', 'if (state < 0) {', 'if (0) {'),
            ('bank-none', 'if (!stores) {', 'if (stores < 0) {'),
            ('bank-latch', 'qspi->qualified = ret;', '(void)0;'),
            ('bank-blank', 'if (memchr_inv(buf, 0xff, APPLE_QSPI_ERASE_SIZE))', 'if (0)'),
            ('protected-bank', 'op->addr.val < qspi->write_start || op->addr.val + len > qspi->write_end', '0'),
            ('protected-qualify', '!apple_qspi_unprotected_banks(', '0 && !apple_qspi_unprotected_banks('),
            ('sfdp-size', 'apple_qspi_part_sfdp_size(part)) {',
             'apple_qspi_part_sfdp_size(part) && 0) {'),
            ('window-read-only', '!read_only && size &&', 'size &&'),
            ('window-bank', '!(size % APPLE_QSPI_NVRAM_BANK) &&', ''),
            ('range', 'addr >= start &&', 'addr >= 1 &&'),
            ('bp-ok', '!(sr1 & 0x1c & ~bp_ok)', '1'),
            ('mx-bp3', '!(sr & 0x3c & ~bp_ok)', '!(sr & 0x1c & ~bp_ok)'),
            ('mx-eqio', 'opcode = macronix;', 'opcode = winbond;'),
            ('mx-eqio-read', '!ret && id[0] == APPLE_QSPI_MFR_MACRONIX', '0'),
            ('gd-dispatch', 'return apple_qspi_gd_status_allows_write(sr1, sr2, bp_ok);',
             'return apple_qspi_status_allows_write(sr1, sr2, sr3, bp_ok);'),
            ('gd-bp34', '!(sr1 & 0x7c & ~bp_ok)', '!(sr1 & 0x1c & ~bp_ok)'),
            ('gd-sus2', '!(sr2 & 0xc4)', '!(sr2 & 0xc0)'),
            ('gd-cmp', '!(sr2 & 0xc4)', '!(sr2 & 0x84)'),
            ('j700-gd-id', 'APPLE_QSPI_JEDEC_GD25UF16E\t{ 0xc8, 0x83, 0x15 }',
             'APPLE_QSPI_JEDEC_GD25UF16E\t{ 0xc8, 0x83, 0x16 }'),
            ('j775d-gd-id', 'APPLE_QSPI_JEDEC_GD25UF64E\t{ 0xc8, 0x83, 0x17 }',
             'APPLE_QSPI_JEDEC_GD25UF64E\t{ 0xc8, 0x83, 0x18 }'),
            ('j873g-w25q80-id', 'APPLE_QSPI_JEDEC_W25Q80\t\t{ 0xef, 0x65, 0x14 }',
             'APPLE_QSPI_JEDEC_W25Q80\t\t{ 0xef, 0x65, 0x13 }'),
            ('j873g-w25q80-size', '{ APPLE_QSPI_JEDEC_W25Q80, 0x100000, 0, 0x200000 }',
             '{ APPLE_QSPI_JEDEC_W25Q80, 0x200000, 0, 0x200000 }'),
            ('read-only', 'read_only || !qspi->nvram_write_candidate || qspi->write_fault',
             '!qspi->nvram_write_candidate || qspi->write_fault'),
            ('fault-latch', 'write_fault_latched = true;', 'write_fault_latched = false;'),
            ('write-hold', 'ret = apple_qspi_hold_writers(!value);', 'ret = 0;'),
            ('fault-release', 'read_only = true;\n\tapple_qspi_hold_writers(false);', 'read_only = true;'),
            ('arm-all-or-none', '\tif (ret)\n\t\tlist_for_each_entry', '\tif (0)\n\t\tlist_for_each_entry'),
            ('pm-last-busy', 'pm_runtime_mark_last_busy(ctlr->dev.parent);', '(void)ctlr;')]:
            assert old in code
            mutant = run(code.replace(old, new), Path(directory) / (name + '.c'))
            if not mutant.returncode:
                raise SystemExit(name + ' changed-guard control did not fail')
            print('PASS ' + name + ' changed-guard control rejects the write sequence')


if __name__ == '__main__':
    main()
