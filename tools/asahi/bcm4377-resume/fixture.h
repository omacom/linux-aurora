/* SPDX-License-Identifier: GPL-2.0-only */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <assert.h>
#include <stddef.h>
#include <pthread.h>
#define bt_dev_dbg(...) ((void)0)
#define bt_dev_err(...) ((void)0)
#define HCI_DEV_SUSPEND 1
#define HCI_DEV_RESUME 2
#define HCI_UP_INDEX 5
#define dev_dbg(...) ((void)0)
#define dev_err(...) ((void)0)
static unsigned int warnings;
#define dev_warn(...) ((void)warnings++)
#define dev_info(...) ((void)0)
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define HCI_SETUP 1
#define HCI_AUTO_OFF 2
#define HCI_UNREGISTER 4
#define HCI_ACL_HDR_SIZE 4
#define HCI_MAX_ACL_SIZE 1024
#define HCI_USER_CHANNEL 8
#define HCI_RUNNING 16
#define HCI_UP 32
#define HCI_RFKILLED 64
#define HCI_POWERING_DOWN 128
#define GFP_KERNEL 0
#define lockdep_assert_held(p) assert(req_locked)
#define BCM4377_BAR0_SLEEP_CONTROL 0
#define BCM4377_BAR0_SLEEP_CONTROL_QUIESCE 1
#define BCM4377_BAR0_SLEEP_CONTROL_UNQUIESCE 0
#define PCI_COMMAND 0x04
#define PCI_COMMAND_MEMORY 0x02
#define U16_MAX UINT16_MAX
#define U32_MAX UINT32_MAX
#define __iomem
#define bt_dev_info(...) ((void)0)
#define system_freezable_wq 0
#define container_of(p,t,m) ((t*)((char*)(p)-offsetof(t,m)))
#define to_delayed_work(p) container_of(p,struct delayed_work,work)
struct work_struct { int queued; };
struct delayed_work { struct work_struct work; };
typedef struct { unsigned char b[6]; } bdaddr_t;
typedef uint16_t u16;
typedef uint32_t u32;
static const bdaddr_t zero={};
#define BDADDR_ANY (&zero)
static void bacpy(bdaddr_t *a,const bdaddr_t *b) { *a=*b; }
static int bacmp(const bdaddr_t *a,const bdaddr_t *b) { return memcmp(a,b,6); }
struct bcm4377_data;
struct firmware { const unsigned char *data; int size; };
struct hci_dev { struct bcm4377_data *data; unsigned int flags; unsigned short acl_mtu,le_mtu; void *req_workqueue,*workqueue; struct work_struct power_on,cmd_sync_work,cmd_work; struct delayed_work cmd_timer,ncmd_timer,power_off; int req_lock,cmd_cnt,suspend_state,wake_reason,wake_addr_type; bdaddr_t wake_addr; int *req_skb; void (*reset)(struct hci_dev*); bdaddr_t setup_addr,public_addr,bdaddr; };
struct bcm4377_transfer_ring {
	bool enabled;
	pthread_mutex_t lock;
};
struct ring { bool enabled; };
struct pci_dev;
struct device { struct pci_dev *pci; };
struct pci_dev {
	bool state_saved;
	int irq;
	struct device dev;
	void *data;
};
struct bcm4377_hw { unsigned int id; int (*send_calibration)(struct bcm4377_data*); int (*send_ptb)(struct bcm4377_data*,const struct firmware*); };
struct bcm4377_data {
 struct hci_dev *hdev; struct pci_dev *pdev; struct bcm4377_hw *hw;
	bool wake_armed, quiesced, hci_quiesced, unquiesce_pending, dark_held, needs_reset, cal_needed, cal_loaded;
	bool irq_blocked, own_reset, rom_ready, windows_reset, reset_with_pci_lock, power_lost_booting, removing;
	bool setup_retry_used, setup_retry_pending, setup_retry_blocked;
	struct delayed_work setup_retry_work;
	bdaddr_t bdaddr;
	char *bar0, *bar2;
	pthread_mutex_t resume_lock;
	uint64_t resume_epoch, resume_pending;
	bool resume_armed, resume_blocked, resume_powered;
	uint64_t dma_window_base;
	bool resume_guarded, resume_recovering;
	struct work_struct resume_work, power_lost_work;
	struct bcm4377_transfer_ring acl_d2h_ring, acl_h2d_ring, sco_d2h_ring,
		sco_h2d_ring, hci_d2h_ring, hci_h2d_ring;
	struct ring sco_event_ring, sco_ack_ring, hci_acl_event_ring,
		hci_acl_ack_ring;
};
static int cal_count,ptb_count,reset_count,open_count,queued_count,addr_count,cal_failures,ptb_error,addr_error,reset_error,rings_error,close_error;
static int rebind_count;

/* Controlled boundary for the existing driver's asynchronous rebind work. */
static void bcm4377_hci_reset(struct hci_dev *hdev)
{
	rebind_count++;
}

static bool missing_blob;
static bool active_callback_pause,active_running;
static pthread_barrier_t active_started,active_release;
static pthread_t active_thread;
static const struct firmware fw={.data=(const unsigned char*)"own PTB"};
static void *hci_get_drvdata(struct hci_dev *h) { return h->data; }
static bool hci_dev_test_flag(struct hci_dev *h,unsigned int flag) { return h->flags&flag; }
static int send_cal(struct bcm4377_data *b) { cal_count++; if(cal_failures) {cal_failures--;return -ETIMEDOUT;} return 0; }
static int send_ptb(struct bcm4377_data *b,const struct firmware *f) { assert(f==&fw);ptb_count++;return ptb_error; }
static const struct firmware *bcm4377_request_blob(struct bcm4377_data *b,const char *suffix) { assert(!strcmp(suffix,"ptb"));return missing_blob?NULL:&fw; }
static void release_firmware(const struct firmware *f) { assert(f==&fw); }
static int bcm4377_check_bdaddr(struct bcm4377_data *b) { return 0; }
static unsigned int rom_cfg_calls;
static int bcm4377_init_cfg(struct bcm4377_data *b) { rom_cfg_calls++; return 0; }
static int bcm4377_destroy_transfer_ring(struct bcm4377_data *b,
					 struct bcm4377_transfer_ring *r)
{
	r->enabled = false;
	return close_error;
}
static int bcm4377_destroy_completion_ring(struct bcm4377_data *b,struct ring *r) { r->enabled=false;return close_error; }
static int bcm4377_hci_set_bdaddr(struct hci_dev *h,const bdaddr_t *a) { addr_count++;if(addr_error)return addr_error;h->bdaddr=*a;return 0; }
static int locked_resets;
static bool rfkill_on_reset_failure;
static int bcm4377_pci_reset(struct bcm4377_data *b)
{
	reset_count++;
	/* Recovery from a PM callback must not take the PCI device lock again. */
	locked_resets += b->reset_with_pci_lock;
	if (active_callback_pause) {
		pthread_barrier_wait(&active_started);
		pthread_barrier_wait(&active_release);
	}
	if (reset_error) {
		if (rfkill_on_reset_failure)
			b->hdev->flags |= HCI_RFKILLED;
		return reset_error;
	}
	b->needs_reset = false;
	return 0;
}
static bool open_rings_saw_unquiesce_pending;
static int bcm4377_hci_open_rings(struct bcm4377_data *b)
{
	open_rings_saw_unquiesce_pending = b->unquiesce_pending;
	open_count++;
	return rings_error;
}
static int mod_delayed_work(int wq,struct delayed_work *w,int delay) { w->work.queued=1;return 1; }
static int queue_work(void *wq,struct work_struct *w) { w->queued=1;queued_count++;return 1; }

typedef uint64_t u64;
#define spin_lock_irqsave(l,f) do { (f)=0;pthread_mutex_lock(l); } while(0)
#define spin_unlock_irqrestore(l,f) do { (void)(f);pthread_mutex_unlock(l); } while(0)
static bool req_locked, allocation_error;
static int submit_error,suspend_error,resume_error,recovery_error,quiesces,unregistered,timer_fences;
static bool old_timeout_at_fence,producer_pause;
static pthread_barrier_t producer_captured,producer_release;
static pthread_t producer_thread;
static void hci_cmd_timeout(struct work_struct *work);
static struct bcm4377_data *active;
static bool hdev_is_powered(struct hci_dev *h) {return (h->flags&HCI_UP) && !(h->flags&HCI_AUTO_OFF);}
/* Controls choose between a retained (s2idle-like) and a firmware-mediated resume. */
enum {
	PM_SUSPEND_ON = 0,
	PM_SUSPEND_TO_IDLE = 1,
	PM_SUSPEND_MEM = 3,
};
static int pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
static bool firmware_suspend, firmware_resume, dark_wake;
static bool pm_suspend_via_firmware(void) { return firmware_suspend; }
static bool pm_resume_via_firmware(void) { return firmware_resume; }
static bool pm_dark_wake(void) { return dark_wake; }

static void bcm4377_queue_rebind(struct bcm4377_data *b, const char *why, bool failure)
{
	assert(b == active && why && failure);
	rebind_count++;
}
static void *kmalloc(size_t n,int flags) {return allocation_error?NULL:malloc(n);}
static void kfree(void *p) {free(p);}
#define bt_dev_warn(...) ((void)0)
struct queued {int (*fn)(struct hci_dev*,void*);void (*destroy)(struct hci_dev*,void*,int);void *data;};
static struct queued request;
static int hci_cmd_sync_queue(struct hci_dev *h,int (*fn)(struct hci_dev*,void*),void *data,void (*destroy)(struct hci_dev*,void*,int)) {if(producer_pause){pthread_barrier_wait(&producer_captured);pthread_barrier_wait(&producer_release);}if(submit_error)return submit_error;assert(!request.fn);request=(struct queued){fn,destroy,data};h->cmd_sync_work.queued=1;return 0;}
static int hci_cmd_sync_dequeue(struct hci_dev *h,int (*fn)(struct hci_dev*,void*),void *data,void *destroy) {if(request.fn==fn){request.destroy(h,request.data,-ECANCELED);request=(struct queued){};h->cmd_sync_work.queued=0;return 1;}return 0;}
static void run_request(struct hci_dev *h) {if(!request.fn)return;struct queued r=request;request=(struct queued){};h->cmd_sync_work.queued=0;req_locked=true;int e=r.fn(h,r.data);r.destroy(h,r.data,e);req_locked=false;}
/* A dark wake suspends again before thaw_processes(): freezable work stays queued. */
static bool workqueues_frozen;
static void flush_work(struct work_struct *w)
{
	if (w == &active->hdev->cmd_sync_work) {
		if (active_running) {
			pthread_barrier_wait(&active_release);
			pthread_join(active_thread, NULL);
			active_running = false;
		} else {
			run_request(active->hdev);
		}
		return;
	}
	/* Flushing the frozen firmware worker would wait forever. */
	assert(w != &active->power_lost_work || !w->queued || !workqueues_frozen);
	w->queued = 0;
}

static bool cancel_work_sync(struct work_struct *w)
{
	bool pending = w->queued;

	if (w == &active->resume_work && producer_pause) {
		pthread_barrier_wait(&producer_release);
		pthread_join(producer_thread, NULL);
		producer_pause = false;
	}
	w->queued = 0;
	return pending;
}
static void cancel_delayed_work_sync(struct delayed_work *w) {if(w==&active->hdev->cmd_timer){timer_fences++;if(old_timeout_at_fence){old_timeout_at_fence=false;hci_cmd_timeout(&w->work);}}w->work.queued=0;}
static bool flush_delayed_work(struct delayed_work *w) { flush_work(&w->work); return false; }
#define disable_delayed_work_sync cancel_delayed_work_sync
static struct pci_dev *to_pci_dev(struct device *d) {return d->pci;}
static void *pci_get_drvdata(struct pci_dev *p) {return p->data;}
static unsigned int unquiesces;
/* bcm4377_hci_close() may quiesce the firmware while a recovery request
 * is still queued; controls.c increments in_close around every close. */
static int in_close;
static void iowrite32(int val, void *addr)
{
	if (val == BCM4377_BAR0_SLEEP_CONTROL_QUIESCE) {
		assert(in_close || (!request.fn && !active->resume_work.queued && !active_running));
		quiesces++;
	} else if (val == BCM4377_BAR0_SLEEP_CONTROL_UNQUIESCE) {
		unquiesces++;
	}
}
static bool fixture_wakeup;
static bool device_may_wakeup(struct device *d) { return fixture_wakeup; }
/* Not a J713 sleep: the radio sleep hooks do nothing, as on every other board. */
static bool apple_radio_sleep_owned(struct device *d) { return false; }
static int apple_radio_sleep_endpoint_prepare(struct device *d,
					      void (*finish)(struct device *))
{
	return 0;
}
static int apple_radio_sleep_endpoint_suspended(struct device *d) { return 0; }
static int apple_radio_sleep_endpoint_resume(struct device *d) { return 0; }
static void apple_radio_sleep_endpoint_resumed(struct device *d, int result) {}
static int wake_irq_error, pci_save_error;
static unsigned int wake_irq_disarms;
static unsigned int wake_irq_calls, pci_save_calls;
static int pci_save_state(struct pci_dev *p)
{
	pci_save_calls++;
	/* PCI marks the state saved before saving extended capabilities. */
	p->state_saved = true;
	return pci_save_error;
}
static int enable_irq_wake(int irq) { wake_irq_calls++; return wake_irq_error; }
static void disable_irq_wake(int irq)
{
	wake_irq_disarms++;
}
/* Boot ROM state behind BAR2, and the PCI services around the post-sleep FLR. */
static u32 rom_stage, rom_rti;
static u16 pci_command = PCI_COMMAND_MEMORY;
static bool pci_present = true;
static int flr_error;
static bool flr_keeps_firmware;
static unsigned int flr_count, irq_disable_count, irq_enable_count, rom_reads;
static char rom_regs[BCM4377_BAR2_RTI_STATUS + sizeof(u32)];

#define device_lock_assert(d) assert((d) == &active->pdev->dev)
static int pci_irq_vector(struct pci_dev *p, unsigned int index)
{
	assert(p == active->pdev && !index);
	return 1;
}

static void disable_irq(int irq)
{
	assert(irq == 1 && active->irq_blocked && irq_disable_count == irq_enable_count);
	irq_disable_count++;
}

static void enable_irq(int irq)
{
	assert(irq == 1 && irq_disable_count == irq_enable_count + 1);
	irq_enable_count++;
}

static bool pci_device_is_present(struct pci_dev *p)
{
	assert(p == active->pdev);
	return pci_present;
}

static int pci_read_config_word(struct pci_dev *p, int where, u16 *value)
{
	assert(p == active->pdev && where == PCI_COMMAND);
	*value = pci_command;
	return 0;
}

static int pcibios_err_to_errno(int err) { return -EIO; }
static void bcm4377_disable_aspm(struct bcm4377_data *b) {}
static int pci_reset_function_locked(struct pci_dev *p)
{
	assert(p == active->pdev && active->own_reset && active->irq_blocked);
	assert(irq_disable_count == irq_enable_count + 1);
	flr_count++;
	if (flr_error)
		return flr_error;
	if (!flr_keeps_firmware) {
		rom_stage = 0;
		rom_rti = 0;
	}
	return 0;
}

static int pci_try_reset_function(struct pci_dev *p)
{
	return pci_reset_function_locked(p);
}

static void msleep(unsigned int ms) { assert(ms == 100); }
static unsigned int unquiesce_waits;
static void usleep_range(unsigned long min, unsigned long max)
{
	assert(min >= 1000 && min <= max && max <= 10000);
	unquiesce_waits++;
}
static u32 ioread32(void *addr)
{
	if (addr == rom_regs + BCM4377_BAR2_BOOTSTAGE ||
	    addr == rom_regs + BCM4377_BAR2_RTI_STATUS) {
		/* The interrupt stays off and its handler blocked while the ROM is inspected. */
		assert(active->irq_blocked && irq_disable_count == irq_enable_count + 1);
		/* Each pair of reads follows a PCI window restore. */
		assert(rom_cfg_calls > rom_reads / 2);
		rom_reads++;
		return addr == rom_regs + BCM4377_BAR2_BOOTSTAGE ? rom_stage : rom_rti;
	}
	return 0;
}
static int hci_suspend_dev(struct hci_dev *h);
static int hci_resume_dev(struct hci_dev *h);
static void hci_unregister_dev(struct hci_dev *h) {assert(!request.fn&&!active->resume_work.queued&&!active_running);h->flags|=HCI_UNREGISTER;unregistered++;}
static int hci_dev_close_sync(struct hci_dev *h);
static int hci_dev_open_sync(struct hci_dev *h);
int hci_reset_dev_sync(struct hci_dev *h);

static void atomic_set(int *v,int n) {*v=n;}
static void hci_cmd_sync_cancel_sync(struct hci_dev *h,int error) {}
static int hci_skb_opcode(int *p) {return *p;}
static bool mgmt_powering_down(struct hci_dev *h) {return h->flags&HCI_POWERING_DOWN;}
static void hci_req_sync_lock(struct hci_dev *h) {assert(!req_locked);req_locked=true;}
static void hci_req_sync_unlock(struct hci_dev *h) {assert(req_locked);req_locked=false;}
static int hci_suspend_sync(struct hci_dev *h) {return suspend_error;}
static int hci_resume_sync(struct hci_dev *h);
static void hci_clear_wake_reason(struct hci_dev *h) {}
static void mgmt_suspending(struct hci_dev *h,int state) {}
static void mgmt_resuming(struct hci_dev *h,int reason,bdaddr_t *addr,int type) {}
static void hci_sock_dev_event(struct hci_dev *h,int event) {}

static bool test_bit(int bit,unsigned int *flags) {return *flags&(1U<<bit);}
