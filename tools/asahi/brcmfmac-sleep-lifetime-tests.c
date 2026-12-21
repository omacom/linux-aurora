// SPDX-License-Identifier: GPL-2.0-only
/* Execute the real suspend/finish hooks around serialized driver removal. */
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define BRCMF_MAX_IFS 16

struct device_driver {
	int unused;
};
struct pci_driver {
	struct device_driver driver;
};

struct pci_dev {
	int irq;
};

struct device {
	pthread_mutex_t lock;
	struct device_driver *driver;
	void *data;
};

struct work_struct {
	int dummy;
};

struct brcmf_pciedev_info {
	bool setup_complete, sleep_reset_blocked, mbdata_completed, reset_wanted;
	bool wowl_irq, wowl_enabled, fwseed, d3_suspended, irq_allocated, wowl_deep;
	int state, mbdata_resp_wait;
	struct work_struct l1_hold_work;
	struct pci_dev *pdev;
};
struct brcmf_pciedev {
	struct brcmf_pciedev_info *devinfo;
};
struct brcmf_if {
	void *ndev;
};
struct brcmf_pub {
	struct brcmf_if *iflist[BRCMF_MAX_IFS];
};
struct brcmf_bus {
	struct {
		struct brcmf_pciedev *pcie;
	} bus_priv;
	struct brcmf_pub *drvr;
	bool dark_held;
	bool removing, wowl_deep_relay;
};
static struct pci_driver brcmf_pciedrvr;
static struct device_driver foreign_driver;
static struct pci_dev endpoint_pdev;
static struct device endpoint = { .lock = PTHREAD_MUTEX_INITIALIZER };
static _Thread_local bool endpoint_locked;
static bool owned, dark_wake;
static void (*finish_callback)(struct device *dev);
static unsigned int allows, cancels, schedules, reprobes;

/* Synchronize the two overlap cases without sleeps or scheduler assumptions. */
static pthread_mutex_t sync_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t sync_cond = PTHREAD_COND_INITIALIZER;
static bool watch_lock, lock_attempted, pause_allow, in_allow, release_allow;

static void device_lock(struct device *dev)
{
	assert(dev == &endpoint);
	pthread_mutex_lock(&sync_lock);
	if (watch_lock) {
		lock_attempted = true;
		pthread_cond_broadcast(&sync_cond);
	}
	pthread_mutex_unlock(&sync_lock);
	pthread_mutex_lock(&dev->lock);
	endpoint_locked = true;
}

static void device_unlock(struct device *dev)
{
	assert(endpoint_locked);
	endpoint_locked = false;
	pthread_mutex_unlock(&dev->lock);
}

static void *dev_get_drvdata(struct device *dev)
{
	/* This is a lifetime assertion, not a simulated lock. */
	assert(endpoint_locked);
	return dev->data;
}

static void brcmf_bus_allow_reset_work(struct brcmf_bus *bus)
{
	assert(endpoint_locked && bus && bus == endpoint.data);
	pthread_mutex_lock(&sync_lock);
	in_allow = true;
	pthread_cond_broadcast(&sync_cond);
	while (pause_allow && !release_allow)
		pthread_cond_wait(&sync_cond, &sync_lock);
	pthread_mutex_unlock(&sync_lock);
	bus->removing = false;
	allows++;
}

/* A replayed reset must be armed after the block is lifted, or it is dropped again. */
static void brcmf_bus_schedule_reset(struct brcmf_bus *bus)
{
	assert(endpoint_locked && bus == endpoint.data && !bus->removing);
	schedules++;
}

static void brcmf_bus_cancel_reset_work(struct brcmf_bus *bus)
{
	assert(endpoint_locked && bus == endpoint.data);
	bus->removing = true;
	cancels++;
}

static bool apple_radio_sleep_owned(struct device *dev)
{
	assert(dev == &endpoint);
	return owned;
}

static int
apple_radio_sleep_endpoint_prepare(struct device *dev,
				   void (*finish)(struct device *dev))
{
	assert(dev == &endpoint);
	if (owned)
		finish_callback = finish;
	return 0;
}

static int apple_radio_sleep_endpoint_suspended(struct device *dev)
{
	assert(dev == &endpoint);
	return 0;
}

static int brcmf_pcie_pm_leave_D3(struct device *dev)
{
	(void)dev;
	return 0;
}

#define BRCMF_NETIF_STOP_REASON_BUS 0
#define BRCMF_BUS_DOWN 0
#define BRCMF_BUS_UP 1
#define BRCMFMAC_PCIE_STATE_DOWN 0
#define BRCMF_H2D_HOST_D3_INFORM 0
#define BRCMF_PCIE_MBDATA_TIMEOUT 100
#define BRCMF_PCIE_L1_HOLD_S2IDLE 1
#define brcmf_dbg(...) ((void)0)
#define brcmf_err(...) ((void)0)
#define brcmf_info(...) ((void)0)
#define dev_info(dev, ...) ((void)(dev))
#define dev_warn(dev, ...) ((void)(dev))
static bool pm_dark_wake(void)
{
	return dark_wake;
}

enum apple_sleep_radio_wake {
	APPLE_SLEEP_RADIO_WAKE_WIFI,
	APPLE_SLEEP_RADIO_WAKE_BT,
};

static void apple_sleep_radio_wake_set(enum apple_sleep_radio_wake radio, bool armed)
{
	(void)radio;
	(void)armed;
}

static int brcmf_pcie_reprobe(struct device *dev)
{
	struct brcmf_bus *bus = dev_get_drvdata(dev);

	if (bus)
		bus->dark_held = false;
	reprobes++;
	return 0;
}

static void cancel_work_sync(struct work_struct *w)
{
	(void)w;
}

static void brcmf_pcie_l1_hold_sync(struct brcmf_pciedev_info *devinfo)
{
	(void)devinfo;
}

static int brcmf_pcie_l1_hold_update(struct brcmf_pciedev_info *devinfo,
				     unsigned int mask, bool hold)
{
	(void)devinfo;
	(void)mask;
	(void)hold;
	return 0;
}
/* The asynchronous setup publication is supplied before the callback starts. */
#define smp_load_acquire(p) (*(p))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define wait_event_timeout(wait, condition, timeout) \
	((void)(wait), (void)(condition), (void)(timeout))
static void synchronize_irq(int irq)
{
	(void)irq;
}

static void brcmf_pcie_intr_disable(struct brcmf_pciedev_info *info)
{
	(void)info;
}
static void brcmf_txflowblock_if(struct brcmf_if *ifp, int reason, bool block)
{
	(void)ifp;
	(void)reason;
	(void)block;
}
static void netif_tx_disable(void *ndev)
{
	(void)ndev;
}
static void brcmf_msgbuf_suspend(struct brcmf_pub *drvr)
{
	(void)drvr;
}
static void brcmf_msgbuf_resume(struct brcmf_pub *drvr)
{
	(void)drvr;
}
static void brcmf_pcie_fwcon_timer(struct brcmf_pciedev_info *info, bool on)
{
	(void)info;
	(void)on;
}
static void brcmf_bus_change_state(struct brcmf_bus *bus, int state)
{
	(void)bus;
	(void)state;
}
static void brcmf_pcie_send_mb_data(struct brcmf_pciedev_info *info, int value)
{
	(void)value;
	info->mbdata_completed = true;
}

/* WoWLAN and the s2idle D0 sleep: never taken in these deep-sleep cases. */
#define PM_SUSPEND_TO_IDLE 1
#define PM_SUSPEND_MEM 3
static int pm_suspend_target_state = PM_SUSPEND_MEM;
static bool device_may_wakeup(struct device *dev)
{
	(void)dev;
	return false;
}
static int brcmf_pcie_wowl_sleep(struct device *dev)
{
	(void)dev;
	assert(!"WoWLAN sleep without WoWLAN armed");
	return -EINVAL;
}
static int brcmf_pcie_s2idle_sleep(struct device *dev)
{
	(void)dev;
	assert(!"s2idle D0 sleep in a deep sleep");
	return -EINVAL;
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
/* ACTUAL_FUNCTIONS */
#pragma GCC diagnostic pop

static void bind(bool setup_complete)
{
	struct brcmf_bus *bus = calloc(1, sizeof(*bus));

	assert(endpoint_locked && !endpoint.data && bus);
	bus->bus_priv.pcie = calloc(1, sizeof(*bus->bus_priv.pcie));
	assert(bus->bus_priv.pcie);
	bus->bus_priv.pcie->devinfo =
		calloc(1, sizeof(*bus->bus_priv.pcie->devinfo));
	assert(bus->bus_priv.pcie->devinfo);
	bus->bus_priv.pcie->devinfo->pdev = &endpoint_pdev;
	bus->bus_priv.pcie->devinfo->setup_complete = setup_complete;
	endpoint.driver = &brcmf_pciedrvr.driver;
	endpoint.data = bus;
}

static void remove_binding(void)
{
	struct brcmf_bus *bus = endpoint.data;

	assert(endpoint_locked && bus);
	free(bus->bus_priv.pcie->devinfo);
	free(bus->bus_priv.pcie);
	free(bus);
	endpoint.data = NULL;
	endpoint.driver = NULL;
}

static void fresh(bool setup_complete)
{
	assert(!endpoint.data);
	watch_lock = lock_attempted = pause_allow = in_allow = release_allow =
		false;
	allows = 0;
	cancels = 0;
	schedules = 0;
	reprobes = 0;
	finish_callback = NULL;
	owned = true;
	dark_wake = false;
	device_lock(&endpoint);
	bind(setup_complete);
	device_unlock(&endpoint);
}

static int suspend_endpoint(void)
{
	int ret;

	device_lock(&endpoint);
	ret = brcmf_pcie_pm_enter_D3(&endpoint);
	device_unlock(&endpoint);
	return ret;
}

/* A successful hot resume clears the IRQ fence before PM completion. */
static void resume_endpoint(void)
{
	struct brcmf_bus *bus = endpoint.data;

	assert(bus->bus_priv.pcie->devinfo->d3_suspended);
	bus->bus_priv.pcie->devinfo->d3_suspended = false;
}

static void host_complete(void)
{
	/* Match apple_radio_finish: end ownership before invoking endpoint hooks. */
	owned = false;
	if (finish_callback)
		finish_callback(&endpoint);
}

static void *finish_thread(void *unused)
{
	(void)unused;
	host_complete();
	return NULL;
}

static void *remove_thread(void *unused)
{
	(void)unused;
	device_lock(&endpoint);
	remove_binding();
	device_unlock(&endpoint);
	return NULL;
}

static void wait_flag(bool *flag)
{
	pthread_mutex_lock(&sync_lock);
	while (!*flag)
		pthread_cond_wait(&sync_cond, &sync_lock);
	pthread_mutex_unlock(&sync_lock);
}

int main(void)
{
	pthread_t finisher, remover;
	struct brcmf_bus *replacement;

	/* A refused suspend with a live binding must undo its reset-work block. */
	fresh(false);
	assert(suspend_endpoint() == -EBUSY && cancels == 1);
	host_complete();
	assert(allows == 1);
	remove_thread(NULL);

	/* The reported race: async setup failure removes the failed PM device. */
	fresh(false);
	assert(suspend_endpoint() == -EBUSY);
	remove_thread(NULL);
	host_complete();
	assert(!allows);

	/* An endpoint can keep its driver pointer while drvdata is already clear. */
	endpoint.driver = &brcmf_pciedrvr.driver;
	host_complete();
	assert(!allows);
	endpoint.driver = NULL;

	/* Same-driver replacement must not inherit the old binding's cleanup. */
	fresh(false);
	assert(suspend_endpoint() == -EBUSY);
	remove_thread(NULL);
	device_lock(&endpoint);
	bind(true);
	replacement = endpoint.data;
	replacement->removing = true;
	device_unlock(&endpoint);
	host_complete();
	assert(!allows && replacement->removing);
	endpoint.driver = &foreign_driver;
	replacement->bus_priv.pcie->devinfo->sleep_reset_blocked = true;
	host_complete();
	assert(!allows && replacement->removing);
	remove_thread(NULL);

	/* Removal holds the device lock while the finish callback arrives. */
	fresh(false);
	assert(suspend_endpoint() == -EBUSY);
	device_lock(&endpoint);
	watch_lock = true;
	assert(!pthread_create(&finisher, NULL, finish_thread, NULL));
	wait_flag(&lock_attempted);
	remove_binding();
	device_unlock(&endpoint);
	assert(!pthread_join(finisher, NULL));
	assert(!allows);

	/* Conversely, removal must wait until finish stops using the bus. */
	fresh(false);
	assert(suspend_endpoint() == -EBUSY);
	pause_allow = true;
	assert(!pthread_create(&finisher, NULL, finish_thread, NULL));
	wait_flag(&in_allow);
	pthread_mutex_lock(&sync_lock);
	watch_lock = true;
	pthread_mutex_unlock(&sync_lock);
	assert(!pthread_create(&remover, NULL, remove_thread, NULL));
	wait_flag(&lock_attempted);
	pthread_mutex_lock(&sync_lock);
	release_allow = true;
	pthread_cond_broadcast(&sync_cond);
	pthread_mutex_unlock(&sync_lock);
	assert(!pthread_join(finisher, NULL));
	assert(!pthread_join(remover, NULL));
	assert(allows == 1 && !endpoint.data);

	/* Completed setup admits D3; completion releases the block exactly once. */
	fresh(true);
	assert(!suspend_endpoint());
	resume_endpoint();
	host_complete();
	host_complete();
	assert(allows == 1 && !schedules);
	remove_thread(NULL);

	/* A firmware death during the sleep gets its dropped reset back once. */
	fresh(true);
	assert(!suspend_endpoint());
	resume_endpoint();
	((struct brcmf_bus *)endpoint.data)->bus_priv.pcie->devinfo->reset_wanted = true;
	host_complete();
	host_complete();
	assert(allows == 1 && schedules == 1);
	remove_thread(NULL);

	/* Neither the owner nor the notifier can replay a reset after loss. */
	fresh(true);
	assert(!suspend_endpoint());
	((struct brcmf_bus *)endpoint.data)->bus_priv.pcie->devinfo->reset_wanted = true;
	host_complete();
	assert(!brcmf_pcie_pm_post_suspend_cb(&endpoint, NULL));
	assert(!allows && !schedules && !reprobes);
	assert(((struct brcmf_bus *)endpoint.data)->removing);
	remove_thread(NULL);

	/* Other hosts cancel reset work without registering a radio-sleep finish callback. */
	fresh(true);
	owned = false;
	assert(!suspend_endpoint() && !finish_callback && cancels == 1);
	host_complete();
	assert(!allows);
	remove_thread(NULL);

	/* Non-owned hosts still refuse sleep during async setup and unblock immediately. */
	fresh(false);
	owned = false;
	assert(suspend_endpoint() == -EBUSY && !finish_callback && cancels == 1 && allows == 1);
	remove_thread(NULL);

	/* A dark-held radio stays down across dark-wake re-entry without touching the bus. */
	fresh(false);
	owned = false;
	((struct brcmf_bus *)endpoint.data)->dark_held = true;
	assert(!suspend_endpoint() && !cancels && !allows);
	remove_thread(NULL);

	/*
	 * Non-owned hot-resumed radio across a dark wake: the dark .complete()
	 * keeps reset work blocked; if the next prepare aborts before Wi-Fi,
	 * PM_POST_SUSPEND must still unwind the reset block and replay reset_wanted.
	 */
	fresh(true);
	owned = false;
	assert(!suspend_endpoint() && cancels == 1 && !allows);
	resume_endpoint();
	dark_wake = true;
	device_lock(&endpoint);
	brcmf_pcie_pm_complete(&endpoint);
	device_unlock(&endpoint);
	assert(!allows && ((struct brcmf_bus *)endpoint.data)->removing);
	((struct brcmf_bus *)endpoint.data)->bus_priv.pcie->devinfo->reset_wanted = true;
	dark_wake = false;
	assert(!brcmf_pcie_pm_post_suspend_cb(&endpoint, NULL));
	assert(allows == 1 && schedules == 1 && !reprobes);
	assert(!((struct brcmf_bus *)endpoint.data)->removing);
	assert(!brcmf_pcie_pm_post_suspend_cb(&endpoint, NULL));
	assert(allows == 1 && schedules == 1);
	remove_thread(NULL);

	/* Dark-held radio whose re-entry aborted before Wi-Fi prepares still reprobes. */
	fresh(true);
	owned = false;
	((struct brcmf_bus *)endpoint.data)->dark_held = true;
	dark_wake = false;
	assert(!brcmf_pcie_pm_post_suspend_cb(&endpoint, NULL));
	assert(reprobes == 1 && !((struct brcmf_bus *)endpoint.data)->dark_held);
	remove_thread(NULL);
	puts("PASS: Wi-Fi abort, binding replacement, overlapping remove/finish and reset replay");
	return 0;
}
