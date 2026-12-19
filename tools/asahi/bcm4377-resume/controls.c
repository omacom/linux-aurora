// SPDX-License-Identifier: GPL-2.0-only
static bool timeout_during_resume;
static bool resume_sync_saw_unquiesce_pending;
static bool resume_sync_clears_unquiesce;
static unsigned int hci_resumes;
static int hci_resume_sync(struct hci_dev *h)
{
	hci_resumes++;
	resume_sync_saw_unquiesce_pending = active->unquiesce_pending;
	if (resume_sync_clears_unquiesce)
		active->unquiesce_pending = false;
	if (timeout_during_resume)
		hci_cmd_timeout(&h->cmd_timer.work);
	return resume_error;
}
#define bcm4377_hci_close(h) ({int _r; in_close++; _r=(bcm4377_hci_close)(h); in_close--; _r;})
static int hci_dev_close_sync(struct hci_dev *h) {assert(req_locked);h->flags&=~HCI_UP;return bcm4377_hci_close(h);}
static int hci_dev_open_sync(struct hci_dev *h) {assert(req_locked);int e=bcm4377_hci_open(h);if(!e)e=bcm4377_hci_post_init(h);if(!e)h->flags|=HCI_UP;return e;}
static void deliver_work(struct bcm4377_data *b) {if(b->resume_work.queued){b->resume_work.queued=0;bcm4377_resume_recovery_work(&b->resume_work);}}
static void resume_cycle(struct device *dev) {assert(!bcm4377_suspend(dev));assert(!bcm4377_resume(dev));}
static void run_power_lost_work(struct bcm4377_data *b)
{
	assert(b->power_lost_work.queued);
	b->power_lost_work.queued = 0;
	bcm4377_power_lost_work(&b->power_lost_work);
}
static void recover(struct bcm4377_data *b) {hci_cmd_timeout(&b->hdev->cmd_timer.work);deliver_work(b);run_request(b->hdev);}
static void *active_callback(void *data) {run_request(data);return NULL;}
static void *producer(void *data) {deliver_work(data);return NULL;}
static void pause_producer(struct bcm4377_data *b) {bcm4377_hci_timeout(b->hdev);producer_pause=true;pthread_barrier_init(&producer_captured,NULL,2);pthread_barrier_init(&producer_release,NULL,2);pthread_create(&producer_thread,NULL,producer,b);pthread_barrier_wait(&producer_captured);}
int main(int argc,char **argv) {
 struct bcm4377_hw hw=bcm4377_hw_variants[BCM4378];struct pci_dev pci={};
	struct bcm4377_data b = { .hw = &hw, .pdev = &pci, .bar2 = rom_regs };
	struct hci_dev h = { .data = &b, .flags = HCI_UP | HCI_RUNNING };
	struct device dev = { .pci = &pci };
	int control = atoi(argv[1]);

	b.hdev = &h;
	active = &b;
	pci.data = &b;
	pthread_mutex_init(&b.resume_lock, NULL);
	pthread_mutex_init(&b.acl_d2h_ring.lock, NULL);
	pthread_mutex_init(&b.acl_h2d_ring.lock, NULL);
	pthread_mutex_init(&b.sco_d2h_ring.lock, NULL);
	pthread_mutex_init(&b.sco_h2d_ring.lock, NULL);
	pthread_mutex_init(&b.hci_d2h_ring.lock, NULL);
	pthread_mutex_init(&b.hci_h2d_ring.lock, NULL);
	if (bcm4377_resume_recovery_supported(&b))
		h.reset = bcm4377_hci_timeout;
 bdaddr_t own={{2,3,4,5,6,7}},setup={{8,9,10,11,12,13}},pub={{14,15,16,17,18,19}};b.bdaddr=own;h.setup_addr=setup;h.public_addr=pub;
	switch (control) {
 case 0: resume_cycle(&dev);recover(&b);assert(reset_count==1&&cal_count==1&&ptb_count==1&&addr_count==1&&!bacmp(&h.bdaddr,&own)&&(h.flags&HCI_UP)&&!b.cal_needed);break;
 case 1: timeout_during_resume=true;resume_cycle(&dev);deliver_work(&b);run_request(&h);assert(reset_count==1);break;
 case 2: resume_cycle(&dev);recover(&b);recover(&b);assert(reset_count==1);break;
	case 3:
		resume_cycle(&dev);
		reset_error = -EIO;
		recover(&b);
		recover(&b);
		assert(reset_count == 1 && rebind_count == 1);
		assert(!(h.flags & HCI_UP) && b.needs_reset);
		break;
 case 4: resume_cycle(&dev);cal_failures=1;recover(&b);recover(&b);assert(reset_count==1&&cal_count==1&&b.cal_needed&&!(h.flags&HCI_UP));break;
 case 5: resume_cycle(&dev);addr_error=-EIO;recover(&b);assert(reset_count==1&&b.cal_loaded&&b.cal_needed&&!(h.flags&HCI_UP));break;
	case 6:
		recover(&b);
		assert(!reset_count && !request.fn && rebind_count == 1);
		break;
 case 7: h.flags=HCI_RUNNING;resume_cycle(&dev);recover(&b);assert(!reset_count);break;
 case 8: h.flags|=HCI_AUTO_OFF;resume_cycle(&dev);recover(&b);assert(!reset_count);break;
 case 9: h.flags|=HCI_SETUP;resume_cycle(&dev);recover(&b);assert(!reset_count);break;
 case 10: h.flags|=HCI_USER_CHANNEL;resume_cycle(&dev);recover(&b);assert(!reset_count);break;
 case 11: h.flags|=HCI_RFKILLED;resume_cycle(&dev);recover(&b);assert(!reset_count);break;
 case 12: h.flags|=HCI_POWERING_DOWN;resume_cycle(&dev);recover(&b);assert(!reset_count);break;
	case 13:
		hw.recover_resume_timeout = 0;
		resume_cycle(&dev);
		recover(&b);
		assert(!reset_count);
		break;
	case 14:
		hw = bcm4377_hw_variants[BCM4377];
		resume_cycle(&dev);
		recover(&b);
		assert(!reset_count);
		break;
	case 15:
		hw = bcm4377_hw_variants[BCM4387];
		resume_cycle(&dev);
		recover(&b);
		assert(!reset_count);
		break;
	case 16:
		hw = bcm4377_hw_variants[BCM4388];
		resume_cycle(&dev);
		recover(&b);
		assert(!reset_count);
		break;
 case 17: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);assert(request.fn);bcm4377_hci_close(&h);run_request(&h);assert(!reset_count);break;
 case 18: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);h.flags&=~HCI_UP;bcm4377_hci_close(&h);h.flags|=HCI_UP;run_request(&h);assert(!reset_count);break;
 case 19: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);h.flags|=HCI_RFKILLED;run_request(&h);assert(!reset_count);break;
 case 20: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);h.flags|=HCI_POWERING_DOWN;run_request(&h);assert(!reset_count);break;
 case 21: resume_cycle(&dev);bcm4377_hci_timeout(&h);assert(!bcm4377_suspend(&dev));assert(!b.resume_work.queued&&!request.fn);assert(!bcm4377_resume(&dev));recover(&b);assert(reset_count==1);break;
 case 22: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);assert(!bcm4377_suspend(&dev));assert(!request.fn);assert(!bcm4377_resume(&dev));recover(&b);assert(reset_count==1);break;
 case 23: resume_cycle(&dev);bcm4377_hci_timeout(&h);bcm4377_hci_unregister_dev(&h);deliver_work(&b);assert(unregistered==1&&!reset_count&&!request.fn);break;
 case 24: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);bcm4377_hci_unregister_dev(&h);assert(unregistered==1&&!reset_count&&!request.fn);break;
 case 25: resume_cycle(&dev);allocation_error=true;recover(&b);allocation_error=false;recover(&b);assert(!reset_count&&!request.fn);break;
 case 26: resume_cycle(&dev);submit_error=-ENODEV;recover(&b);submit_error=0;recover(&b);assert(!reset_count&&!request.fn);break;
	case 27:
		suspend_error = -EBUSY;
		assert(bcm4377_suspend(&dev) == -EBUSY);
		assert(!quiesces && !b.resume_powered && !b.resume_blocked);
		recover(&b);
		assert(!reset_count && rebind_count == 1 && (h.flags & HCI_UP));
		suspend_error = 0;
		resume_cycle(&dev);
		recover(&b);
		assert(reset_count == 1);
		break;
 case 28: resume_cycle(&dev);recover(&b);resume_cycle(&dev);recover(&b);assert(reset_count==2&&cal_count==2&&addr_count==2);break;
 case 29: h.flags=HCI_SETUP|HCI_AUTO_OFF;cal_failures=1;assert(bcm4377_hci_setup(&h)==-ETIMEDOUT);bcm4377_hci_close(&h);assert(b.setup_retry_pending&&b.setup_retry_work.work.queued);assert(!reset_count&&!b.resume_work.queued);break;
 case 30: resume_cycle(&dev);b.bdaddr=zero;recover(&b);assert(!bacmp(&h.bdaddr,&setup));break;
 case 31: resume_cycle(&dev);b.bdaddr=zero;h.setup_addr=zero;recover(&b);assert(!bacmp(&h.bdaddr,&pub));break;
 case 32: resume_cycle(&dev);missing_blob=true;recover(&b);assert(reset_count==1&&b.cal_needed&&!(h.flags&HCI_UP));break;
 case 33: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);u64 *old=malloc(sizeof(*old));*old=*(u64*)request.data;assert(!bcm4377_suspend(&dev));assert(!bcm4377_resume(&dev));req_locked=true;assert(!bcm4377_resume_recovery_sync(&h,old));req_locked=false;free(old);assert(!reset_count);recover(&b);assert(reset_count==1);break;
 case 34: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);h.flags|=HCI_UNREGISTER;run_request(&h);assert(!reset_count);break;
 case 35: resume_cycle(&dev);pause_producer(&b);bcm4377_hci_close(&h);h.flags|=HCI_UP;pthread_barrier_wait(&producer_release);pthread_join(producer_thread,NULL);producer_pause=false;run_request(&h);assert(!reset_count);break;
 case 36: resume_cycle(&dev);pause_producer(&b);assert(!bcm4377_suspend(&dev));assert(!request.fn&&!b.resume_work.queued&&!reset_count);break;
 case 37: resume_cycle(&dev);pause_producer(&b);bcm4377_hci_unregister_dev(&h);assert(!request.fn&&!b.resume_work.queued&&!reset_count&&unregistered==1);break;
 case 38: resume_cycle(&dev);old_timeout_at_fence=true;assert(!bcm4377_suspend(&dev));assert(!request.fn&&!b.resume_pending&&!b.resume_work.queued);assert(!bcm4377_resume(&dev));recover(&b);assert(reset_count==1&&timer_fences>=2);break;
 case 39: resume_cycle(&dev);assert(!reset_count&&!request.fn&&!cal_count&&!ptb_count);break;
 case 40: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);active_callback_pause=active_running=true;pthread_barrier_init(&active_started,NULL,2);pthread_barrier_init(&active_release,NULL,2);pthread_create(&active_thread,NULL,active_callback,&h);pthread_barrier_wait(&active_started);assert(!request.fn);assert(!bcm4377_suspend(&dev));assert(reset_count==1&&quiesces==2&&!active_running&&!req_locked);break;
 case 41: resume_cycle(&dev);bcm4377_hci_timeout(&h);deliver_work(&b);active_callback_pause=active_running=true;pthread_barrier_init(&active_started,NULL,2);pthread_barrier_init(&active_release,NULL,2);pthread_create(&active_thread,NULL,active_callback,&h);pthread_barrier_wait(&active_started);bcm4377_hci_unregister_dev(&h);assert(reset_count==1&&unregistered==1&&!active_running&&!req_locked);break;
	case 42:
		fixture_wakeup = true;
		resume_cycle(&dev);
		assert(!quiesces && !b.wake_armed && !b.quiesced);
		recover(&b);
		assert(reset_count == 1);
		break;
	case 43:
		resume_cycle(&dev);
		assert(quiesces == 1 && !b.quiesced && !b.wake_armed);
		break;
	case 44:
		resume_cycle(&dev);
		bcm4377_hci_timeout(&h);
		assert(b.resume_work.queued);
		deliver_work(&b);
		assert(request.fn && !b.resume_work.queued);

		/* A duplicate timeout while the HCI request waits must not rebind. */
		bcm4377_hci_timeout(&h);
		assert(!b.resume_work.queued && !rebind_count);
		run_request(&h);
		assert(reset_count == 1 && (h.flags & HCI_UP));

		/* Even after a successful reset the powered epoch is spent. */
		recover(&b);
		assert(reset_count == 1 && !rebind_count && b.resume_guarded);
		h.flags &= ~HCI_UP;
		bcm4377_hci_close(&h);
		h.flags |= HCI_UP;
		recover(&b);
		assert(reset_count == 1 && rebind_count == 1);
		break;
	case 45:
		resume_cycle(&dev);
		bcm4377_hci_timeout(&h);
		deliver_work(&b);
		h.flags &= ~HCI_UP;
		bcm4377_hci_close(&h);
		h.flags |= HCI_UP;
		run_request(&h);
		assert(!reset_count && !b.resume_guarded);
		recover(&b);
		assert(rebind_count == 1);
		break;
	case 46:
		/* Firmware-mediated resume defers ROM check to power_lost_work; ROM already in charge. */
		firmware_resume = true;
		resume_cycle(&dev);
		assert(b.needs_reset && !b.rom_ready && b.irq_blocked && !b.quiesced);
		assert(b.power_lost_work.queued && !hci_resumes && !flr_count && !rom_reads);
		run_power_lost_work(&b);
		assert(!b.needs_reset && !b.irq_blocked && hci_resumes == 1 && !flr_count);
		assert(rom_reads == 2 && rom_cfg_calls == 1);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 47:
		/* The retrained link exposes live firmware; FLR runs in power_lost_work, not resume. */
		firmware_resume = true;
		rom_stage = 2;
		rom_rti = 2;
		resume_cycle(&dev);
		assert(b.needs_reset && !b.rom_ready && b.irq_blocked && !flr_count);
		assert(b.power_lost_work.queued && !hci_resumes);
		run_power_lost_work(&b);
		assert(!b.needs_reset && !b.irq_blocked && !b.own_reset);
		assert(hci_resumes == 1 && flr_count == 1);
		assert(rom_reads == 4 && rom_cfg_calls == 2 && !rom_stage && !rom_rti);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 48:
		firmware_resume = true;
		rom_stage = 2;
		rom_rti = 2;
		flr_error = -EIO;
		assert(!bcm4377_suspend(&dev));
		assert(!bcm4377_resume(&dev));
		assert(b.power_lost_work.queued && b.irq_blocked && !flr_count);
		run_power_lost_work(&b);
		assert(b.needs_reset && !b.rom_ready && b.irq_blocked && !b.own_reset);
		assert(!hci_resumes && flr_count == 1 && rebind_count == 1);
		assert(rom_reads == 2 && irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 49:
		/* Memory decoding off: the ROM registers are never read. */
		firmware_resume = true;
		pci_command = 0;
		assert(!bcm4377_suspend(&dev));
		assert(!bcm4377_resume(&dev));
		assert(b.power_lost_work.queued && b.irq_blocked);
		run_power_lost_work(&b);
		assert(b.irq_blocked && !b.rom_ready && rebind_count == 1);
		assert(!hci_resumes && !flr_count && !rom_cfg_calls && !rom_reads);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 50:
		/* The FLR does not return the controller to its boot ROM. */
		firmware_resume = true;
		rom_stage = 2;
		rom_rti = 2;
		flr_keeps_firmware = true;
		assert(!bcm4377_suspend(&dev));
		assert(!bcm4377_resume(&dev));
		assert(b.power_lost_work.queued && b.irq_blocked);
		run_power_lost_work(&b);
		assert(b.irq_blocked && !b.rom_ready && rebind_count == 1);
		assert(!hci_resumes && flr_count == 1 && rom_reads == 4);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 51:
		/* The firmware worker resets/verifies ROM, boots it, then resumes HCI. */
		firmware_resume = true;
		rom_stage = 2;
		rom_rti = 2;
		resume_cycle(&dev);
		assert(!reset_count && !hci_resumes && !flr_count);
		run_power_lost_work(&b);
		assert(reset_count == 1 && hci_resumes == 1 && (h.flags & HCI_UP));
		assert(!b.needs_reset && flr_count == 1);
		break;
	case 52:
		/* A rapid re-suspend before power_lost_work runs completes ROM prep and boot under PCI lock. */
		firmware_resume = true;
		rom_stage = 2;
		rom_rti = 2;
		resume_cycle(&dev);
		assert(b.power_lost_work.queued && !reset_count && !flr_count && quiesces == 1);
		workqueues_frozen = true;
		firmware_resume = false;
		assert(!bcm4377_suspend(&dev));
		assert(!b.power_lost_work.queued && flr_count == 1 && reset_count == 1 && locked_resets == 1);
		assert(hci_resumes == 1 && quiesces == 2 && b.quiesced && !warnings);
		assert(!b.needs_reset && !b.reset_with_pci_lock && (h.flags & HCI_UP));
		/* The next wake queues power_lost_work without FLR in resume, and boots after thaw. */
		firmware_resume = true;
		rom_stage = 2;
		rom_rti = 2;
		assert(!bcm4377_resume(&dev));
		assert(b.power_lost_work.queued && flr_count == 1);
		workqueues_frozen = false;
		run_power_lost_work(&b);
		assert(flr_count == 2 && reset_count == 2 && locked_resets == 1 && hci_resumes == 2);
		break;
	case 53:
		/* A failed recovery during that suspend must not cancel system sleep. */
		firmware_resume = true;
		resume_cycle(&dev);
		workqueues_frozen = true;
		firmware_resume = false;
		reset_error = -EIO;
		assert(!bcm4377_suspend(&dev));
		assert(warnings == 1 && reset_count == 1 && locked_resets == 1);
		assert(!hci_resumes && quiesces == 2 && !b.power_lost_work.queued);
		assert(b.needs_reset && !(h.flags & HCI_UP) && !b.reset_with_pci_lock);
		break;
	case 54:
		/* After a normal thaw the worker has run: suspend does not boot again. */
		firmware_resume = true;
		resume_cycle(&dev);
		run_power_lost_work(&b);
		assert(reset_count == 1 && !locked_resets && hci_resumes == 1);
		firmware_resume = false;
		assert(!bcm4377_suspend(&dev));
		assert(reset_count == 1 && hci_resumes == 1 && !warnings && quiesces == 2);
		break;
	case 55:
		/* Absent PCIe endpoint on s2idle/normal resume: skip BAR0 UNQUIESCE. */
		assert(!bcm4377_suspend(&dev));
		assert(b.quiesced && quiesces == 1);
		pci_present = false;
		assert(bcm4377_resume(&dev) == -ENODEV);
		assert(!b.quiesced && !b.resume_powered && !unquiesces && !hci_resumes);
		break;
	case 56:
		/* Memory decoding off on s2idle/normal resume: skip BAR0 UNQUIESCE. */
		assert(!bcm4377_suspend(&dev));
		assert(b.quiesced && quiesces == 1);
		pci_command = 0;
		assert(bcm4377_resume(&dev) == -ENODEV);
		assert(!b.quiesced && !b.resume_powered && !unquiesces && !hci_resumes);
		break;
	case 57:
		/* Absent PCIe endpoint on firmware resume: ROM registers are never read. */
		firmware_resume = true;
		pci_present = false;
		assert(!bcm4377_suspend(&dev));
		assert(!bcm4377_resume(&dev));
		assert(b.power_lost_work.queued && b.irq_blocked);
		run_power_lost_work(&b);
		assert(b.irq_blocked && !b.rom_ready && rebind_count == 1);
		assert(!hci_resumes && !flr_count && !rom_cfg_calls && !rom_reads);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 58:
		/* s2idle with reset private windows on a low-window radio defers ROM prep to worker. */
		assert(!bcm4377_suspend(&dev));
		b.windows_reset = true;
		b.irq_blocked = true;
		rom_stage = 2;
		rom_rti = 2;
		assert(!bcm4377_resume(&dev));
		assert(!b.windows_reset && b.needs_reset && !b.rom_ready && b.irq_blocked);
		assert(b.power_lost_work.queued && !b.quiesced && !unquiesces && !hci_resumes && !flr_count);
		run_power_lost_work(&b);
		assert(!b.irq_blocked && flr_count == 1 && rom_reads == 4 && rom_cfg_calls == 2);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		assert(reset_count == 1 && hci_resumes == 1 && !b.needs_reset);
		break;
	case 59:
		/* High-window radio in boot ROM after s2idle reset boots without FLR. */
		b.dma_window_base = 1ULL << 40;
		assert(!bcm4377_suspend(&dev));
		b.windows_reset = true;
		b.irq_blocked = true;
		assert(!bcm4377_resume(&dev));
		assert(!b.windows_reset && b.needs_reset && b.rom_ready && !b.irq_blocked);
		assert(b.power_lost_work.queued && !b.quiesced && !unquiesces && !hci_resumes);
		assert(!flr_count && rom_reads == 2 && rom_cfg_calls == 1);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		run_power_lost_work(&b);
		assert(reset_count == 1 && hci_resumes == 1 && !b.needs_reset);
		break;
	case 60:
		/* High-window radio with reset windows but live firmware keeps retained path. */
		b.dma_window_base = 1ULL << 40;
		assert(!bcm4377_suspend(&dev));
		b.windows_reset = true;
		b.irq_blocked = true;
		rom_stage = 2;
		rom_rti = 2;
		assert(!bcm4377_resume(&dev));
		assert(!b.windows_reset && !b.needs_reset && !b.rom_ready && !b.irq_blocked);
		assert(!b.power_lost_work.queued && !flr_count && rom_reads == 2);
		assert(unquiesces == 1 && hci_resumes == 1 && !b.quiesced);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 61:
		/* High-window ROM check failure keeps irq_blocked and skips UNQUIESCE. */
		b.dma_window_base = 1ULL << 40;
		assert(!bcm4377_suspend(&dev));
		b.windows_reset = true;
		b.irq_blocked = true;
		pci_command = 0;
		assert(bcm4377_resume(&dev) == -EIO);
		assert(!b.windows_reset && b.irq_blocked && !b.rom_ready && !b.quiesced);
		assert(!b.power_lost_work.queued && !flr_count && !unquiesces && !hci_resumes);
		assert(irq_disable_count == 1 && irq_enable_count == 1);
		break;
	case 62:
		/* High-window dark wake after s2idle power-loss resume finishes in suspend. */
		b.dma_window_base = 1ULL << 40;
		assert(!bcm4377_suspend(&dev));
		b.windows_reset = true;
		b.irq_blocked = true;
		assert(!bcm4377_resume(&dev));
		assert(b.power_lost_work.queued && !reset_count);
		workqueues_frozen = true;
		assert(!bcm4377_suspend(&dev));
		assert(!b.power_lost_work.queued && reset_count == 1 && locked_resets == 1);
		assert(hci_resumes == 1 && quiesces == 2 && b.quiesced && !warnings);
		assert(!b.needs_reset && !b.reset_with_pci_lock && (h.flags & HCI_UP));
		break;
	case 63:
		/* Closed HCI quiesces once, re-asserts QUIESCE on consecutive retained
		 * sleeps without UNQUIESCE on resume, and unquiesces on subsequent open. */
		req_locked = true;
		assert(!hci_dev_close_sync(&h));
		req_locked = false;
		assert(b.hci_quiesced && !b.quiesced && quiesces == 1 && !unquiesces);
		resume_cycle(&dev);
		assert(b.hci_quiesced && !b.quiesced && quiesces == 2 && !unquiesces);
		resume_cycle(&dev);
		assert(b.hci_quiesced && !b.quiesced && quiesces == 3 && !unquiesces);
		req_locked = true;
		assert(!hci_dev_open_sync(&h));
		req_locked = false;
		assert(!b.hci_quiesced && unquiesces == 1 && !b.needs_reset);
		break;
	case 64:
		/* Closed HCI open fails closed with -ENODEV when MMIO is absent. */
		req_locked = true;
		assert(!hci_dev_close_sync(&h));
		pci_command = 0;
		assert(bcm4377_hci_open(&h) == -ENODEV);
		req_locked = false;
		assert(!b.hci_quiesced && b.needs_reset && !unquiesces);
		break;
	case 65:
		/* Firmware power-loss resume clears hci_quiesced alongside quiesced. */
		req_locked = true;
		assert(!hci_dev_close_sync(&h));
		req_locked = false;
		assert(b.hci_quiesced && quiesces == 1);
		assert(!bcm4377_suspend(&dev));
		assert(b.hci_quiesced && b.quiesced && quiesces == 2);
		firmware_resume = true;
		assert(!bcm4377_resume(&dev));
		assert(!b.hci_quiesced && !b.quiesced && !b.unquiesce_pending && b.needs_reset && !unquiesces);
		break;
	case 66:
		/* Reopen after close-path quiesce holds unquiesce_pending across ring
		 * creation so bcm4377_enqueue() does not clobber UNQUIESCE with AWAKE,
		 * and clears it once open_rings returns (both success and failure).
		 * Retained resume likewise holds unquiesce_pending across hci_resume_dev(),
		 * skipping the settle wait when a completion cleared it and waiting only
		 * when no completion arrived. */
		req_locked = true;
		assert(!hci_dev_close_sync(&h));
		assert(b.hci_quiesced && !b.unquiesce_pending);
		assert(!hci_dev_open_sync(&h));
		assert(open_rings_saw_unquiesce_pending && !b.unquiesce_pending && !b.hci_quiesced);
		assert(!hci_dev_close_sync(&h));
		rings_error = -ETIMEDOUT;
		reset_error = -EIO;
		assert(bcm4377_hci_open(&h) == -EIO);
		assert(open_rings_saw_unquiesce_pending && !b.unquiesce_pending && b.needs_reset);
		rings_error = 0;
		reset_error = 0;
		b.needs_reset = false;
		h.flags |= HCI_UP;
		req_locked = false;
		resume_sync_clears_unquiesce = true;
		resume_cycle(&dev);
		assert(resume_sync_saw_unquiesce_pending && !b.unquiesce_pending && !unquiesce_waits);
		resume_sync_clears_unquiesce = false;
		resume_cycle(&dev);
		assert(resume_sync_saw_unquiesce_pending && !b.unquiesce_pending && unquiesce_waits == 1);
		break;
	case 67:
		/* In-band MSI remote wakeup applies only to suspend-to-idle: firmware-driven
		 * deep sleep (S2R) and hibernation quiesce cleanly even when power/wakeup is
		 * enabled, while s2idle still arms the wake IRQ and aborts on arming error. */
		fixture_wakeup = true;
		wake_irq_error = -EOPNOTSUPP;
		firmware_suspend = true;
		pm_suspend_target_state = PM_SUSPEND_MEM;
		/* The HCI filter is still programmed; only the IRQ stays unarmed. */
		assert(bcm4377_hci_wakeup(&h));
		assert(!bcm4377_suspend(&dev));
		assert(!wake_irq_calls && !b.wake_armed && !pci_save_calls);
		assert(b.quiesced && quiesces == 1);
		assert(!bcm4377_resume(&dev));
		firmware_suspend = false;
		/* The HCI core asks at PM_SUSPEND_PREPARE, before the target is set. */
		pm_suspend_target_state = PM_SUSPEND_ON;
		assert(bcm4377_hci_wakeup(&h));
		pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
		wake_irq_error = 0;
		assert(bcm4377_hci_wakeup(&h));
		assert(!bcm4377_suspend(&dev));
		assert(wake_irq_calls == 1 && b.wake_armed && pci_save_calls == 1 && quiesces == 1);
		assert(!bcm4377_resume(&dev));
		assert(!b.wake_armed);
		wake_irq_error = -EIO;
		assert(bcm4377_suspend(&dev) == -EIO);
		assert(wake_irq_calls == 2 && !b.wake_armed && pci_save_calls == 1);
		break;
	case 68:
		/* A failed PCI save must undo the wake IRQ and HCI suspend. */
		hw = bcm4377_hw_variants[BCM4388];
		fixture_wakeup = true;
		pci_save_error = -ENOMEM;
		assert(bcm4377_suspend(&dev) == -ENOMEM);
		assert(!pci.state_saved && !b.wake_armed && !b.setup_retry_blocked);
		assert(wake_irq_calls == 1 && wake_irq_disarms == 1 && hci_resumes == 1);
		assert(!b.resume_powered && !quiesces && !unquiesces);
		pci_save_error = 0;
		resume_cycle(&dev);
		assert(wake_irq_calls == 2 && wake_irq_disarms == 2 && hci_resumes == 2);
		break;
	case 69:
		resume_cycle(&dev);
		reset_error = -EIO;
		rfkill_on_reset_failure = true;
		recover(&b);
		assert(reset_count == 1 && !(h.flags & HCI_UP));
		break;
	case 70:
		resume_cycle(&dev);
		/* Suspend invalidates the epoch before waiting for the failed reset. */
		reset_error = -EIO;
		bcm4377_hci_timeout(&h);
		deliver_work(&b);
		active_callback_pause = active_running = true;
		pthread_barrier_init(&active_started, NULL, 2);
		pthread_barrier_init(&active_release, NULL, 2);
		pthread_create(&active_thread, NULL, active_callback, &h);
		pthread_barrier_wait(&active_started);
		assert(!bcm4377_suspend(&dev));
		assert(reset_count == 1 && !active_running && b.resume_blocked);
		break;
	case 71:
		/* Deep sleep clears an exhausted guarded epoch and unblocks recovery. */
		resume_cycle(&dev);
		recover(&b);
		assert(reset_count == 1 && b.resume_guarded && !rebind_count);
		firmware_resume = true;
		resume_cycle(&dev);
		assert(!b.resume_blocked && !b.resume_guarded && !b.resume_armed);
		run_power_lost_work(&b);
		assert(reset_count == 2 && !b.resume_blocked && !b.resume_guarded);
		recover(&b);
		assert(reset_count == 2 && rebind_count == 1);
		break;
 default:abort();
 }
	if ((control >= 3 && control <= 6) || control == 27 || control == 32 ||
	    control == 44 || control == 45 ||
	    (control >= 48 && control <= 50) || control == 57 ||
	    control == 71)
		assert(rebind_count == 1);
	else
		assert(!rebind_count);
 assert(!request.fn);printf("case %s passed\n",argv[1]);return 0;
}
