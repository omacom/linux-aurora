// SPDX-License-Identifier: GPL-2.0-only
static const struct ave_coproc_regs regs = { .ctrl = 0, .boot_arg = 4, .vcbar = 8 };
static const struct ave_variant variant = {
 .regs = &regs, .vcbar_mask = ~0ULL, .vcbar_flags = AVE_COPROC_VCBAR_VALID,
};
static const struct ave_fw_transport test_transport = { .boot_config = true };
static const struct ave_fw_abi test_abi = { .transport = &test_transport };
static const struct ave_fw_layout test_layout = {
	.abi = &test_abi, .encode_ready = true, .max_slots = 2,
};
static u64 coproc[4];
static u32 mailbox[16];
static struct ave_dev ave;
static struct device dev;
static struct ave_ctx ctx[2];
static struct v4l2_m2m_ctx m2m[2];

static void init(void)
{
	memset(&ave, 0, sizeof(ave));
	memset(&dev, 0, sizeof(dev));
	memset(ctx, 0, sizeof(ctx));
	memset(m2m, 0, sizeof(m2m));
	memset(coproc, 0, sizeof(coproc));
	memset(mailbox, 0, sizeof(mailbox));
	halts = closes = freed = suspends = resumes = schedules = polls = sleep_ms = 0;
	barriers = 0;
	completes = 0;
	settles = 0;
	halt_result = close_result = poll_result = 0;
	complete_result = 0;
	settle_result = 0;
	test_dart_map_tbl = NULL;
	irq_waits = 0;
	irq_wait_max = 0;
	map_fail = ctrl_sticky = stopped_for_sleep = false;
	stop_seen = power_seen = dma_alloc_fail = dma_attach_fail = dma_map_fail = false;
	mapping_frees = mapping_unmaps = mapping_detaches = 0;
	submit_result = 0;
	test_ctrl_addr = (char *)coproc + regs.ctrl;
	ave.dev = &dev;
	dev.drvdata = &ave;
	ave.variant = &variant;
	ave.layout = &test_layout;
	ave.coproc = coproc;
	ave.mbox = mailbox;
	ave.text.iova = 0x100000000;
	*(u64 *)((char *)coproc + regs.vcbar) = ave.text.iova | AVE_COPROC_VCBAR_VALID;
	for (unsigned int i = 0; i < 2; i++) {
		ctx[i].ave = &ave;
		ctx[i].fh.m2m_ctx = &m2m[i];
		m2m[i].src.type = 1;
		m2m[i].src.priv = &ctx[i];
		m2m[i].dst.priv = &ctx[i];
	}
}

static void owners(void)
{
	for (unsigned int i = 0; i < 2; i++) {
		ctx[i].sess = calloc(1, sizeof(*ctx[i].sess));
		assert(ctx[i].sess);
		ctx[i].sess->handed = ctx[i].sess->fw_open = true;
		ctx[i].sess->p.slots = 2;
		ctx[i].sess->p.codec = AVE_CODEC_H264;
		ctx[i].sess->hdr.cpu = (void *)1;
		ave.sessions[i] = &ctx[i];
		dev.refs++;
	}
	ave.fw_state = AVE_FW_RUNNING;
	*(u32 *)((char *)coproc + regs.ctrl) = AVE_COPROC_CTRL_RUN;
	*(u32 *)((char *)coproc + regs.boot_arg) = AVE_COPROC_BOOT_ARG_VALUE;
	ave.ring[0].slots = 4;
	ave.ipc_fw_base = 0x1234;
}

static void buffer_failure(void)
{
	struct vb2_v4l2_buffer input[2][3] = {}, output[2][2] = {};
	struct dma_buf imported = { .refs = 1 };

	init();
	owners();
	for (unsigned int i = 0; i < 2; i++) {
		struct vb2_buffer *vb = &input[i][0].vb2_buf;

		vb->planes[0].mem_priv = i ?
			ave_vb2_memops.attach_dmabuf(vb, &dev, &imported, SZ_16K) :
			ave_vb2_memops.alloc(vb, &dev, SZ_16K);
		assert(!IS_ERR(vb->planes[0].mem_priv));
		if (i)
			assert(!ave_vb2_memops.map_dmabuf(vb->planes[0].mem_priv));
		submit_ctx = &ctx[i];
		submit_slot = 0;
		mutex_lock(&ave.hw_lock);
		assert(!ave_cmd_process(&ctx[i], 0, &input[i][0], 0, 0, false,
					false));
		mutex_unlock(&ave.hw_lock);
		ctx[i].sess->slot[0].src = &input[i][0];
		/* One idle owner and one with a firmware-owned frame. */
		ctx[i].sess->busy = i;
		ctx[i].ready = i;
		m2m[i].input[0] = &input[i][1];
		m2m[i].input[1] = &input[i][2];
		m2m[i].nsrc = 2;
		m2m[i].output[0] = &output[i][0];
		m2m[i].output[1] = &output[i][1];
		m2m[i].ndst = 2;
	}
	assert(!ave_inject_wedge(&ave, 1));
	assert(ave.fw_state == AVE_FW_BROKEN);
	assert(ctx[0].poll_work.scheduled && ctx[1].poll_work.scheduled);
	/* No runtime recovery is permitted while either owner remains. */
	assert(ave_runtime_suspend(&dev) == -EBUSY);
	assert(!ave.recovery_count && !halts);
	for (unsigned int i = 0; i < 2; i++) {
		ave_poll_work(&ctx[i].poll_work.work);
		assert(ctx[i].failed && !ctx[i].sess && !ave.sessions[i]);
		assert(m2m[i].src.error && m2m[i].dst.error);
		assert(!m2m[i].nsrc && !m2m[i].ndst && !ctx[i].ready);
		assert(!ctx[i].poll_work.scheduled && !ave_job_ready(&ctx[i]));
		for (unsigned int n = 0; n < 3; n++)
			assert(input[i][n].completions == 1 &&
			       input[i][n].state == VB2_BUF_STATE_ERROR);
		for (unsigned int n = 0; n < 2; n++)
			assert(output[i][n].completions == 1 &&
			       output[i][n].state == VB2_BUF_STATE_ERROR);
		/* DQBUF/REQBUFS/close immediately after ERROR: vb2 lets go. */
		if (i) {
			ave_vb2_memops.unmap_dmabuf(input[i][0].vb2_buf.planes[0].mem_priv);
			ave_vb2_memops.detach_dmabuf(input[i][0].vb2_buf.planes[0].mem_priv);
		} else {
			ave_vb2_memops.put(input[i][0].vb2_buf.planes[0].mem_priv);
		}
		input[i][0].vb2_buf.planes[0].mem_priv = NULL;
		assert(!mapping_frees && !mapping_unmaps && !mapping_detaches);
	}
	/* Even dropping the importing fd cannot destroy its retained attachment. */
	dma_buf_put(&imported);
	assert(imported.refs == 1 && dev.dma_refs == 1);
	assert(!dev.refs && !freed && ave.failed_sessions && !closes);
	/* A QBUF racing the failure is returned instead of silently requeued. */
	{
		struct vb2_v4l2_buffer extra = {};

		extra.vb2_buf.vb2_queue = &m2m[0].src;
		ave_buf_queue(&extra.vb2_buf);
		assert(extra.completions == 1 && extra.state == VB2_BUF_STATE_ERROR);
	}
	*(u32 *)(ave.coproc + regs.boot_arg) = 0;
	assert(!ave_runtime_suspend(&dev));
	assert(readl(ave.coproc + regs.boot_arg) == AVE_COPROC_BOOT_ARG_VALUE);
	assert(ave.fw_state == AVE_FW_RECOVERING && ave.recovery_count == 1);
	assert(!readl(ave.coproc + regs.ctrl));
	mutex_lock(&ave.hw_lock);
	/* CTRL=0 alone is not proof of a power cycle. */
	assert(ave_fw_prepare_restart(&ave) == -EAGAIN && !freed);
	*(u32 *)(ave.coproc + regs.boot_arg) = 0;
	power_seen = true; /* VENC and its DART have now lost power. */
	assert(!ave_fw_prepare_restart(&ave));
	mutex_unlock(&ave.hw_lock);
	assert(freed == 2 && !ave.failed_sessions && !ave.inject_wedge);
	assert(stop_seen && mapping_frees == 2 && mapping_unmaps == 1 && mapping_detaches == 1);
	assert(!imported.refs && !dev.dma_refs);
	assert(ave.fw_state == AVE_FW_HALTED);
	m2m[0].dst.streaming = true;
	ave_stop_streaming(&m2m[0].src);
	assert(ctx[0].failed); /* STREAMOFF one queue cannot clear the failure. */
	m2m[0].dst.streaming = false;
	ave_stop_streaming(&m2m[0].dst);
	assert(!ctx[0].failed);
	m2m[0].src.error = false; /* vb2 clears queue errors on STREAMOFF. */
	{
		struct vb2_v4l2_buffer extra = {};

		extra.vb2_buf.vb2_queue = &m2m[0].src;
		ave_buf_queue(&extra.vb2_buf); /* Before start_streaming on STREAMON. */
		assert(!extra.completions && m2m[0].nsrc == 1);
	}
}

static void sleep_guarantees(void)
{
	init();
	ave.fw_state = AVE_FW_RUNNING;
	halt_result = -ETIMEDOUT;
	assert(ave_suspend(&dev) == -EBUSY);
	assert(suspends == 1 && resumes == 1 && stopped_for_sleep);
	assert(ave.fw_state == AVE_FW_BROKEN && !ave.recovery_count);
	assert(ave_suspend(&dev) == -EBUSY && halts == 1);
	assert(suspends == 2 && resumes == 2);
	ave.fw_state = AVE_FW_RECOVERING;
	assert(ave_suspend(&dev) == -EBUSY);
	assert(resumes == 3);
	ave.fw_state = AVE_FW_RUNNING;
	halt_result = 0;
	assert(!ave_suspend(&dev));
	assert(ave.fw_state == AVE_FW_HALTED && resumes == 3);
	assert(!ave_resume(&dev) && resumes == 4);

	/* Registered MCTF m2m device suspends, rolls back, and resumes too. */
	ave.mctf_m2m = (void *)1;
	ave.fw_state = AVE_FW_RECOVERING;
	assert(ave_suspend(&dev) == -EBUSY);
	assert(suspends == 6 && resumes == 6);
	ave.fw_state = AVE_FW_RUNNING;
	assert(!ave_suspend(&dev));
	assert(suspends == 8 && resumes == 6);
	assert(!ave_resume(&dev) && resumes == 8);
}

static void recovery_failures(void)
{
	init();
	jiffies = 100;
	for (unsigned int i = 0; i < AVE_RECOVERY_ATTEMPTS; i++) {
		ave.fw_state = AVE_FW_BROKEN;
		ave.ipc_fw_base = 1;
		ave.ring[0].slots = 4;
		halt_result = -ETIMEDOUT;
		assert(!ave_runtime_suspend(&dev));
		assert(ave.fw_state == AVE_FW_RECOVERING);
	}
	assert(halts == 3 && ave.recovery_count == 3);
	ave.fw_state = AVE_FW_BROKEN;
	assert(ave_runtime_suspend(&dev) == -EBUSY && halts == 3);
	jiffies += AVE_RECOVERY_WINDOW;
	ctrl_sticky = true;
	*(u32 *)(ave.coproc + regs.ctrl) = AVE_COPROC_CTRL_RUN;
	assert(ave_runtime_suspend(&dev) == -EIO);
	assert(ave.fw_state == AVE_FW_BROKEN && ave.recovery_count == 4);
	ctrl_sticky = false;
	assert(!ave_runtime_suspend(&dev));
	assert(!ave_runtime_suspend(&dev)); /* Does not count the PM retry again. */
	assert(ave.recovery_count == 5);
}

static bool never_answered(struct ave_dev *dev, void *arg) { return false; }

/*
 * A quiet ring: the pump sleeps on the mailbox interrupt between polls, never
 * longer than the deadline left or the recheck interval, and still gives up
 * at the deadline.
 */
static void quiet_ring_deadline(void)
{
	init();
	owners();
	mutex_lock(&ave.hw_lock);
	assert(ave_ipc_pump(&ave, 50, never_answered, NULL) == -ETIMEDOUT);
	mutex_unlock(&ave.hw_lock);
	assert(irq_waits > 0 && irq_waits == polls);
	assert(irq_wait_max >= 1 && irq_wait_max <= 50);
	assert(ave.fw_state == AVE_FW_BROKEN);
	ave_poll_work(&ctx[0].poll_work.work);
	ave_poll_work(&ctx[1].poll_work.work);
	mutex_lock(&ave.hw_lock);
	stop_seen = power_seen = true;
	ave_sess_reap(&ave);
	mutex_unlock(&ave.hw_lock);
}
static void busy_ring_deadline(void)
{
	init();
	owners();
	poll_result = 1; /* A continuous stream of unrelated acks/messages. */
	mutex_lock(&ave.hw_lock);
	assert(ave_ipc_pump(&ave, 5, never_answered, NULL) == -ETIMEDOUT);
	mutex_unlock(&ave.hw_lock);
	assert(polls < 10 && ave.fw_state == AVE_FW_BROKEN);
	assert(!irq_waits); /* Each poll found an event: no wait in between. */
	assert(ctx[0].poll_work.scheduled && ctx[1].poll_work.scheduled);
	ave_poll_work(&ctx[0].poll_work.work);
	ave_poll_work(&ctx[1].poll_work.work);
	mutex_lock(&ave.hw_lock);
	stop_seen = power_seen = true;
	ave_sess_reap(&ave); /* Fake reset for test cleanup only. */
	mutex_unlock(&ave.hw_lock);
}

static void restore_data(void)
{
	u8 pristine[64], live[64];

	init();
	memset(pristine, 0xa5, sizeof(pristine));
	memset(live, 0x3c, sizeof(live));
	ave.data_pristine = pristine;
	ave.data.phys = (phys_addr_t)live;
	ave.data.size = sizeof(live);
	ave.data_dirty = true;
	map_fail = true;
	assert(ave_fw_restore_data(&ave) == -ENOMEM && ave.data_dirty);
	map_fail = false;
	assert(!ave_fw_restore_data(&ave) && !ave.data_dirty);
	assert(barriers == 1);
	assert(!memcmp(live, pristine, sizeof(live)));
	assert(!ave_fw_restore_data(&ave));
	assert(barriers == 1);
}

static void restart_after_scratch_halt(void)
{
	static const struct ave_fw_transport transport = { .scratch_halt = true };
	static const struct ave_fw_abi abi = { .transport = &transport };
	static const struct ave_fw_layout layout = { .abi = &abi };
	struct ave_session *sess;

	init();
	ave.layout = &layout;
	writel(AVE_COPROC_BOOT_ARG_VALUE, ave.coproc + regs.boot_arg);
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave)); /* First boot. */
	mutex_unlock(&ave.hw_lock);

	sess = calloc(1, sizeof(*sess));
	assert(sess);
	sess->handed = true;
	sess->hdr.cpu = (void *)1;
	ctx[0].sess = sess;
	ave_sess_destroy(&ctx[0]);
	ave.fw_ever_ran = true;
	ave.fw_state = AVE_FW_HALTED;
	writel(AVE_BOOT_MAGIC, ave.mbox + AVE_MBOX_SCRATCH(0));
	writel(0, ave.coproc + regs.ctrl);
	assert(!ave_runtime_resume(&dev));

	/* Consumer resumed but shared power never went away. */
	mutex_lock(&ave.hw_lock);
	assert(ave_fw_prepare_restart(&ave) == -EAGAIN);
	assert(!freed && ave.failed_sessions == sess);
	assert(readl(ave.mbox + AVE_MBOX_SCRATCH(0)) == AVE_BOOT_MAGIC);
	mutex_unlock(&ave.hw_lock);

	assert(!ave_runtime_suspend(&dev));
	writel(0, ave.coproc + regs.boot_arg);
	power_seen = true;
	assert(!ave_runtime_resume(&dev));
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));
	assert(freed == 1 && !ave.failed_sessions);
	assert(!readl(ave.mbox + AVE_MBOX_SCRATCH(0)));
	mutex_unlock(&ave.hw_lock);
}

static void strict_6070_recovery(void)
{
 static const struct ave_fw_transport transport = { .scratch_halt = true };
 static const struct ave_fw_abi abi = { .transport = &transport };
 static const struct ave_fw_layout layout = { .abi = &abi };

 init();
 ave.layout = &layout;
 /* A hung 6070 firmware is left alone while a session still holds it. */
 ave.fw_state = AVE_FW_BROKEN;
 ave.sessions[0] = &ctx[0];
 *(u32 *)(ave.coproc + regs.ctrl) = AVE_COPROC_CTRL_RUN;
 assert(ave_runtime_suspend(&dev) == -EBUSY);
 assert(ave.fw_state == AVE_FW_BROKEN && !halts && !ave.recovery_count);
 assert(readl(ave.coproc + regs.ctrl) == AVE_COPROC_CTRL_RUN);

 /* A core that does not stop keeps the encoder broken. */
 ave.sessions[0] = NULL;
 ctrl_sticky = true;
 assert(ave_runtime_suspend(&dev) == -EIO);
 assert(ave.fw_state == AVE_FW_BROKEN && ave.recovery_count == 1 && !stop_seen);
 ctrl_sticky = false;

 /*
  * With the last session gone it is stopped: no ring means no Halt to send,
  * CTRL goes to zero and the firmware counts as halted, so genpd may cycle
  * the VENC power and the next session cold-starts it.
  */
 assert(ave_runtime_suspend(&dev) == 0);
 assert(ave.fw_state == AVE_FW_HALTED && ave.recovery_count == 2 && !halts);
 assert(readl(ave.coproc + regs.ctrl) == 0 && stop_seen && sleep_ms);

 /* The third stop in a row is allowed, the fourth hits the limit. */
 ave.fw_state = AVE_FW_BROKEN;
 *(u32 *)(ave.coproc + regs.ctrl) = AVE_COPROC_CTRL_RUN;
 assert(ave_runtime_suspend(&dev) == 0 && ave.recovery_count == 3);
 ave.fw_state = AVE_FW_BROKEN;
 *(u32 *)(ave.coproc + regs.ctrl) = AVE_COPROC_CTRL_RUN;
 assert(ave_runtime_suspend(&dev) == -EBUSY && ave.recovery_count == 3);
 assert(readl(ave.coproc + regs.ctrl) == AVE_COPROC_CTRL_RUN);

 ave.fw_state = AVE_FW_RECOVERING;
 assert(ave_runtime_suspend(&dev) == -EBUSY);
 assert(readl(ave.coproc + regs.ctrl) == AVE_COPROC_CTRL_RUN);
}

/* An uncertain send failure must keep its pin even without a slot src. */
static void failed_submission(void)
{
	struct vb2_v4l2_buffer input = {};
	void *mem;

	init();
	owners();
	mem = ave_vb2_memops.alloc(&input.vb2_buf, &dev, SZ_16K);
	assert(!IS_ERR(mem));
	input.vb2_buf.planes[0].mem_priv = mem;
	submit_ctx = &ctx[0];
	submit_slot = 0;
	submit_result = -EIO;
	mutex_lock(&ave.hw_lock);
	assert(ave_cmd_process(&ctx[0], 0, &input, 0, 0, false, false) == -EIO);
	mutex_unlock(&ave.hw_lock);
	assert(!ctx[0].sess->slot[0].src && ctx[0].sess->slot[0].input_mem);
	ave_vb2_memops.put(mem); /* The caller returns this failed submission. */
	ave_poll_work(&ctx[0].poll_work.work);
	ave_poll_work(&ctx[1].poll_work.work);
	assert(!mapping_frees);
	for (unsigned int i = 0; i < AVE_RECOVERY_ATTEMPTS; i++)
		assert(ave_recovery_allow(&ave.recovery, jiffies));
	assert(ave_runtime_suspend(&dev) == -EBUSY);
	assert(!stop_seen && !mapping_frees && !freed);
	jiffies += AVE_RECOVERY_WINDOW;
	ctrl_sticky = true;
	assert(ave_runtime_suspend(&dev) == -EIO);
	assert(!stop_seen && !mapping_frees && !freed);
	ctrl_sticky = false;
	assert(!ave_runtime_suspend(&dev));
	assert(stop_seen && !mapping_frees);
	assert(ave_fw_prepare_restart(&ave) == -EAGAIN);
	*(u32 *)(ave.coproc + regs.boot_arg) = 0;
	power_seen = true;
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));
	mutex_unlock(&ave.hw_lock);
	assert(mapping_frees == 1 && freed == 2);
}

/* Start can expose scratch even if submission reports failure. */
static void failed_start(void)
{
	init();
	owners();
	submit_ctx = &ctx[0];
	ctx[0].sess->handed = false;
	submit_result = -EIO;
	mutex_lock(&ave.hw_lock);
	assert(ave_cmd_start(&ctx[0]) == -EIO);
	assert(!completes && !settles);
	assert(ctx[0].sess->handed);
	mutex_unlock(&ave.hw_lock);
	ave_poll_work(&ctx[0].poll_work.work);
	ave_poll_work(&ctx[1].poll_work.work);
	assert(!freed && ave.failed_sessions);
	assert(!ave_runtime_suspend(&dev));
	assert(stop_seen && !freed);
	*(u32 *)(ave.coproc + regs.boot_arg) = 0;
	power_seen = true;
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));
	mutex_unlock(&ave.hw_lock);
	assert(freed == 2);
}

/* Allocator failures and normal vb2-only lifetimes do not leak references. */
static void mapping_lifetimes(void)
{
	struct vb2_buffer vb = {};
	struct dma_buf dbuf = { .refs = 1 };
	void *mem;

	init();
	dma_alloc_fail = true;
	assert(IS_ERR(ave_vb2_memops.alloc(&vb, &dev, SZ_16K)));
	dma_alloc_fail = false;
	dma_attach_fail = true;
	assert(IS_ERR(ave_vb2_memops.attach_dmabuf(&vb, &dev, &dbuf, SZ_16K)));
	assert(dbuf.refs == 1 && !dev.dma_refs);
	dma_attach_fail = false;
	mem = ave_vb2_memops.attach_dmabuf(&vb, &dev, &dbuf, SZ_16K);
	assert(!IS_ERR(mem));
	dma_map_fail = true;
	assert(ave_vb2_memops.map_dmabuf(mem) == -EIO);
	dma_map_fail = false;
	assert(!ave_vb2_memops.map_dmabuf(mem));
	ave_vb2_memops.unmap_dmabuf(mem);
	assert(!mapping_unmaps);
	assert(!ave_vb2_memops.map_dmabuf(mem)); /* Reuses the retained mapping. */
	ave_vb2_memops.unmap_dmabuf(mem);
	ave_vb2_memops.detach_dmabuf(mem);
	assert(mapping_unmaps == 1 && mapping_detaches == 1 && mapping_frees == 1);
	assert(dbuf.refs == 1 && !dev.dma_refs);
}

/*
 * Lifetime rules: a session the firmware saw is never freed at teardown,
 * Close answered or not; only a reap after proven power loss frees it, and
 * MCTF memory (the device pool) is only handed back, with a CRC kept. A
 * session the firmware never saw is freed at once.
 */
static void session_lifetime(void)
{
	static char pool_mem[64];
	struct ave_session *sess;

	init();
	ave.mctf_pool_flags = 1UL << AVE_MCTF_POOL_READY | 1UL << AVE_MCTF_POOL_LENT;
	ave.mctf_pool[0].cpu = pool_mem;
	ave.mctf_pool[0].alloc = sizeof(pool_mem);

	/* Encoder session, Close answered, firmware running: quarantined. */
	sess = calloc(1, sizeof(*sess));
	assert(sess);
	sess->handed = true;
	sess->hdr.cpu = (void *)1;
	ctx[0].sess = sess;
	ave.fw_state = AVE_FW_RUNNING;
	ave_sess_destroy(&ctx[0]);
	assert(!freed && !ctx[0].sess && ave.failed_sessions == sess);

	/* MCTF session: quarantined holding the pool. */
	sess = calloc(1, sizeof(*sess));
	assert(sess);
	sess->handed = true;
	sess->mctf_borrowed = true;
	sess->mctf_buf[0] = ave.mctf_pool[0];
	ctx[1].sess = sess;
	ave_sess_destroy(&ctx[1]);
	assert(!freed && ave.failed_sessions == sess);
	assert(ave.mctf_pool_flags & 1UL << AVE_MCTF_POOL_LENT);
	/* The canary is taken when the session stops. */
	assert(ave.mctf_pool_crc_valid &&
	       ave.mctf_pool_crc == crc32_le(~0U, pool_mem, sizeof(pool_mem)));

	/* Halted, power not yet lost (CTRL or BOOT_ARG still set): nothing goes. */
	ave.fw_state = AVE_FW_HALTED;
	*(u32 *)((char *)coproc + regs.ctrl) = 1;
	*(u32 *)((char *)coproc + regs.boot_arg) = 0x10000;
	mutex_lock(&ave.hw_lock);
	assert(ave_fw_prepare_restart(&ave) == -EAGAIN);
	*(u32 *)((char *)coproc + regs.ctrl) = 0;
	assert(ave_fw_prepare_restart(&ave) == -EAGAIN);	/* CTRL alone is no proof */
	mutex_unlock(&ave.hw_lock);
	assert(!freed && ave.failed_sessions);

	/* Power lost: the encoder buffers are freed, the pool only handed back. */
	*(u32 *)((char *)coproc + regs.boot_arg) = 0;
	stop_seen = power_seen = true;
	pool_mem[0] = 0x5a;
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));
	mutex_unlock(&ave.hw_lock);
	assert(!ave.failed_sessions && freed == 1);
	assert(ave.mctf_pool_changed == 1);	/* written after it stopped: seen at reap */
	assert(ave.mctf_pool_flags == 1UL << AVE_MCTF_POOL_READY);
	assert(ave.mctf_pool_crc_valid &&
	       ave.mctf_pool_crc == crc32_le(~0U, pool_mem, sizeof(pool_mem)));
	assert(ave.mctf_pool[0].cpu == pool_mem);

	/* A session the firmware never saw is freed at once. */
	sess = calloc(1, sizeof(*sess));
	assert(sess);
	sess->hdr.cpu = (void *)1;
	ctx[0].sess = sess;
	ave_sess_destroy(&ctx[0]);
	assert(freed == 2 && !ave.failed_sessions);
}

/* A BOOT_ARG that did not hold its boot value proves nothing: never reap. */
static void unusable_witness(void)
{
	struct ave_session *sess;

	init();
	sess = calloc(1, sizeof(*sess));
	assert(sess);
	sess->handed = true;
	sess->hdr.cpu = (void *)1;
	ctx[0].sess = sess;
	ave.fw_state = AVE_FW_RUNNING;
	ave_sess_destroy(&ctx[0]);
	ave.witness_unusable = true;
	ave.fw_state = AVE_FW_HALTED;
	stop_seen = power_seen = true;
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));	/* restart still allowed on CTRL */
	mutex_unlock(&ave.hw_lock);
	assert(!freed && ave.failed_sessions == sess);
	free(sess);
}

/* An unanswered Close, or frames still out, fail the firmware; fw_open stays. */
static void unconfirmed_close(void)
{
	init();
	owners();
	ave.fw_state = AVE_FW_RUNNING;
	close_result = -ETIMEDOUT;
	ctx[0].mctf = true;
	mutex_lock(&ave.hw_lock);
	ave_session_close(&ctx[0], false);
	mutex_unlock(&ave.hw_lock);
	assert(ave.fw_state == AVE_FW_BROKEN && ctx[0].sess->fw_open);
	assert(!ave.sessions[0]);
	free(ctx[0].sess);
	free(ctx[1].sess);

	init();
	owners();
	ave.fw_state = AVE_FW_RUNNING;
	ctx[1].sess->busy = 1;
	ctx[1].mctf = true;
	mutex_lock(&ave.hw_lock);
	ave_session_close(&ctx[1], false);
	mutex_unlock(&ave.hw_lock);
	assert(ave.fw_state == AVE_FW_BROKEN && !ctx[1].sess->fw_open);
	free(ctx[0].sess);
	free(ctx[1].sess);

	/* An encoder session keeps the firmware running after a refused Close. */
	init();
	owners();
	ave.fw_state = AVE_FW_RUNNING;
	close_result = -ETIMEDOUT;
	ctx[0].mctf = false;
	mutex_lock(&ave.hw_lock);
	ave_session_close(&ctx[0], false);
	mutex_unlock(&ave.hw_lock);
	assert(ave.fw_state == AVE_FW_RUNNING);
	free(ctx[0].sess);
	free(ctx[1].sess);
}

static void set_dapf(u8 *regs, unsigned int idx, u32 ctrl, u64 start, u64 end)
{
	u8 *r = regs + idx * AVE_DAPF_STRIDE;

	writel(ctrl, r + AVE_DAPF_CTRL);
	writeq(start, r + AVE_DAPF_START);
	writeq(end, r + AVE_DAPF_END);
}

/*
 * Pre-start CPU DART filter guard rejects unmapped filters and zero, wrapping,
 * excluded, or disabled ranges.
 */
static void cpu_dart_filter(void)
{
	static const struct ave_variant t8103_v = {
		.regs = &regs,
		.vcbar_mask = GENMASK_ULL(41, 11),
		.vcbar_flags = AVE_COPROC_VCBAR_VALID | AVE_COPROC_VCBAR_M1_LOADER,
		.vcbar_text_phys = true,
		.text_link_cell = 0x423c,
	};
#ifdef TEST_AVE_DATA_ALIAS_HELPER
	/* The M5 Pro/Max: no link cell, a filter of register windows only. */
	static const struct ave_variant t6050_v = {
		.regs = &regs,
		.vcbar_mask = U64_MAX,
		.vcbar_flags = AVE_COPROC_VCBAR_VALID,
	};
#endif
	const u64 text = 0x800a20000ULL, text_last = text + 0x114000 - 1;
	const u64 alias = 0xf00114000ULL;
	u8 dapf_regs[AVE_DAPF_ENTRIES * AVE_DAPF_STRIDE] = {};
	struct ave_dapf_entry e[AVE_DAPF_ENTRIES] = {};
	u64 first = 0, last = 0;

	init();
	ave.variant = &t8103_v;
	ave.text.phys = text;
	ave.text.size = 0x114000;
	ave.data.size = 0x128000;
	ave.data_alias = alias;
	ave.dapf = dapf_regs;
	ave.dapf_phys = 0x267044000ULL;

	set_dapf(dapf_regs, 0, 0x11, text, text_last);
	set_dapf(dapf_regs, 1, 0x33, 0xf00000000ULL, 0xfffffffffULL);
	ave_fw_read_dapf(&ave, e);
	assert(!ave_fw_filter_gap(&ave, e, &first, &last));
	assert(ave_fw_check_filter(&ave) == 0);

	/* Required filter missing or unmapped is refused despite valid handoff. */
	ave.dapf = NULL;
	assert(ave_fw_check_filter(&ave) == -ENODEV);
	ave.variant = &variant;
	assert(ave_fw_check_filter(&ave) == 0);
	ave.variant = &t8103_v;
	ave.dapf = dapf_regs;

	/* Mapped, unprogrammed filter (all-zero entries) is refused as TEXT. */
	memset(dapf_regs, 0, sizeof(dapf_regs));
	ave_fw_read_dapf(&ave, e);
	assert(!strcmp(ave_fw_filter_gap(&ave, e, &first, &last), "TEXT"));
	assert(ave_fw_check_filter(&ave) == -ENODEV);

	set_dapf(dapf_regs, 0, 0x11, text, text_last);
	set_dapf(dapf_regs, 1, 0x33, 0xf00000000ULL, 0xfffffffffULL);
	ave_fw_read_dapf(&ave, e);

	/* Unlinked handoff (zero DATA alias) is refused even with a TEXT-only filter. */
	ave.data_alias = 0;
	assert(!strcmp(ave_fw_filter_gap(&ave, e, &first, &last), "DATA"));
	assert(ave_fw_check_filter(&ave) == -ENODEV);
	set_dapf(dapf_regs, 1, 0, 0, 0);
	ave_fw_read_dapf(&ave, e);
	assert(!strcmp(ave_fw_filter_gap(&ave, e, &first, &last), "DATA"));
	assert(ave_fw_check_filter(&ave) == -ENODEV);

	/* Wrapping and excluded DATA alias (raw DART address, unprogrammed, sleep-cleared). */
	ave.data_alias = U64_MAX - 0x1000ULL;
	set_dapf(dapf_regs, 1, 0x33, 0xf00000000ULL, 0xfffffffffULL);
	ave_fw_read_dapf(&ave, e);
	assert(!strcmp(ave_fw_filter_gap(&ave, e, &first, &last), "DATA"));
	assert(ave_fw_check_filter(&ave) == -ENODEV);

	ave.data_alias = 0x114000ULL;
	assert(!strcmp(ave_fw_filter_gap(&ave, e, &first, &last), "DATA"));
	assert(ave_fw_check_filter(&ave) == -ENODEV);
	ave.data_alias = alias;
	set_dapf(dapf_regs, 1, 0, 0, 0);
	assert(ave_fw_check_filter(&ave) == -ENODEV);
	set_dapf(dapf_regs, 1, 0x30, 0xf00000000ULL, 0xfffffffffULL);
	assert(ave_fw_check_filter(&ave) == -ENODEV);

	/* Sleep-cleared TEXT entry is refused as TEXT. */
	set_dapf(dapf_regs, 1, 0x33, 0xf00000000ULL, 0xfffffffffULL);
	set_dapf(dapf_regs, 0, 0x10, text, text_last);
	ave_fw_read_dapf(&ave, e);
	assert(!strcmp(ave_fw_filter_gap(&ave, e, &first, &last), "TEXT"));
	assert(ave_fw_check_filter(&ave) == -ENODEV);

#ifdef TEST_AVE_DATA_ALIAS_HELPER
	/* No DATA alias is demanded where the firmware has none, filter named or not. */
	ave.variant = &t6050_v;
	ave.data_alias = 0;
	memset(dapf_regs, 0, sizeof(dapf_regs));
	set_dapf(dapf_regs, 0, 0x31, 0x23a3e0c110ULL, 0x23a3e2881fULL);
	set_dapf(dapf_regs, 1, 0x31, 0x23a3e58000ULL, 0x23a3e58003ULL);
	ave_fw_read_dapf(&ave, e);
	assert(!ave_fw_needs_data_alias(&ave));
	assert(!ave_fw_filter_gap(&ave, e, &first, &last));
	assert(ave_fw_check_filter(&ave) == 0);
	ave.dapf = NULL;
	assert(!ave_fw_needs_data_alias(&ave));
	assert(ave_fw_check_filter(&ave) == 0);
	ave.variant = &t8103_v;
	assert(ave_fw_needs_data_alias(&ave));
#endif
}

static unsigned int quarantined(void)
{
	unsigned int n = 0;

	for (struct ave_session *s = ave.failed_sessions; s; s = s->failed_next)
		n++;
	return n;
}

/*
 * One session stays open, so the coprocessor never powers off and every
 * session stopped beside it stays quarantined. Starting and stopping
 * another one in the free slot again and again must not keep all their
 * memory: once AVE_MAX_SESSIONS stopped sessions wait for the power loss,
 * attaching one more is refused before the firmware is given anything.
 * Ending the last session and losing power gives all of it back.
 */
static void quarantine_churn(void)
{
	unsigned int started = 0, refused = 0;
	int ret;

	init();
	owners();
	/* Session 1 stops; session 0 keeps encoding. */
	mutex_lock(&ave.hw_lock);
	ave_session_close(&ctx[1], false);
	mutex_unlock(&ave.hw_lock);
	ctx[1].sess->hdr.cpu = NULL;
	ave_sess_destroy(&ctx[1]);
	assert(quarantined() == 1 && !halts);

	for (unsigned int i = 0; i < 8; i++) {
		ctx[1].sess = calloc(1, sizeof(*ctx[1].sess));
		assert(ctx[1].sess);
		ctx[1].sess->p.slots = 2;
		ctx[1].sess->p.codec = AVE_CODEC_H264;
		submit_ctx = &ctx[1];
		mutex_lock(&ave.hw_lock);
		ret = ave_session_attach(&ctx[1]);
		if (!ret) {
			started++;
			assert(ctx[1].sess->handed && ave.sessions[1] == &ctx[1]);
			ave_session_close(&ctx[1], false);
		} else {
			refused++;
			assert(ret == -EBUSY && !ctx[1].sess->handed && !ave.sessions[1]);
		}
		mutex_unlock(&ave.hw_lock);
		ave_sess_destroy(&ctx[1]);
		/* What waits for the power loss stays bounded. */
		assert(quarantined() <= AVE_MAX_SESSIONS);
	}
	assert(started == AVE_MAX_SESSIONS - 1 && refused == 8 - started);
	assert(ave.failed_count == AVE_MAX_SESSIONS && !halts);

	/* The last session ends; once the power is gone, everything goes back. */
	mutex_lock(&ave.hw_lock);
	ave_session_close(&ctx[0], false);
	mutex_unlock(&ave.hw_lock);
	assert(halts == 1);
	ctx[0].sess->hdr.cpu = NULL;
	ave_sess_destroy(&ctx[0]);
	*(u32 *)((char *)coproc + regs.ctrl) = 0;
	*(u32 *)((char *)coproc + regs.boot_arg) = 0;
	stop_seen = power_seen = true;
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));
	mutex_unlock(&ave.hw_lock);
	assert(!ave.failed_sessions && !ave.failed_count);

	/* A new session is admitted again. */
	ctx[1].sess = calloc(1, sizeof(*ctx[1].sess));
	assert(ctx[1].sess);
	ctx[1].sess->p.slots = 2;
	ctx[1].sess->p.codec = AVE_CODEC_H264;
	mutex_lock(&ave.hw_lock);
	assert(!ave_session_attach(&ctx[1]));
	ave_session_close(&ctx[1], false);
	mutex_unlock(&ave.hw_lock);
	ave_sess_destroy(&ctx[1]);
	assert(ave.failed_count == 1);
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));
	mutex_unlock(&ave.hw_lock);
	assert(!ave.failed_sessions && !ave.failed_count);
}

/*
 * Without a reset proof the reap keeps every stopped session for the whole
 * boot, so sessions started one at a time would pile up with none running
 * beside them. There the limit holds with no session running too.
 */
static void quarantine_no_witness(void)
{
	unsigned int started = 0, refused = 0;
	int ret;

	init();
	ave.fw_state = AVE_FW_HALTED;
	ave.witness_unusable = true;
	for (unsigned int i = 0; i < 8; i++) {
		ctx[0].sess = calloc(1, sizeof(*ctx[0].sess));
		assert(ctx[0].sess);
		ctx[0].sess->p.slots = 2;
		ctx[0].sess->p.codec = AVE_CODEC_H264;
		submit_ctx = &ctx[0];
		mutex_lock(&ave.hw_lock);
		/* The restart's reap has no proof and keeps the list. */
		ave_sess_reap(&ave);
		ret = ave_session_attach(&ctx[0]);
		if (!ret) {
			started++;
			ave_session_close(&ctx[0], false);	/* the last one: halt */
		} else {
			refused++;
			assert(ret == -EBUSY && !ctx[0].sess->handed && !ave.sessions[0]);
		}
		mutex_unlock(&ave.hw_lock);
		ave_sess_destroy(&ctx[0]);
		assert(quarantined() <= AVE_MAX_SESSIONS && !ave_session_count(&ave));
	}
	assert(started == AVE_MAX_SESSIONS && refused == 8 - started);
	assert(ave.failed_count == AVE_MAX_SESSIONS && halts == AVE_MAX_SESSIONS);

	/* Test cleanup only: a proof this firmware never gives. */
	ave.witness_unusable = false;
	stop_seen = power_seen = true;
	mutex_lock(&ave.hw_lock);
	ave_sess_reap(&ave);
	mutex_unlock(&ave.hw_lock);
	assert(!ave.failed_sessions && !ave.failed_count);
}

#ifdef TEST_AVE_DUAL_ENGINE
/*
 * Synthetic T8110 DART register bank tests for ave_dart_audit() and
 * ave_dart_classify(): valid alternate SID, valid single-hop remap,
 * mismatched FOUR_LEVEL depth (BUG-AVE-1a), self-remap (BUG-AVE-1b),
 * and unavailable owning endpoint.
 */
static void dart_stream_audit(void)
{
	const u32 tcr_3l = AVE_DART_TCR_TRANSLATE;
	const u32 tcr_4l = AVE_DART_TCR_TRANSLATE | AVE_DART_TCR_FOUR_LEVEL;
	const u32 root = 0x40001;
	const u32 bad_root = 0x40000;
	u8 regs[0x1800];

	/* Valid alternate SID (3-level) + valid single-hop remap onto own SID 2. */
	init();
	memset(regs, 0, sizeof(regs));
	*(u32 *)(regs + AVE_DART_PARAMS4) = 16;
	*(u32 *)(regs + AVE_DART_TCR(2)) = tcr_3l;
	*(u32 *)(regs + AVE_DART_TTBR(2)) = root;
	*(u32 *)(regs + AVE_DART_TCR(5)) = tcr_3l;
	*(u32 *)(regs + AVE_DART_TTBR(5)) = root;
	*(u32 *)(regs + AVE_DART_TCR(7)) = AVE_DART_TCR_REMAP_EN | (2U << 8);
	ave.n_darts = 1;
	ave.dart_regs[0] = regs;
	ave.dart_sid[0] = 2;
	ave.dart_sid_mask[0] = BIT(2);
	assert(!ave_dart_audit(&ave, "valid-3l"));

	/* Valid 4-level owning + alternate SID + single-hop remap. */
	*(u32 *)(regs + AVE_DART_TCR(2)) = tcr_4l;
	*(u32 *)(regs + AVE_DART_TCR(5)) = tcr_4l;
	assert(!ave_dart_audit(&ave, "valid-4l"));

	/* Mismatched FOUR_LEVEL depth on secondary translating SID (BUG-AVE-1a). */
	*(u32 *)(regs + AVE_DART_TCR(5)) = tcr_3l;
	assert(ave_dart_audit(&ave, "depth-mismatch-3l-vs-4l") == -EPERM);
	*(u32 *)(regs + AVE_DART_TCR(2)) = tcr_3l;
	*(u32 *)(regs + AVE_DART_TCR(5)) = tcr_4l;
	assert(ave_dart_audit(&ave, "depth-mismatch-4l-vs-3l") == -EPERM);

	/* Self-remap on owning SID (BUG-AVE-1b). */
	memset(regs, 0, sizeof(regs));
	*(u32 *)(regs + AVE_DART_PARAMS4) = 16;
	*(u32 *)(regs + AVE_DART_TCR(2)) = AVE_DART_TCR_REMAP_EN | (2U << 8);
	*(u32 *)(regs + AVE_DART_TTBR(2)) = root;
	assert(ave_dart_audit(&ave, "self-remap") == -EPERM);

	/* Unavailable endpoint: own stream OFF while secondary remaps or translates. */
	memset(regs, 0, sizeof(regs));
	*(u32 *)(regs + AVE_DART_PARAMS4) = 16;
	*(u32 *)(regs + AVE_DART_TCR(7)) = AVE_DART_TCR_REMAP_EN | (2U << 8);
	assert(ave_dart_audit(&ave, "own-off-remap") == -EPERM);
	*(u32 *)(regs + AVE_DART_TCR(7)) = tcr_3l;
	*(u32 *)(regs + AVE_DART_TTBR(7)) = 0;
	assert(ave_dart_audit(&ave, "own-off-translate") == -EPERM);

	/* Unavailable endpoint: own stream has invalid TTBR (bit 0 clear). */
	memset(regs, 0, sizeof(regs));
	*(u32 *)(regs + AVE_DART_PARAMS4) = 16;
	*(u32 *)(regs + AVE_DART_TCR(2)) = tcr_3l;
	*(u32 *)(regs + AVE_DART_TTBR(2)) = bad_root;
	assert(ave_dart_audit(&ave, "own-invalid-ttbr") == -EPERM);

	/* Unavailable endpoint: own stream out of DART SID range. */
	memset(regs, 0, sizeof(regs));
	*(u32 *)(regs + AVE_DART_PARAMS4) = 2;
	*(u32 *)(regs + AVE_DART_TCR(1)) = AVE_DART_TCR_REMAP_EN | (2U << 8);
	assert(ave_dart_audit(&ave, "own-oob") == -EPERM);
}

static u64 host_dart_tbl[6][2048];

static const u64 *host_dart_map_tbl(phys_addr_t phys)
{
	switch (phys) {
	case 0x100000:
		return host_dart_tbl[0];
	case 0x104000:
		return host_dart_tbl[1];
	case 0x108000:
		return host_dart_tbl[2];
	case 0x200000:
		return host_dart_tbl[3];
	case 0x204000:
		return host_dart_tbl[4];
	case 0x208000:
		return host_dart_tbl[5];
	default:
		return NULL;
	}
}

static u64 host_dart2_tbl(phys_addr_t phys)
{
	return AVE_DART2_PTE_VALID |
	       (((u64)phys >> AVE_DART2_PTE_ADDR_SHIFT) &
		AVE_DART2_PTE_ADDR_MASK);
}

static u64 host_dart2_pte(phys_addr_t phys, bool ro, bool no_read)
{
	u64 pte = AVE_DART2_PTE_VALID | AVE_DART2_PTE_SUBPAGE_END |
		  (((u64)phys >> AVE_DART2_PTE_ADDR_SHIFT) &
		   AVE_DART2_PTE_ADDR_MASK);

	if (ro)
		pte |= AVE_DART2_PTE_NO_WRITE;
	if (no_read)
		pte |= AVE_DART2_PTE_NO_READ;
	return pte;
}

static u32 host_dart_ttbr(phys_addr_t phys)
{
	return (((u32)(phys >> AVE_DART_TTBR_SHIFT)) <<
		AVE_DART_TTBR_ADDR_SHIFT) | AVE_DART_TTBR_VALID;
}

/*
 * Strict T6031 dual-bank DART audit: requires exactly 2 mapped banks with zero
 * map errors, exact SID 0 owner translating, matching TTBR root and FOUR_LEVEL
 * table depth across both banks, live DART2 PTE effective permissions (RO TEXT,
 * RW DATA), zero attached OFF streams, and zero unsafe SIDs.
 */
static phys_addr_t host_dart_iova_to_phys(struct iommu_domain *dom, dma_addr_t iova)
{
	if (!dom)
		return 0;
	if (iova == 0x1000000c000ULL)
		return dom->type == 1 ? 0x3000c000 : 0x2000c000;
	if (iova == 0x10000010000ULL)
		return dom->type == 1 ? 0x30010000 : 0x20010000;
	return 0;
}

static void t6031_strict_dart_audit(void)
{
	static const struct ave_variant strict_variant = {
		.regs = &regs,
		.vcbar_mask = ~0ULL,
		.vcbar_flags = AVE_COPROC_VCBAR_VALID,
		.expected_darts = 2,
		.require_local_crc = true,
		.strict_reply = true,
	};
	struct iommu_domain strict_dom = { .type = 0 };
	const u32 tcr_3l = AVE_DART_TCR_TRANSLATE;
	const u32 tcr_4l = AVE_DART_TCR_TRANSLATE | AVE_DART_TCR_FOUR_LEVEL;
	const u32 root0 = host_dart_ttbr(0x100000);
	const u32 root1 = host_dart_ttbr(0x200000);
	u8 bank0[0x1800], bank1[0x1800];

	init();
	memset(host_dart_tbl, 0, sizeof(host_dart_tbl));
	test_dart_map_tbl = host_dart_map_tbl;
	test_iova_to_phys = host_dart_iova_to_phys;
	ave.variant = &strict_variant;
	ave.domain = &strict_dom;
	ave.text.iova = 0x10000000000ULL;
	ave.text.phys = 0x20000000;
	ave.text.size = 2 * SZ_16K;
	ave.data.iova = 0x10000008000ULL;
	ave.data.phys = 0x20008000;
	ave.data.size = SZ_16K;
	ave.ipc.dma = 0x1000000c000ULL;
	ave.ipc.size = SZ_16K;
	ave.boot_cfg.dma = 0x10000010000ULL;
	ave.boot_cfg.size = SZ_16K;
	/* Populate valid 4-level (root[16]->mid[0]->leaf) and 3-level (root[0]->leaf). */
	host_dart_tbl[0][16] = host_dart2_tbl(0x104000);
	host_dart_tbl[0][0] = host_dart2_tbl(0x108000);
	host_dart_tbl[1][0] = host_dart2_tbl(0x108000);
	host_dart_tbl[2][0] = host_dart2_pte(ave.text.phys, true, false);
	host_dart_tbl[2][1] = host_dart2_pte(ave.text.phys + SZ_16K, true, false);
	host_dart_tbl[2][2] = host_dart2_pte(ave.data.phys, false, false);
	host_dart_tbl[2][3] = host_dart2_pte(0x2000c000, false, false);
	host_dart_tbl[2][4] = host_dart2_pte(0x20010000, false, false);

	memset(bank0, 0, sizeof(bank0));
	memset(bank1, 0, sizeof(bank1));
	*(u32 *)(bank0 + AVE_DART_PARAMS4) = 16;
	*(u32 *)(bank1 + AVE_DART_PARAMS4) = 16;
	*(u32 *)(bank0 + AVE_DART_ENABLE) = BIT(0);
	*(u32 *)(bank1 + AVE_DART_ENABLE) = BIT(0);
	*(u32 *)(bank0 + AVE_DART_TCR(0)) = tcr_4l;
	*(u32 *)(bank0 + AVE_DART_TTBR(0)) = root0;
	*(u32 *)(bank1 + AVE_DART_TCR(0)) = tcr_4l;
	*(u32 *)(bank1 + AVE_DART_TTBR(0)) = root0;
	ave.dart_regs[0] = bank0;
	ave.dart_regs[1] = bank1;
	ave.dart_sid[0] = 0;
	ave.dart_sid[1] = 0;
	ave.dart_sid_mask[0] = BIT(0);
	ave.dart_sid_mask[1] = BIT(0);

	/* 0, 1, or 3 mapped banks and map errors are all rejected. */
	ave.n_darts = 0;
	assert(ave_dart_audit(&ave, "strict-0-banks") == -EPERM);
	ave.n_darts = 1;
	assert(ave_dart_audit(&ave, "strict-1-bank") == -EPERM);
	ave.n_darts = 3;
	assert(ave_dart_audit(&ave, "strict-3-banks") == -EPERM);
	ave.n_darts = 2;
	ave.dart_map_err = true;
	assert(ave_dart_audit(&ave, "strict-map-err") == -EPERM);
	ave.dart_map_err = false;

	/* Before boot, debugfs can check the banks but cannot verify IPC yet. */
	ave.fw_state = AVE_FW_OFF;
	ave.ipc.size = 0;
	ave.boot_cfg.size = 0;
	assert(ave_dart_audit_debugfs(&ave) == -ENODATA);
	assert(ave_dart_audit(&ave, "before start") == -EPERM);
	*(u32 *)(bank1 + AVE_DART_ENABLE) = 0;
	assert(ave_dart_audit_debugfs(&ave) == -EPERM);
	*(u32 *)(bank1 + AVE_DART_ENABLE) = BIT(0);
	ave.fw_state = AVE_FW_RUNNING;
	assert(ave_dart_audit_debugfs(&ave) == -EPERM);
	ave.ipc.size = SZ_16K;
	ave.boot_cfg.size = SZ_16K;
	assert(!ave_dart_audit_debugfs(&ave));

	/* Both banks matching 4-level and 3-level with RO TEXT and RW DATA pass. */
	assert(!ave_dart_audit(&ave, "strict-valid-4l"));
	*(u32 *)(bank0 + AVE_DART_TCR(0)) = tcr_3l;
	*(u32 *)(bank1 + AVE_DART_TCR(0)) = tcr_3l;
	assert(!ave_dart_audit(&ave, "strict-valid-3l"));

	/* Nonzero DART owner (e.g. SID 1 or SID 15) is strictly rejected. */
	*(u32 *)(bank0 + AVE_DART_TCR(15)) = tcr_3l;
	*(u32 *)(bank0 + AVE_DART_TTBR(15)) = root0;
	*(u32 *)(bank1 + AVE_DART_TCR(15)) = tcr_3l;
	*(u32 *)(bank1 + AVE_DART_TTBR(15)) = root0;
	ave.dart_sid[0] = 15;
	ave.dart_sid[1] = 15;
	ave.dart_sid_mask[0] = BIT(15);
	ave.dart_sid_mask[1] = BIT(15);
	assert(ave_dart_audit(&ave, "strict-nonzero-owner") == -EPERM);
	ave.dart_sid[0] = 0;
	ave.dart_sid[1] = 0;
	assert(ave_dart_audit(&ave, "strict-mask-no-sid0") == -EPERM);
	*(u32 *)(bank0 + AVE_DART_TCR(15)) = 0;
	*(u32 *)(bank0 + AVE_DART_TTBR(15)) = 0;
	*(u32 *)(bank1 + AVE_DART_TCR(15)) = 0;
	*(u32 *)(bank1 + AVE_DART_TTBR(15)) = 0;
	ave.dart_sid_mask[0] = BIT(0);
	ave.dart_sid_mask[1] = BIT(0);

	/* Effective TEXT permission checks: writable, non-readable, or misrouted TEXT fail. */
	host_dart_tbl[2][1] = host_dart2_pte(ave.text.phys + SZ_16K, false, false);
	assert(ave_dart_audit(&ave, "strict-writable-text") == -EPERM);
	host_dart_tbl[2][1] = host_dart2_pte(ave.text.phys + SZ_16K, true, true);
	assert(ave_dart_audit(&ave, "strict-noread-text") == -EPERM);
	host_dart_tbl[2][1] = host_dart2_pte(ave.text.phys + 4 * SZ_16K, true, false);
	assert(ave_dart_audit(&ave, "strict-misrouted-text") == -EPERM);
	host_dart_tbl[2][1] = host_dart2_pte(ave.text.phys + SZ_16K, true, false);

	/* Read-only DATA or missing segment sizing fail closed. */
	host_dart_tbl[2][2] = host_dart2_pte(ave.data.phys, true, false);
	assert(ave_dart_audit(&ave, "strict-ro-data") == -EPERM);
	host_dart_tbl[2][2] = host_dart2_pte(ave.data.phys, false, false);
	ave.text.size = 0;
	assert(ave_dart_audit(&ave, "strict-empty-text") == -EPERM);
	ave.text.size = 2 * SZ_16K;
	ave.data.size = 0;
	assert(ave_dart_audit(&ave, "strict-empty-data") == -EPERM);
	ave.data.size = SZ_16K;

	/* Cross-bank TTBR root mismatch and table-depth mismatch are rejected. */
	*(u32 *)(bank1 + AVE_DART_TTBR(0)) = root1;
	assert(ave_dart_audit(&ave, "strict-root-mismatch") == -EPERM);
	*(u32 *)(bank1 + AVE_DART_TTBR(0)) = root0;
	*(u32 *)(bank1 + AVE_DART_TCR(0)) = tcr_4l;
	assert(ave_dart_audit(&ave, "strict-depth-mismatch") == -EPERM);
	*(u32 *)(bank1 + AVE_DART_TCR(0)) = tcr_3l;

	/* Attached OFF stream (owner or secondary) is rejected under strict mode. */
	*(u32 *)(bank0 + AVE_DART_TCR(0)) = 0;
	assert(ave_dart_audit(&ave, "strict-own-off") == -EPERM);
	*(u32 *)(bank0 + AVE_DART_TCR(0)) = tcr_3l;
	ave.dart_sid_mask[1] = BIT(0) | BIT(1);
	assert(ave_dart_audit(&ave, "strict-attached-off") == -EPERM);
	ave.dart_sid_mask[1] = BIT(0);

	/* Attached SID outside PARAMS4 SID count is rejected. */
	*(u32 *)(bank0 + AVE_DART_PARAMS4) = 1;
	ave.dart_sid_mask[0] = BIT(0) | BIT(1);
	assert(ave_dart_audit(&ave, "strict-mask-oob") == -EPERM);
	*(u32 *)(bank0 + AVE_DART_PARAMS4) = 16;
	ave.dart_sid_mask[0] = BIT(0);

	/* Disabled hardware stream bit on either bank is rejected. */
	*(u32 *)(bank1 + AVE_DART_ENABLE) = 0;
	assert(ave_dart_audit(&ave, "strict-stream-disabled") == -EPERM);
	*(u32 *)(bank1 + AVE_DART_ENABLE) = BIT(0);

	/* Stale root missing current-domain IPC or boot_cfg (or RO IPC) is rejected. */
	host_dart_tbl[2][3] = 0;
	assert(ave_dart_audit(&ave, "strict-stale-root-missing-ipc") == -EPERM);
	host_dart_tbl[2][3] = host_dart2_pte(0x2000c000, true, false);
	assert(ave_dart_audit(&ave, "strict-ro-ipc") == -EPERM);
	host_dart_tbl[2][3] = host_dart2_pte(0x2000c000, false, false);
	host_dart_tbl[2][4] = 0;
	assert(ave_dart_audit(&ave, "strict-stale-root-missing-boot-cfg") == -EPERM);
	host_dart_tbl[2][4] = host_dart2_pte(0x20010000, false, false);

	/* Bypass on any secondary SID (e.g. SID 15) is rejected. */
	*(u32 *)(bank1 + AVE_DART_TCR(15)) = AVE_DART_TCR_BYPASS;
	assert(ave_dart_audit(&ave, "strict-sid15-bypass") == -EPERM);
	test_dart_map_tbl = NULL;
	test_iova_to_phys = NULL;
}

/*
 * Dual-engine T6031 isolation: ave0 fault, teardown, runtime suspend, and
 * cold-start power cycle leave an active ave1 instance, its DART banks,
 * its session, its in-flight frame completion, and its runtime/sleep PM
 * lifecycle completely untouched.
 */
static void dual_engine_independent_pm(void)
{
	static const struct ave_variant t6031_v = {
		.regs = &regs,
		.vcbar_mask = ~0ULL,
		.vcbar_flags = AVE_COPROC_VCBAR_VALID,
		.expected_darts = 2,
		.require_local_crc = true,
		.strict_reply = true,
	};
	struct ave_dev ave1 = {};
	struct device dev1 = {};
	struct ave_ctx ctx1 = {};
	struct v4l2_m2m_ctx m2m1 = {};
	u64 coproc1[4] = {};
	struct iommu_domain dom0 = { .type = 0 }, dom1 = { .type = 1 };
	u32 mailbox1[16] = {};
	u8 d0[2][0x1800], d1[2][0x1800];
	const u32 tcr = AVE_DART_TCR_TRANSLATE | AVE_DART_TCR_FOUR_LEVEL;
	const u32 root0 = host_dart_ttbr(0x100000);
	const u32 root1 = host_dart_ttbr(0x200000);

	init();
	memset(host_dart_tbl, 0, sizeof(host_dart_tbl));
	test_dart_map_tbl = host_dart_map_tbl;
	test_iova_to_phys = host_dart_iova_to_phys;
	ave.variant = &t6031_v;
	ave.domain = &dom0;
	ave.text.iova = 0x10000000000ULL;
	ave.text.phys = 0x20000000;
	ave.text.size = SZ_16K;
	ave.data.iova = 0x10000004000ULL;
	ave.data.phys = 0x20004000;
	ave.data.size = SZ_16K;
	ave.ipc.dma = 0x1000000c000ULL;
	ave.ipc.size = SZ_16K;
	*(u64 *)((char *)coproc + regs.vcbar) = ave.text.iova | AVE_COPROC_VCBAR_VALID;
	host_dart_tbl[0][16] = host_dart2_tbl(0x104000);
	host_dart_tbl[1][0] = host_dart2_tbl(0x108000);
	host_dart_tbl[2][0] = host_dart2_pte(ave.text.phys, true, false);
	host_dart_tbl[2][1] = host_dart2_pte(ave.data.phys, false, false);
	host_dart_tbl[2][3] = host_dart2_pte(0x2000c000, false, false);

	ave1.domain = &dom1;
	ave1.text.iova = 0x10000000000ULL;
	ave1.text.phys = 0x30000000;
	ave1.text.size = SZ_16K;
	ave1.data.iova = 0x10000004000ULL;
	ave1.data.phys = 0x30004000;
	ave1.data.size = SZ_16K;
	ave1.ipc.dma = 0x1000000c000ULL;
	ave1.ipc.size = SZ_16K;
	host_dart_tbl[3][16] = host_dart2_tbl(0x204000);
	host_dart_tbl[4][0] = host_dart2_tbl(0x208000);
	host_dart_tbl[5][0] = host_dart2_pte(ave1.text.phys, true, false);
	host_dart_tbl[5][1] = host_dart2_pte(ave1.data.phys, false, false);
	host_dart_tbl[5][3] = host_dart2_pte(0x3000c000, false, false);

	memset(d0, 0, sizeof(d0));
	memset(d1, 0, sizeof(d1));
	for (unsigned int i = 0; i < 2; i++) {
		*(u32 *)(d0[i] + AVE_DART_PARAMS4) = 16;
		*(u32 *)(d0[i] + AVE_DART_ENABLE) = BIT(0);
		*(u32 *)(d0[i] + AVE_DART_TCR(0)) = tcr;
		*(u32 *)(d0[i] + AVE_DART_TTBR(0)) = root0;
		ave.dart_regs[i] = d0[i];
		ave.dart_sid[i] = 0;
		ave.dart_sid_mask[i] = BIT(0);

		*(u32 *)(d1[i] + AVE_DART_PARAMS4) = 16;
		*(u32 *)(d1[i] + AVE_DART_ENABLE) = BIT(0);
		*(u32 *)(d1[i] + AVE_DART_TCR(0)) = tcr;
		*(u32 *)(d1[i] + AVE_DART_TTBR(0)) = root1;
		ave1.dart_regs[i] = d1[i];
		ave1.dart_sid[i] = 0;
		ave1.dart_sid_mask[i] = BIT(0);
	}
	ave.n_darts = 2;

	ave1.dev = &dev1;
	dev1.drvdata = &ave1;
	ave1.variant = &t6031_v;
	ave1.layout = &test_layout;
	ave1.coproc = coproc1;
	ave1.mbox = mailbox1;
	*(u64 *)((char *)coproc1 + regs.vcbar) = ave1.text.iova | AVE_COPROC_VCBAR_VALID;
	*(u32 *)((char *)coproc1 + regs.ctrl) = AVE_COPROC_CTRL_RUN;
	*(u32 *)((char *)coproc1 + regs.boot_arg) = AVE_COPROC_BOOT_ARG_VALUE;
	ave1.fw_state = AVE_FW_RUNNING;
	ave1.ring[0].slots = 4;
	ave1.ipc_fw_base = 0x5678;
	ave1.n_darts = 2;

	ctx1.ave = &ave1;
	ctx1.fh.m2m_ctx = &m2m1;
	m2m1.src.type = 1;
	m2m1.src.priv = &ctx1;
	m2m1.dst.priv = &ctx1;
	ctx1.sess = calloc(1, sizeof(*ctx1.sess));
	assert(ctx1.sess);
	ctx1.sess->handed = true;
	ctx1.sess->fw_open = true;
	ctx1.sess->p.slots = 2;
	ctx1.sess->p.codec = AVE_CODEC_HEVC;
	ctx1.sess->hdr.cpu = (void *)1;
	ctx1.sess->client = 1;
	ctx1.sess->slot[0].busy = true;
	ctx1.sess->slot[0].issue_gen = 1;
	ctx1.sess->busy = 1;
	ave1.sessions[0] = &ctx1;
	dev1.refs = 1;

	owners();
	assert(!ave_dart_audit(&ave, "dual-ave0-start"));
	assert(!ave_dart_audit(&ave1, "dual-ave1-start"));

	/* Wedge, tear down, runtime-suspend and power-cycle ave0. */
	assert(!ave_inject_wedge(&ave, 1));
	assert(ave.fw_state == AVE_FW_BROKEN);
	assert(ave1.fw_state == AVE_FW_RUNNING);
	ave_poll_work(&ctx[0].poll_work.work);
	ave_poll_work(&ctx[1].poll_work.work);
	assert(!dev.refs && dev1.refs == 1);
	assert(!ave_runtime_suspend(&dev));
	assert(ave.fw_state == AVE_FW_RECOVERING);
	assert(ave1.fw_state == AVE_FW_RUNNING);
	assert(readl(ave1.coproc + regs.ctrl) == AVE_COPROC_CTRL_RUN);
	assert(ave1.sessions[0] == &ctx1 && !ctx1.failed);
	assert(!ave_dart_audit(&ave1, "dual-ave1-during-ave0-suspend"));

	*(u32 *)(ave.coproc + regs.boot_arg) = 0;
	power_seen = true;
	mutex_lock(&ave.hw_lock);
	assert(!ave_fw_prepare_restart(&ave));
	mutex_unlock(&ave.hw_lock);
	assert(ave.fw_state == AVE_FW_HALTED && freed == 2);

	/* ave1 still completes its in-flight frame and suspends/resumes cleanly. */
	assert(ave1.fw_state == AVE_FW_RUNNING && !ave1.failed_sessions);
	assert(!ave_dart_audit(&ave1, "dual-ave1-after-ave0-restart"));
	mutex_lock(&ave1.hw_lock);
	assert(ctx1.sess->busy == 1 && !ctx1.sess->done_count);
	ave_sess_reply(&ave1, &(struct ave_reply) {
		.op = AVE_OP_PROCESS, .client = ctx1.sess->client,
		.subtype = ave1.layout->process_subtype, .bytes = 0x50,
	});
	assert(!ctx1.sess->busy && ctx1.sess->slot[0].done);
	assert(ctx1.sess->done_count == 1 && ctx1.ready == 1);
	ave_session_close(&ctx1, false);
	mutex_unlock(&ave1.hw_lock);
	assert(!ave1.sessions[0]);
	ave_sess_destroy(&ctx1);
	assert(ave1.failed_sessions && !ctx1.sess);
	assert(!ave_suspend(&dev1));
	assert(ave1.fw_state == AVE_FW_HALTED);
	assert(!ave_resume(&dev1));
	*(u32 *)(ave1.coproc + regs.ctrl) = 0;
	*(u32 *)(ave1.coproc + regs.boot_arg) = 0;
	mutex_lock(&ave1.hw_lock);
	assert(!ave_fw_prepare_restart(&ave1));
	mutex_unlock(&ave1.hw_lock);
	assert(!ave1.failed_sessions && freed == 3);
	test_dart_map_tbl = NULL;
}

static void build_9003_reply(u8 *msg, u16 op, u64 client, u32 subtype, u32 status)
{
	memset(msg, 0, 0x50);
	put_unaligned_le16(op, msg);
	put_unaligned_le64(client, msg + 0x10);
	put_unaligned_le32(subtype, msg + 0x20);
	put_unaligned_le32(status, msg + 0x40);
}

/*
 * Strict reply freshness and provenance: slot reuse requires a Complete drain
 * barrier, nonzero-status Process replies fail as -EPROTO without retiring the
 * slot, un-drained reused slots cannot retire, and scalar replies must match
 * expected client and subtype.
 */
static void t6031_reply_freshness(void)
{
	static const struct ave_variant strict_v = {
		.regs = &regs,
		.vcbar_mask = ~0ULL,
		.vcbar_flags = AVE_COPROC_VCBAR_VALID,
		.expected_darts = 2,
		.require_local_crc = true,
		.strict_reply = true,
	};
	static const struct ave_fw_abi strict_abi = {
		.transport = &test_transport,
		.parse_reply = ave_reply_9003,
	};
	static const struct ave_fw_layout strict_layout = {
		.abi = &strict_abi,
		.encode_ready = true,
		.max_slots = 2,
		.process_subtype = 0x13,
	};
	struct vb2_v4l2_buffer src0 = {}, src1 = {};
	void *mem0, *mem1;

	init();
	ave.variant = &strict_v;
	ave.layout = &strict_layout;
	owners();
	ctx[0].sess->client = 0x100;
	mem0 = ave_vb2_memops.alloc(&src0.vb2_buf, &dev, SZ_16K);
	mem1 = ave_vb2_memops.alloc(&src1.vb2_buf, &dev, SZ_16K);
	assert(!IS_ERR(mem0) && !IS_ERR(mem1));
	src0.vb2_buf.planes[0].mem_priv = mem0;
	src1.vb2_buf.planes[0].mem_priv = mem1;

	/* First issue on slot 0 needs no Complete barrier. */
	submit_ctx = &ctx[0];
	submit_slot = 0;
	mutex_lock(&ave.hw_lock);
	assert(!ave_cmd_process(&ctx[0], 0, &src0, 0, 0, false, false));
	mutex_unlock(&ave.hw_lock);
	assert(completes == 0 && settles == 0);
	assert(ctx[0].sess->slot[0].issue_gen == 1);
	assert(ctx[0].sess->slot[0].drained_gen == 0);
	assert(ctx[0].sess->slot[0].busy && ctx[0].sess->busy == 1);

	/* Nonzero-status Process reply fails closed (-EPROTO) and does not retire. */
	build_9003_reply(ave.msg, AVE_OP_PROCESS, 0x100, 0x13, 0xdeadbeefU);
	ave.msg_len = 0x50;
	assert(ave_ipc_dispatch(&ave) == -EPROTO);
	assert(ctx[0].sess->slot[0].busy && !ctx[0].sess->slot[0].done);
	assert(ctx[0].sess->busy == 1 && !ctx[0].sess->done_count && !ctx[0].ready);

	/* Direct nonzero-status ave_sess_reply() also refuses retirement. */
	ave_sess_reply(&ave, &(struct ave_reply) {
		.op = AVE_OP_PROCESS, .client = 0x100, .subtype = 0x13,
		.status = 1, .bytes = 0x50,
	});
	assert(ctx[0].sess->slot[0].busy && !ctx[0].sess->slot[0].done);

	/* Valid status-0 Process reply retires first issue cleanly. */
	build_9003_reply(ave.msg, AVE_OP_PROCESS, 0x100, 0x13, 0);
	ave.msg_len = 0x50;
	assert(!ave_ipc_dispatch(&ave));
	assert(!ctx[0].sess->slot[0].busy && ctx[0].sess->slot[0].done);
	assert(!ctx[0].sess->busy && ctx[0].sess->done_count == 1 && ctx[0].ready == 1);
	ctx[0].sess->slot[0].done = false;
	ctx[0].sess->done_count = 0;
	ctx[0].ready = 0;
	ave_vb2_put(ctx[0].sess->slot[0].input_mem);
	ctx[0].sess->slot[0].input_mem = NULL;

	/* Slot reuse fails closed if Complete or settle barrier fails. */
	complete_result = -ETIMEDOUT;
	mutex_lock(&ave.hw_lock);
	assert(ave_cmd_process(&ctx[0], 0, &src1, 0, 0, false, false) == -ETIMEDOUT);
	mutex_unlock(&ave.hw_lock);
	assert(completes == 1 && settles == 0);
	assert(ctx[0].sess->slot[0].issue_gen == 1 && ctx[0].sess->slot[0].drained_gen == 0);
	assert(!ctx[0].sess->slot[0].busy);

	complete_result = 0;
	settle_result = -EIO;
	mutex_lock(&ave.hw_lock);
	assert(ave_cmd_process(&ctx[0], 0, &src1, 0, 0, false, false) == -EIO);
	mutex_unlock(&ave.hw_lock);
	assert(completes == 2 && settles == 1);
	assert(ctx[0].sess->slot[0].issue_gen == 1 && ctx[0].sess->slot[0].drained_gen == 0);
	assert(!ctx[0].sess->slot[0].busy);

	/* Healthy barrier drains prior gen, reissues slot 0, and allows retirement. */
	settle_result = 0;
	mutex_lock(&ave.hw_lock);
	assert(!ave_cmd_process(&ctx[0], 0, &src1, 0, 0, false, false));
	mutex_unlock(&ave.hw_lock);
	assert(completes == 3 && settles == 2);
	assert(ctx[0].sess->slot[0].drained_gen == 1);
	assert(ctx[0].sess->slot[0].issue_gen == 2);
	assert(ctx[0].sess->slot[0].busy && ctx[0].sess->busy == 1);

	build_9003_reply(ave.msg, AVE_OP_PROCESS, 0x100, 0x13, 0);
	ave.msg_len = 0x50;
	assert(!ave_ipc_dispatch(&ave));
	assert(!ctx[0].sess->slot[0].busy && ctx[0].sess->slot[0].done);
	assert(!ctx[0].sess->busy && ctx[0].sess->done_count == 1 && ctx[0].ready == 1);
	ave_vb2_put(ctx[0].sess->slot[0].input_mem);
	ctx[0].sess->slot[0].input_mem = NULL;

	/* Synthetic un-drained reuse (issue_gen=2, drained_gen=0) cannot retire. */
	ctx[0].sess->slot[1].busy = true;
	ctx[0].sess->slot[1].issue_gen = 2;
	ctx[0].sess->slot[1].drained_gen = 0;
	ctx[0].sess->busy = 1;
	ctx[0].sess->done_count = 0;
	ctx[0].ready = 0;
	ave_sess_reply(&ave, &(struct ave_reply) {
		.op = AVE_OP_PROCESS, .client = 0x100, .subtype = 0x14,
		.status = 0, .bytes = 0x50,
	});
	assert(ctx[0].sess->slot[1].busy && !ctx[0].sess->slot[1].done);
	assert(ctx[0].sess->busy == 1 && !ctx[0].sess->done_count && !ctx[0].ready);

	/* Strict scalar reply correlation rejects wrong client/subtype/truncated/unexpected. */
	assert(ave_complete_pending_push(&ave.complete_pending, 0x100,
					 AVE_OP_COMPLETE));
	ave.want[AVE_OP_COMPLETE] = 1;
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 0x200, AVE_OP_COMPLETE, 0);
	ave.msg_len = 0x48;
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_COMPLETE] == 1 &&
	       ave.complete_pending.count == 1);
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 0x100, AVE_OP_STOP, 0);
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_COMPLETE] == 1 &&
	       ave.complete_pending.count == 1);
	ave.msg_len = 0x40;
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_COMPLETE] == 1 &&
	       ave.complete_pending.count == 1);
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 0x100, AVE_OP_COMPLETE, 0);
	ave.msg_len = 0x48;
	assert(!ave_ipc_dispatch(&ave) && !ave.want[AVE_OP_COMPLETE] &&
	       !ave.complete_pending.count);
	assert(ave_ipc_dispatch(&ave) == -EPROTO);

	/*
	 * Two concurrent valid Complete requests on one encoder (clients 10 and
	 * 20): both succeed in-order and out-of-order and drain to zero, while
	 * foreign, wrong-subtype, duplicate, and stale replies fail with -EPROTO.
	 */
	assert(ave_complete_pending_push(&ave.complete_pending, 10,
					 AVE_OP_COMPLETE));
	assert(ave_complete_pending_push(&ave.complete_pending, 20,
					 AVE_OP_COMPLETE));
	ave.want[AVE_OP_COMPLETE] = 2;
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 30, AVE_OP_COMPLETE, 0);
	ave.msg_len = 0x48;
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_COMPLETE] == 2 &&
	       ave.complete_pending.count == 2);
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 10, AVE_OP_STOP, 0);
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_COMPLETE] == 2 &&
	       ave.complete_pending.count == 2);
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 10, AVE_OP_COMPLETE, 0);
	assert(!ave_ipc_dispatch(&ave) && ave.want[AVE_OP_COMPLETE] == 1 &&
	       ave.complete_pending.count == 1);
	/* Duplicate client 10 after retirement must not satisfy client 20. */
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_COMPLETE] == 1 &&
	       ave.complete_pending.count == 1);
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 20, AVE_OP_COMPLETE, 0);
	assert(!ave_ipc_dispatch(&ave) && !ave.want[AVE_OP_COMPLETE] &&
	       !ave.complete_pending.count);
	assert(ave_ipc_dispatch(&ave) == -EPROTO);

	/* Out-of-order concurrent Complete replies (20 then 10) also drain to 0. */
	assert(ave_complete_pending_push(&ave.complete_pending, 10,
					 AVE_OP_COMPLETE));
	assert(ave_complete_pending_push(&ave.complete_pending, 20,
					 AVE_OP_COMPLETE));
	ave.want[AVE_OP_COMPLETE] = 2;
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 20, AVE_OP_COMPLETE, 0);
	assert(!ave_ipc_dispatch(&ave) && ave.want[AVE_OP_COMPLETE] == 1 &&
	       ave.complete_pending.count == 1);
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_COMPLETE] == 1 &&
	       ave.complete_pending.count == 1);
	build_9003_reply(ave.msg, AVE_OP_COMPLETE, 10, AVE_OP_COMPLETE, 0);
	assert(!ave_ipc_dispatch(&ave) && !ave.want[AVE_OP_COMPLETE] &&
	       !ave.complete_pending.count);
	assert(ave_ipc_dispatch(&ave) == -EPROTO);

	/* Non-Complete scalar correlation (OPEN) still routes through expected[]. */
	ave.want[AVE_OP_OPEN] = 1;
	ave.expected[AVE_OP_OPEN].client = 10;
	ave.expected[AVE_OP_OPEN].subtype = AVE_OP_OPEN;
	build_9003_reply(ave.msg, AVE_OP_OPEN, 20, AVE_OP_OPEN, 0);
	assert(ave_ipc_dispatch(&ave) == -EPROTO && ave.want[AVE_OP_OPEN] == 1);
	build_9003_reply(ave.msg, AVE_OP_OPEN, 10, AVE_OP_OPEN, 0);
	assert(!ave_ipc_dispatch(&ave) && !ave.want[AVE_OP_OPEN]);
	assert(ave_ipc_dispatch(&ave) == -EPROTO);

	stop_seen = true;
	power_seen = true;
	ave_vb2_memops.put(mem0);
	ave_vb2_memops.put(mem1);
	free(ctx[0].sess);
	free(ctx[1].sess);
	ctx[0].sess = NULL;
	ctx[1].sess = NULL;
}

#endif

/* A stream outside the domain refuses the start before any mailbox write. */
static void dart_audit_before_mailbox(void)
{
	static u32 bank[0x1800 / 4];
	static u8 ipc[SZ_16K], cfg[SZ_16K], log[AVE_LOG_BYTES];

	init();
	memset(bank, 0, sizeof(bank));
	ave.ipc = (struct ave_buf){ .cpu = ipc, .alloc = sizeof(ipc) };
	ave.boot_cfg = (struct ave_buf){ .cpu = cfg, .alloc = sizeof(cfg) };
	ave.log = (struct ave_buf){ .cpu = log, .alloc = sizeof(log), .size = sizeof(log) };
	ave.dart_regs[0] = bank;
	ave.n_darts = 1;
	bank[AVE_DART_PARAMS4 / 4] = 2;
	bank[AVE_DART_TCR(0) / 4] = AVE_DART_TCR_TRANSLATE;
	bank[AVE_DART_TTBR(0) / 4] = 0x80001;
	bank[AVE_DART_TCR(1) / 4] = AVE_DART_TCR_BYPASS;
	/* A refused start leaves a state the next attempt accepts. */
	for (unsigned int attempt = 0; attempt < 2; attempt++) {
		assert(ave_fw_boot(&ave) == -EPERM);
		assert(ave_fw_idle(&ave));
		assert(!ave.fw_ever_ran && !ave.data_dirty);
	}
	/* Control: a clean DART goes on to publish the boot words and start. */
	bank[AVE_DART_TCR(1) / 4] = 0;
	assert(ave_fw_boot(&ave) == -ETIMEDOUT);
	assert(mailbox[AVE_MBOX_SCRATCH(0) / 4] == AVE_BOOT_MAGIC);
	assert(ave.fw_ever_ran && ave.boot_unanswered);
}

int main(void)
{
	cpu_dart_filter();
	quarantine_churn();
	quarantine_no_witness();
	dart_audit_before_mailbox();
	session_lifetime();
	unconfirmed_close();
	unusable_witness();
	mapping_lifetimes();
	failed_submission();
	failed_start();
	strict_6070_recovery();
	restart_after_scratch_halt();
	buffer_failure();
	sleep_guarantees();
	recovery_failures();
	busy_ring_deadline();
	quiet_ring_deadline();
	restore_data();
#ifdef TEST_AVE_DUAL_ENGINE
	dart_stream_audit();
	t6031_strict_dart_audit();
	dual_engine_independent_pm();
	t6031_reply_freshness();
	puts("ok: strict T6031 DART audit, dual-engine independent PM, reply freshness");
#endif
	puts("ok: recovery ownership, queues, quarantine, reset proof, rate limit, "
	     "PM rollback, DATA, IPC deadline and interrupt wait, MMAP/dma-buf release ordering, "
	     "session and MCTF pool lifetime, canary, unconfirmed Close, unusable witness, "
	     "bounded quarantine beside a running session and without a reset proof");
	return 0;
}
