// SPDX-License-Identifier: GPL-2.0-only
/*
 * Legacy 12.x/13.x display and GPU firmware-compat checks in apple_sleep_undescribed().
 */
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;

struct device {
	struct device_node *of_node;
};

struct device_node {
	const char *name;
	bool available;
	bool has_display_power;
	bool has_connector_type;
	bool has_fw_compat;
	u32 fw_compat[3];
	bool has_fw_version;
	u32 fw_version[3];
};

struct apple_sleep_domains {
	u32 ans;
};

struct apple_sleep_soc {
	unsigned int ndisp;
	bool display_power_dt;
	bool display_legacy_no_wake;
	bool display_13_5_wake;
	bool display_13_5_ext_untested;
	bool gp_host_apart;
	const void *regions;
	struct apple_sleep_domains ps;
};

struct apple_sleep {
	const struct apple_sleep_soc *soc;
	struct device *dev;
	struct {
		struct device_node *np;
	} display[1];
	struct device_node *gpu_np;
	void *apcie_phy_tunable;
	bool gp_pcie_undescribed;
};

static unsigned int warn_count;

static void dev_warn(struct device *dev, const char *fmt, ...)
{
	va_list ap;

	(void)dev;
	warn_count++;
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
}

static bool of_device_is_available(const struct device_node *np)
{
	return np && np->available;
}

static bool of_property_present(const struct device_node *np, const char *prop)
{
	if (!np)
		return false;
	if (!strcmp(prop, "apple,display-power"))
		return np->has_display_power;
	if (!strcmp(prop, "apple,connector-type"))
		return np->has_connector_type;
	return false;
}

static int of_property_read_u32_array(const struct device_node *np, const char *prop,
				      u32 *out, size_t sz)
{
	if (!np || sz != 3)
		return -EINVAL;
	if (!strcmp(prop, "apple,firmware-compat") && np->has_fw_compat) {
		memcpy(out, np->fw_compat, sizeof(np->fw_compat));
		return 0;
	}
	if (!strcmp(prop, "apple,firmware-version") && np->has_fw_version) {
		memcpy(out, np->fw_version, sizeof(np->fw_version));
		return 0;
	}
	return -EINVAL;
}

static struct device_node *of_parse_phandle(const struct device_node *np, const char *name,
					    int index)
{
	(void)np;
	(void)name;
	(void)index;
	return NULL;
}

static void of_node_put(struct device_node *np)
{
	(void)np;
}

#define for_each_available_child_of_node(parent, child) for ((child) = NULL; (parent) && 0; )
static int of_pci_get_devfn(struct device_node *np)
{
	(void)np;
	return -EINVAL;
}
#define PCI_SLOT(devfn) (((devfn) >> 3) & 0x1f)

/* ACTUAL_FUNCTIONS */

int main(void)
{
	struct device_node sleep_np = { .name = "sleep", .available = true };
	struct device dev = { .of_node = &sleep_np };
	struct apple_sleep_soc legacy_soc = { .ndisp = 1, .display_legacy_no_wake = true };
	struct apple_sleep_soc t8112_soc = {
		.ndisp = 1,
		.display_power_dt = true,
		.display_legacy_no_wake = true,
		.display_13_5_wake = true,
		.display_13_5_ext_untested = true,
	};
	struct apple_sleep_soc t8103_soc = {
		.ndisp = 1,
		.display_power_dt = true,
		.display_legacy_no_wake = true,
		.display_13_5_wake = true,
	};
	struct apple_sleep_soc t6000_soc = { .ndisp = 1 };
	struct device_node disp, gpu;
	struct apple_sleep s;

	/* T8103 on 13.5.0 stub with apple,display-power: deep sleep stays default. */
	disp = (struct device_node){
		.name = "dcp", .available = true, .has_display_power = true,
		.has_fw_compat = true, .fw_compat = { 13, 5, 0 },
	};
	s = (struct apple_sleep){
		.soc = &t8103_soc, .dev = &dev, .display = { { .np = &disp } },
	};
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8103 with legacy m1n1 13.3.0 compat + 13.5.0 firmware-version: deep stays default. */
	disp.fw_compat[0] = 13;
	disp.fw_compat[1] = 3;
	disp.fw_compat[2] = 0;
	disp.has_fw_version = true;
	disp.fw_version[0] = 13;
	disp.fw_version[1] = 5;
	disp.fw_version[2] = 0;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8103 with 13.3.0 compat and non-13.5.0 firmware-version: demoted to s2idle. */
	disp.fw_version[1] = 3;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8103 with 13.3.0 compat and missing firmware-version: demoted to s2idle. */
	disp.has_fw_version = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8103 on 12.3.0 stub: no 12.3 DCP wake path, demoted to s2idle. */
	disp.fw_compat[0] = 12;
	disp.fw_compat[1] = 3;
	disp.fw_compat[2] = 0;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8103 on 13.5.1 (not 13.5.0): demoted to s2idle. */
	disp.fw_compat[0] = 13;
	disp.fw_compat[1] = 5;
	disp.fw_compat[2] = 1;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8103 on 13.5.0 without apple,display-power (stale DTB): demoted to s2idle. */
	disp.fw_compat[2] = 0;
	disp.has_display_power = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8103 on 27.2.0 with apple,display-power: deep sleep stays default. */
	disp.has_display_power = true;
	disp.fw_compat[0] = 27;
	disp.fw_compat[1] = 2;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8103 desktop (J274 primary HDMI-A on 13.5.0): deep sleep stays default. */
	disp.available = true;
	disp.has_display_power = true;
	disp.has_connector_type = true;
	disp.fw_compat[0] = 13;
	disp.fw_compat[1] = 5;
	disp.fw_compat[2] = 0;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8103 desktop (internal DCP disabled): deep sleep stays default. */
	disp.available = false;
	disp.has_connector_type = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8112 laptop on 13.5.0 stub with apple,display-power: deep sleep stays default. */
	disp = (struct device_node){
		.name = "dcp", .available = true, .has_display_power = true,
		.has_fw_compat = true, .fw_compat = { 13, 5, 0 },
	};
	s = (struct apple_sleep){
		.soc = &t8112_soc, .dev = &dev, .display = { { .np = &disp } },
	};
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8112 on 13.5.0 without apple,display-power (stale DTB): demoted to s2idle. */
	disp.has_display_power = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8112 on 12.3.0 stub: no 12.3 DCP wake path, demoted to s2idle. */
	disp.has_display_power = true;
	disp.fw_compat[0] = 12;
	disp.fw_compat[1] = 3;
	disp.fw_compat[2] = 0;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8112 laptop on 27.2 stub with apple,display-power: deep sleep stays default. */
	disp.fw_compat[0] = 27;
	disp.fw_compat[1] = 2;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8112 desktop (J473 primary HDMI-A on 13.5.0): untested, demoted to s2idle. */
	disp.available = true;
	disp.has_display_power = true;
	disp.has_connector_type = true;
	disp.fw_compat[0] = 13;
	disp.fw_compat[1] = 5;
	disp.fw_compat[2] = 0;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* T8112 desktop (J473 primary HDMI-A on 27.2 stub): deep sleep stays default. */
	disp.fw_compat[0] = 27;
	disp.fw_compat[1] = 2;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* T8112 desktop (internal DCP disabled): deep sleep stays default. */
	disp.available = false;
	disp.has_connector_type = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* Unqualified legacy SoC on 13.5 stub: both display and GPU demote to s2idle. */
	disp = (struct device_node){
		.name = "dcp", .available = true,
		.has_fw_compat = true, .fw_compat = { 13, 5, 0 },
	};
	gpu = (struct device_node){
		.name = "gpu", .available = true,
		.has_fw_compat = true, .fw_compat = { 13, 5, 0 },
	};
	s = (struct apple_sleep){
		.soc = &legacy_soc, .dev = &dev, .display = { { .np = &disp } }, .gpu_np = &gpu,
	};
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 2);
	assert(warn_count == 2);

	/* Unqualified desktop on 13.5 stub (DCP disabled): legacy GPU still demotes default. */
	disp.available = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* Unqualified laptop on 13.5 stub (GPU disabled): legacy display still demotes default. */
	disp.available = true;
	gpu.available = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 1);
	assert(warn_count == 1);

	/* Unqualified laptop on 27.2 stub: both display and GPU support deep sleep. */
	disp.available = true;
	disp.fw_compat[0] = 27;
	disp.fw_compat[1] = 2;
	gpu.available = true;
	gpu.fw_compat[0] = 27;
	gpu.fw_compat[1] = 2;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* Unqualified desktop on 27.2 stub (internal DCP disabled): deep sleep stays default. */
	disp.available = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* SoC with working 13.x DCP wake path (e.g. T6000, display_legacy_no_wake = false): unaffected. */
	disp.available = true;
	disp.has_fw_compat = true;
	disp.fw_compat[0] = 13;
	disp.fw_compat[1] = 5;
	disp.fw_compat[2] = 0;
	s.soc = &t6000_soc;
	s.gpu_np = NULL;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* Newer SoC (no gpu_np tracked, 27.0 display): unaffected. */
	s.soc = &t8112_soc;
	disp.available = true;
	disp.has_display_power = true;
	disp.fw_compat[0] = 27;
	disp.fw_compat[1] = 0;
	s.gpu_np = NULL;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	/* Display node without apple,firmware-compat: unaffected. */
	disp.has_fw_compat = false;
	warn_count = 0;
	assert(apple_sleep_undescribed(&s) == 0);
	assert(warn_count == 0);

	puts("sleep legacy firmware default gate: PASS");
	return 0;
}
