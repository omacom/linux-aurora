// SPDX-License-Identifier: GPL-2.0
/*
 * Thunderbolt bus support
 *
 * Copyright (C) 2017, Intel Corporation
 * Author: Mika Westerberg <mika.westerberg@linux.intel.com>
 */

#include <linux/device.h>
#include <linux/idr.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/random.h>
#include <crypto/sha2.h>
#include <crypto/utils.h>
#include <kunit/visibility.h>

#include "tb.h"

static DEFINE_IDA(tb_domain_ida);

static bool match_service_id(const struct tb_service_id *id,
			     const struct tb_service *svc)
{
	if (id->match_flags & TBSVC_MATCH_PROTOCOL_KEY) {
		if (strcmp(id->protocol_key, svc->key))
			return false;
	}

	if (id->match_flags & TBSVC_MATCH_PROTOCOL_ID) {
		if (id->protocol_id != svc->prtcid)
			return false;
	}

	if (id->match_flags & TBSVC_MATCH_PROTOCOL_VERSION) {
		if (id->protocol_version != svc->prtcvers)
			return false;
	}

	if (id->match_flags & TBSVC_MATCH_PROTOCOL_REVISION) {
		if (id->protocol_revision != svc->prtcrevs)
			return false;
	}

	return true;
}

static const struct tb_service_id *__tb_service_match(struct device *dev,
						      const struct device_driver *drv)
{
	const struct tb_service_driver *driver;
	const struct tb_service_id *ids;
	struct tb_service *svc;

	svc = tb_to_service(dev);
	if (!svc)
		return NULL;

	driver = container_of_const(drv, struct tb_service_driver, driver);
	if (!driver->id_table)
		return NULL;

	for (ids = driver->id_table; ids->match_flags != 0; ids++) {
		if (match_service_id(ids, svc))
			return ids;
	}

	return NULL;
}

static int tb_service_match(struct device *dev, const struct device_driver *drv)
{
	return !!__tb_service_match(dev, drv);
}

static int tb_service_probe(struct device *dev)
{
	struct tb_service *svc = tb_to_service(dev);
	struct tb_service_driver *driver;

	driver = container_of(dev->driver, struct tb_service_driver, driver);

	return driver->probe(svc);
}

static void tb_service_remove(struct device *dev)
{
	struct tb_service *svc = tb_to_service(dev);
	struct tb_service_driver *driver;

	driver = container_of(dev->driver, struct tb_service_driver, driver);
	if (driver->remove)
		driver->remove(svc);
}

static void tb_service_shutdown(struct device *dev)
{
	struct tb_service_driver *driver;
	struct tb_service *svc;

	svc = tb_to_service(dev);
	if (!svc || !dev->driver)
		return;

	driver = container_of(dev->driver, struct tb_service_driver, driver);
	if (driver->shutdown)
		driver->shutdown(svc);
}

static const char * const tb_security_names[] = {
	[TB_SECURITY_NONE] = "none",
	[TB_SECURITY_USER] = "user",
	[TB_SECURITY_SECURE] = "secure",
	[TB_SECURITY_DPONLY] = "dponly",
	[TB_SECURITY_USBONLY] = "usbonly",
	[TB_SECURITY_NOPCIE] = "nopcie",
};

static ssize_t boot_acl_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct tb *tb = container_of(dev, struct tb, dev);
	uuid_t *uuids;
	ssize_t ret;
	int i;

	uuids = kzalloc_objs(uuid_t, tb->nboot_acl);
	if (!uuids)
		return -ENOMEM;

	pm_runtime_get_sync(&tb->dev);

	if (mutex_lock_interruptible(&tb->lock)) {
		ret = -ERESTARTSYS;
		goto out;
	}
	ret = tb->cm_ops->get_boot_acl(tb, uuids, tb->nboot_acl);
	if (ret) {
		mutex_unlock(&tb->lock);
		goto out;
	}
	mutex_unlock(&tb->lock);

	for (ret = 0, i = 0; i < tb->nboot_acl; i++) {
		if (!uuid_is_null(&uuids[i]))
			ret += sysfs_emit_at(buf, ret, "%pUb", &uuids[i]);

		ret += sysfs_emit_at(buf, ret, "%s", i < tb->nboot_acl - 1 ? "," : "\n");
	}

out:
	pm_runtime_mark_last_busy(&tb->dev);
	pm_runtime_put_autosuspend(&tb->dev);
	kfree(uuids);

	return ret;
}

static ssize_t boot_acl_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct tb *tb = container_of(dev, struct tb, dev);
	char *str, *s, *uuid_str;
	ssize_t ret = 0;
	uuid_t *acl;
	int i = 0;

	/*
	 * Make sure the value is not bigger than tb->nboot_acl * UUID
	 * length + commas and optional "\n". Also the smallest allowable
	 * string is tb->nboot_acl * ",".
	 */
	if (count > (UUID_STRING_LEN + 1) * tb->nboot_acl + 1)
		return -EINVAL;
	if (count < tb->nboot_acl - 1)
		return -EINVAL;

	str = kstrdup(buf, GFP_KERNEL);
	if (!str)
		return -ENOMEM;

	acl = kzalloc_objs(uuid_t, tb->nboot_acl);
	if (!acl) {
		ret = -ENOMEM;
		goto err_free_str;
	}

	uuid_str = strim(str);
	while ((s = strsep(&uuid_str, ",")) != NULL && i < tb->nboot_acl) {
		size_t len = strlen(s);

		if (len) {
			if (len != UUID_STRING_LEN) {
				ret = -EINVAL;
				goto err_free_acl;
			}
			ret = uuid_parse(s, &acl[i]);
			if (ret)
				goto err_free_acl;
		}

		i++;
	}

	if (s || i < tb->nboot_acl) {
		ret = -EINVAL;
		goto err_free_acl;
	}

	pm_runtime_get_sync(&tb->dev);

	if (mutex_lock_interruptible(&tb->lock)) {
		ret = -ERESTARTSYS;
		goto err_rpm_put;
	}
	ret = tb->cm_ops->set_boot_acl(tb, acl, tb->nboot_acl);
	if (!ret) {
		/* Notify userspace about the change */
		tb_domain_event(tb, NULL);
	}
	mutex_unlock(&tb->lock);

err_rpm_put:
	pm_runtime_mark_last_busy(&tb->dev);
	pm_runtime_put_autosuspend(&tb->dev);
err_free_acl:
	kfree(acl);
err_free_str:
	kfree(str);

	return ret ?: count;
}
static DEVICE_ATTR_RW(boot_acl);

static ssize_t deauthorization_show(struct device *dev,
				    struct device_attribute *attr,
				    char *buf)
{
	const struct tb *tb = container_of(dev, struct tb, dev);
	bool deauthorization = false;

	/* Only meaningful if authorization is supported */
	if (tb->security_level == TB_SECURITY_USER ||
	    tb->security_level == TB_SECURITY_SECURE)
		deauthorization = !!tb->cm_ops->disapprove_switch;

	return sysfs_emit(buf, "%d\n", deauthorization);
}
static DEVICE_ATTR_RO(deauthorization);

static ssize_t iommu_dma_protection_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct tb *tb = container_of(dev, struct tb, dev);

	return sysfs_emit(buf, "%d\n", tb->nhi->iommu_dma_protection);
}
static DEVICE_ATTR_RO(iommu_dma_protection);

static ssize_t security_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct tb *tb = container_of(dev, struct tb, dev);
	const char *name = "unknown";

	if (tb->security_level < ARRAY_SIZE(tb_security_names))
		name = tb_security_names[tb->security_level];

	return sysfs_emit(buf, "%s\n", name);
}
static DEVICE_ATTR_RO(security);

static struct attribute *domain_attrs[] = {
	&dev_attr_boot_acl.attr,
	&dev_attr_deauthorization.attr,
	&dev_attr_iommu_dma_protection.attr,
	&dev_attr_security.attr,
	NULL,
};

static umode_t domain_attr_is_visible(struct kobject *kobj,
				      struct attribute *attr, int n)
{
	struct device *dev = kobj_to_dev(kobj);
	struct tb *tb = container_of(dev, struct tb, dev);

	if (attr == &dev_attr_boot_acl.attr) {
		if (tb->nboot_acl &&
		    tb->cm_ops->get_boot_acl &&
		    tb->cm_ops->set_boot_acl)
			return attr->mode;
		return 0;
	}

	return attr->mode;
}

static const struct attribute_group domain_attr_group = {
	.is_visible = domain_attr_is_visible,
	.attrs = domain_attrs,
};

static const struct attribute_group *domain_attr_groups[] = {
	&domain_attr_group,
	NULL,
};

const struct bus_type tb_bus_type = {
	.name = "thunderbolt",
	.match = tb_service_match,
	.probe = tb_service_probe,
	.remove = tb_service_remove,
	.shutdown = tb_service_shutdown,
};

static void tb_domain_release(struct device *dev)
{
	struct tb *tb = container_of(dev, struct tb, dev);
	struct tb_nhi *nhi = tb->nhi;

	tb_ctl_free(tb->ctl);
	destroy_workqueue(tb->wq);
	ida_free(&tb_domain_ida, tb->index);
	mutex_destroy(&tb->lock);
	kfree(tb);

	complete(&nhi->domain_released);
}

const struct device_type tb_domain_type = {
	.name = "thunderbolt_domain",
	.release = tb_domain_release,
};

struct tb_standby_host {
	struct device dev;
	struct tb_standby_host_info info;
	char *vendor_name;
	char *device_name;
};

struct tb_standby_domain {
	struct device dev;
	struct tb_standby_host *host;
	int index;
	enum tb_security_level security_level;
	bool iommu_dma_protection;
	bool deauthorization;
};

#define TB_STANDBY_DOM_ATTR(_name, _fmt, _expr)					\
static ssize_t standby_##_name##_show(struct device *dev,			\
				      struct device_attribute *attr, char *buf)	\
{										\
	const struct tb_standby_domain *obj =					\
		container_of(dev, struct tb_standby_domain, dev);		\
										\
	return sysfs_emit(buf, _fmt, (_expr));					\
}										\
static struct device_attribute dev_attr_standby_##_name =			\
	__ATTR(_name, 0444, standby_##_name##_show, NULL)

#define TB_STANDBY_HOST_ATTR(_name, _fmt, _expr)				\
static ssize_t standby_##_name##_show(struct device *dev,			\
				      struct device_attribute *attr, char *buf)	\
{										\
	const struct tb_standby_host *obj =					\
		container_of(dev, struct tb_standby_host, dev);			\
										\
	return sysfs_emit(buf, _fmt, (_expr));					\
}										\
static struct device_attribute dev_attr_standby_##_name =			\
	__ATTR(_name, 0444, standby_##_name##_show, NULL)

TB_STANDBY_DOM_ATTR(deauthorization, "%d\n",
		    (obj->security_level == TB_SECURITY_USER ||
		     obj->security_level == TB_SECURITY_SECURE) &&
		    obj->deauthorization);
TB_STANDBY_DOM_ATTR(iommu_dma_protection, "%d\n", obj->iommu_dma_protection);
TB_STANDBY_DOM_ATTR(security, "%s\n",
		    obj->security_level < ARRAY_SIZE(tb_security_names) ?
		    tb_security_names[obj->security_level] : "unknown");

static struct attribute *standby_domain_attrs[] = {
	&dev_attr_standby_deauthorization.attr,
	&dev_attr_standby_iommu_dma_protection.attr,
	&dev_attr_standby_security.attr,
	NULL,
};
ATTRIBUTE_GROUPS(standby_domain);

static void tb_standby_domain_release(struct device *dev)
{
	struct tb_standby_domain *sd = container_of(dev, struct tb_standby_domain, dev);

	ida_free(&tb_domain_ida, sd->index);
	kfree(sd);
}

static const struct device_type tb_standby_domain_type = {
	.name = "thunderbolt_domain",
	.release = tb_standby_domain_release,
};

static ssize_t standby_authorized_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}

static struct device_attribute dev_attr_standby_authorized =
	__ATTR(authorized, 0444, standby_authorized_show, NULL);
TB_STANDBY_HOST_ATTR(device, "%#x\n", obj->info.device);
TB_STANDBY_HOST_ATTR(device_name, "%s\n", obj->device_name ?: "");
TB_STANDBY_HOST_ATTR(generation, "%u\n", obj->info.generation);
TB_STANDBY_HOST_ATTR(unique_id, "%pUb\n", &obj->info.uuid);
TB_STANDBY_HOST_ATTR(vendor, "%#x\n", obj->info.vendor);
TB_STANDBY_HOST_ATTR(vendor_name, "%s\n", obj->vendor_name ?: "");

static struct attribute *standby_host_attrs[] = {
	&dev_attr_standby_authorized.attr,
	&dev_attr_standby_device.attr,
	&dev_attr_standby_device_name.attr,
	&dev_attr_standby_generation.attr,
	&dev_attr_standby_unique_id.attr,
	&dev_attr_standby_vendor.attr,
	&dev_attr_standby_vendor_name.attr,
	NULL,
};

static umode_t standby_host_attr_is_visible(struct kobject *kobj,
					    struct attribute *attr, int n)
{
	const struct tb_standby_host *sh =
		container_of(kobj_to_dev(kobj), struct tb_standby_host, dev);

	if (attr == &dev_attr_standby_authorized.attr &&
	    (sh->info.security_level == TB_SECURITY_NOPCIE ||
	     sh->info.security_level == TB_SECURITY_DPONLY))
		return 0;
	if (attr == &dev_attr_standby_device.attr && !sh->info.device)
		return 0;
	if (attr == &dev_attr_standby_device_name.attr && !sh->device_name)
		return 0;
	if (attr == &dev_attr_standby_vendor.attr && !sh->info.vendor)
		return 0;
	if (attr == &dev_attr_standby_vendor_name.attr && !sh->vendor_name)
		return 0;
	return attr->mode;
}

static const struct attribute_group standby_host_attr_group = {
	.is_visible = standby_host_attr_is_visible,
	.attrs = standby_host_attrs,
};

static const struct attribute_group *standby_host_attr_groups[] = {
	&standby_host_attr_group,
	NULL,
};

static int tb_standby_host_uevent(const struct device *dev,
				  struct kobj_uevent_env *env)
{
	const struct tb_standby_host *sh = container_of(dev, struct tb_standby_host, dev);

	if (sh->info.generation >= 4 && sh->info.usb4_major &&
	    add_uevent_var(env, "USB4_VERSION=%u.%u",
			   sh->info.usb4_major, sh->info.usb4_minor))
		return -ENOMEM;

	return add_uevent_var(env, "USB4_TYPE=host") ? -ENOMEM : 0;
}

static void tb_standby_host_release(struct device *dev)
{
	struct tb_standby_host *sh = container_of(dev, struct tb_standby_host, dev);

	kfree(sh->vendor_name);
	kfree(sh->device_name);
	kfree(sh);
}

static const struct device_type tb_standby_host_type = {
	.name = "thunderbolt_device",
	.release = tb_standby_host_release,
	.uevent = tb_standby_host_uevent,
};

/**
 * tb_standby_domain_add() - Register a standby Thunderbolt domain and host
 * @parent: Parent controller device
 * @info: Host router identification and domain security properties
 *
 * Exposes a domain and its host router on the thunderbolt bus while an
 * on-demand host controller keeps its NHI powered off so boltd and desktop
 * tools see the platform security level when no cable is attached.
 *
 * Return: Pointer to &struct tb_standby_domain or an ERR_PTR().
 */
struct tb_standby_domain *
tb_standby_domain_add(struct device *parent,
		      const struct tb_standby_host_info *info)
{
	struct tb_standby_domain *sd;
	struct tb_standby_host *sh;
	int ret;

	sd = kzalloc_obj(*sd);
	if (!sd)
		return ERR_PTR(-ENOMEM);

	sd->index = ida_alloc(&tb_domain_ida, GFP_KERNEL);
	if (sd->index < 0) {
		ret = sd->index;
		kfree(sd);
		return ERR_PTR(ret);
	}

	sd->security_level = info->security_level;
	sd->iommu_dma_protection = info->iommu_dma_protection;
	sd->deauthorization = info->deauthorization;
	sd->dev.parent = parent;
	sd->dev.bus = &tb_bus_type;
	sd->dev.type = &tb_standby_domain_type;
	sd->dev.groups = standby_domain_groups;
	dev_set_name(&sd->dev, "domain%d", sd->index);
	device_initialize(&sd->dev);

	sh = kzalloc_obj(*sh);
	if (!sh) {
		put_device(&sd->dev);
		return ERR_PTR(-ENOMEM);
	}

	sh->info = *info;
	sh->info.vendor_name = NULL;
	sh->info.device_name = NULL;
	if (info->vendor_name) {
		sh->vendor_name = kstrdup(info->vendor_name, GFP_KERNEL);
		if (!sh->vendor_name)
			goto err_sh;
	}
	if (info->device_name) {
		sh->device_name = kstrdup(info->device_name, GFP_KERNEL);
		if (!sh->device_name)
			goto err_sh;
	}

	sh->dev.parent = &sd->dev;
	sh->dev.bus = &tb_bus_type;
	sh->dev.type = &tb_standby_host_type;
	sh->dev.groups = standby_host_attr_groups;
	dev_set_name(&sh->dev, "%d-0", sd->index);
	device_initialize(&sh->dev);

	ret = device_add(&sd->dev);
	if (ret) {
		put_device(&sh->dev);
		put_device(&sd->dev);
		return ERR_PTR(ret);
	}
	device_enable_async_suspend(&sd->dev);

	ret = device_add(&sh->dev);
	if (ret) {
		put_device(&sh->dev);
		device_unregister(&sd->dev);
		return ERR_PTR(ret);
	}
	device_enable_async_suspend(&sh->dev);

	sd->host = sh;
	return sd;

err_sh:
	kfree(sh->vendor_name);
	kfree(sh);
	put_device(&sd->dev);
	return ERR_PTR(-ENOMEM);
}
EXPORT_SYMBOL_FOR_MODULES(tb_standby_domain_add, "thunderbolt_apple");

void tb_standby_domain_remove(struct tb_standby_domain *sd)
{
	if (!sd)
		return;

	device_unregister(&sd->host->dev);
	device_unregister(&sd->dev);
}
EXPORT_SYMBOL_FOR_MODULES(tb_standby_domain_remove, "thunderbolt_apple");

VISIBLE_IF_KUNIT bool tb_domain_event_cb(void *data, enum tb_cfg_pkg_type type,
					 const void *buf, size_t size)
{
	struct tb *tb = data;

	/* During noirq only XDomain discovery requests can receive a reply. */
	if (READ_ONCE(tb->noirq_ctl_retained) && type != TB_CFG_PKG_XDOMAIN_REQ)
		return true;

	if (!tb->cm_ops->handle_event) {
		tb_warn(tb, "domain does not have event handler\n");
		return true;
	}

	switch (type) {
	case TB_CFG_PKG_XDOMAIN_REQ:
	case TB_CFG_PKG_XDOMAIN_RESP:
		if (tb_is_xdomain_enabled())
			return tb_xdomain_handle_request(tb, type, buf, size);
		break;

	default:
		tb->cm_ops->handle_event(tb, type, buf, size);
	}

	return true;
}

/**
 * tb_domain_alloc() - Allocate a domain
 * @nhi: Pointer to the host controller
 * @timeout_msec: Control channel timeout for non-raw messages
 * @privsize: Size of the connection manager private data
 *
 * Allocates and initializes a new Thunderbolt domain. Connection
 * managers are expected to call this and then fill in @cm_ops
 * accordingly.
 *
 * Call tb_domain_put() to release the domain before it has been added
 * to the system.
 *
 * Return: Pointer to &struct tb or %NULL in case of error.
 */
struct tb *tb_domain_alloc(struct tb_nhi *nhi, int timeout_msec, size_t privsize)
{
	struct tb *tb;

	/*
	 * Make sure the structure sizes map with what the hardware
	 * expects because bit-fields are being used.
	 */
	BUILD_BUG_ON(sizeof(struct tb_regs_switch_header) != 5 * 4);
	BUILD_BUG_ON(sizeof(struct tb_regs_port_header) != 8 * 4);
	BUILD_BUG_ON(sizeof(struct tb_regs_hop) != 2 * 4);

	tb = kzalloc(sizeof(*tb) + privsize, GFP_KERNEL);
	if (!tb)
		return NULL;

	tb->nhi = nhi;
	mutex_init(&tb->lock);

	tb->index = ida_alloc(&tb_domain_ida, GFP_KERNEL);
	if (tb->index < 0)
		goto err_free;

	tb->wq = alloc_ordered_workqueue("thunderbolt%d", 0, tb->index);
	if (!tb->wq)
		goto err_remove_ida;

	tb->ctl = tb_ctl_alloc(nhi, tb->index, timeout_msec, tb_domain_event_cb, tb);
	if (!tb->ctl)
		goto err_destroy_wq;

	tb->dev.parent = nhi->dev;
	tb->dev.bus = &tb_bus_type;
	tb->dev.type = &tb_domain_type;
	tb->dev.groups = domain_attr_groups;
	dev_set_name(&tb->dev, "domain%d", tb->index);
	device_initialize(&tb->dev);

	return tb;

err_destroy_wq:
	destroy_workqueue(tb->wq);
err_remove_ida:
	ida_free(&tb_domain_ida, tb->index);
err_free:
	kfree(tb);

	return NULL;
}

/**
 * tb_domain_add() - Add domain to the system
 * @tb: Domain to add
 * @reset: Issue reset to the host router
 *
 * Starts the domain and adds it to the system. Hotplugging devices will
 * work after this has been returned successfully. In order to remove
 * and release the domain after this function has been called, call
 * tb_domain_remove().
 *
 * Return: %0 on success, negative errno otherwise.
 */
int tb_domain_add(struct tb *tb, bool reset)
{
	int ret;

	if (WARN_ON(!tb->cm_ops))
		return -EINVAL;

	mutex_lock(&tb->lock);
	/*
	 * tb_schedule_hotplug_handler may be called as soon as the config
	 * channel is started. Thats why we have to hold the lock here.
	 */
	tb_ctl_start(tb->ctl);

	if (tb->cm_ops->driver_ready) {
		ret = tb->cm_ops->driver_ready(tb);
		if (ret)
			goto err_ctl_stop;
	}

	tb_dbg(tb, "security level set to %s\n",
	       tb_security_names[tb->security_level]);

	ret = device_add(&tb->dev);
	if (ret)
		goto err_ctl_stop;
	device_enable_async_suspend(&tb->dev);

	/* Start the domain */
	if (tb->cm_ops->start) {
		ret = tb->cm_ops->start(tb, reset);
		if (ret)
			goto err_domain_del;
	}

	/* This starts event processing */
	mutex_unlock(&tb->lock);

	device_init_wakeup(&tb->dev, true);

	pm_runtime_no_callbacks(&tb->dev);
	pm_runtime_set_active(&tb->dev);
	pm_runtime_enable(&tb->dev);
	pm_runtime_set_autosuspend_delay(&tb->dev, TB_AUTOSUSPEND_DELAY);
	pm_runtime_mark_last_busy(&tb->dev);
	pm_runtime_use_autosuspend(&tb->dev);

	return 0;

err_domain_del:
	device_del(&tb->dev);
err_ctl_stop:
	tb_ctl_stop(tb->ctl);
	mutex_unlock(&tb->lock);

	return ret;
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_add, "thunderbolt_apple");

/**
 * tb_domain_remove() - Removes and releases a domain
 * @tb: Domain to remove
 *
 * Stops the domain, removes it from the system and releases all
 * resources once the last reference has been released.
 */
void tb_domain_remove(struct tb *tb)
{
	mutex_lock(&tb->lock);
	if (tb->cm_ops->stop)
		tb->cm_ops->stop(tb);
	/* Stop the domain control traffic */
	tb_ctl_stop(tb->ctl);
	mutex_unlock(&tb->lock);

	flush_workqueue(tb->wq);

	/*
	 * Stopping the connection manager removed the XDomains from the
	 * topology and marked them unplugged, but they are still on the bus
	 * with their service drivers bound. Unregister them now: a service
	 * driver keeps its protocol handler registered until it is unbound
	 * and would otherwise keep answering XDomain requests through
	 * tb->ctl after the domain is gone. The control channel is stopped,
	 * so whatever the service drivers send while unbinding fails at once.
	 */
	tb_domain_unregister_unplugged_xdomains(tb);

	if (tb->cm_ops->deinit)
		tb->cm_ops->deinit(tb);

	device_unregister(&tb->dev);
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_remove, "thunderbolt_apple");

VISIBLE_IF_KUNIT bool tb_domain_retain_noirq_control(struct tb *tb)
{
	struct tb_port *port;
	bool xdomain = false;

	lockdep_assert_held(&tb->lock);

	if (!pm_suspend_no_platform() ||
	    !(tb->nhi->quirks & QUIRK_NO_SYSTEM_SLEEP) ||
	    !tb->root_switch)
		return false;

	tb_switch_for_each_port(tb->root_switch, port) {
		if (tb_port_has_remote(port))
			return false;
		if (port->xdomain)
			xdomain = true;
	}

	return xdomain;
}

/**
 * tb_domain_suspend_noirq() - Suspend a domain
 * @tb: Domain to suspend
 *
 * Suspends all devices in the domain. Stops the control channel unless
 * an awake host router needs it for direct XDomain discovery.
 *
 * Return: %0 on success, negative errno otherwise.
 */
int tb_domain_suspend_noirq(struct tb *tb)
{
	int ret = 0;

	/*
	 * The control channel interrupt is left enabled during suspend
	 * and taking the lock here prevents any events happening before
	 * we actually have stopped the domain and the control channel.
	 */
	mutex_lock(&tb->lock);
	if (tb->cm_ops->suspend_noirq)
		ret = tb->cm_ops->suspend_noirq(tb);
	if (!ret) {
		if (tb_domain_retain_noirq_control(tb)) {
			WRITE_ONCE(tb->noirq_ctl_retained, true);
			tb_dbg(tb, "XDomain control channel retained for s2idle\n");
		} else {
			tb_ctl_stop(tb->ctl);
		}
	}
	mutex_unlock(&tb->lock);

	return ret;
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_suspend_noirq, "thunderbolt_apple");

/**
 * tb_domain_resume_noirq() - Resume a domain
 * @tb: Domain to resume
 *
 * Re-starts the control channel, and resumes all devices connected to
 * the domain.
 *
 * Return: %0 on success, negative errno otherwise.
 */
int tb_domain_resume_noirq(struct tb *tb)
{
	int ret = 0;

	mutex_lock(&tb->lock);
	/*
	 * End the hold before resume_noirq(), where a stopped channel would be
	 * started: hotplug events and XDomain responses then reach the
	 * connection manager from the same point as without the hold. Requests
	 * still wait for tb->lock, which is held until the resume is done.
	 */
	if (tb->noirq_ctl_retained) {
		WRITE_ONCE(tb->noirq_ctl_retained, false);
		tb_dbg(tb, "XDomain control channel remained active\n");
	} else {
		tb_ctl_start(tb->ctl);
	}
	if (tb->cm_ops->resume_noirq)
		ret = tb->cm_ops->resume_noirq(tb);
	mutex_unlock(&tb->lock);

	return ret;
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_resume_noirq, "thunderbolt_apple");

int tb_domain_suspend(struct tb *tb)
{
	return tb->cm_ops->suspend ? tb->cm_ops->suspend(tb) : 0;
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_suspend, "thunderbolt_apple");

int tb_domain_freeze_noirq(struct tb *tb)
{
	int ret = 0;

	mutex_lock(&tb->lock);
	if (tb->cm_ops->freeze_noirq)
		ret = tb->cm_ops->freeze_noirq(tb);
	if (!ret)
		tb_ctl_stop(tb->ctl);
	mutex_unlock(&tb->lock);

	return ret;
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_freeze_noirq, "thunderbolt_apple");

int tb_domain_thaw_noirq(struct tb *tb)
{
	int ret = 0;

	mutex_lock(&tb->lock);
	tb_ctl_start(tb->ctl);
	if (tb->cm_ops->thaw_noirq)
		ret = tb->cm_ops->thaw_noirq(tb);
	mutex_unlock(&tb->lock);

	return ret;
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_thaw_noirq, "thunderbolt_apple");

void tb_domain_complete(struct tb *tb)
{
	if (tb->cm_ops->complete)
		tb->cm_ops->complete(tb);
}
EXPORT_SYMBOL_FOR_MODULES(tb_domain_complete, "thunderbolt_apple");

int tb_domain_runtime_suspend(struct tb *tb)
{
	if (tb->cm_ops->runtime_suspend) {
		int ret = tb->cm_ops->runtime_suspend(tb);
		if (ret)
			return ret;
	}
	tb_ctl_stop(tb->ctl);
	return 0;
}

int tb_domain_runtime_resume(struct tb *tb)
{
	tb_ctl_start(tb->ctl);
	if (tb->cm_ops->runtime_resume) {
		int ret = tb->cm_ops->runtime_resume(tb);
		if (ret)
			return ret;
	}
	return 0;
}

/**
 * tb_domain_disapprove_switch() - Disapprove switch
 * @tb: Domain the switch belongs to
 * @sw: Switch to disapprove
 *
 * This will disconnect PCIe tunnel from parent to this @sw.
 *
 * Return: %0 on success and negative errno in case of failure.
 */
int tb_domain_disapprove_switch(struct tb *tb, struct tb_switch *sw)
{
	if (!tb->cm_ops->disapprove_switch)
		return -EPERM;

	return tb->cm_ops->disapprove_switch(tb, sw);
}

/**
 * tb_domain_approve_switch() - Approve switch
 * @tb: Domain the switch belongs to
 * @sw: Switch to approve
 *
 * This will approve switch by connection manager specific means. In
 * case of success the connection manager will create PCIe tunnel from
 * parent to @sw.
 *
 * Return: %0 on success, negative errno otherwise.
 */
int tb_domain_approve_switch(struct tb *tb, struct tb_switch *sw)
{
	struct tb_switch *parent_sw;

	if (!tb->cm_ops->approve_switch)
		return -EPERM;

	/* The parent switch must be authorized before this one */
	parent_sw = tb_to_switch(sw->dev.parent);
	if (!parent_sw || !parent_sw->authorized)
		return -EINVAL;

	return tb->cm_ops->approve_switch(tb, sw);
}

/**
 * tb_domain_approve_switch_key() - Approve switch and add key
 * @tb: Domain the switch belongs to
 * @sw: Switch to approve
 *
 * For switches that support secure connect, this function first adds
 * key to the switch NVM using connection manager specific means. If
 * adding the key is successful, the switch is approved and connected.
 *
 * Return: %0 on success and negative errno in case of failure.
 */
int tb_domain_approve_switch_key(struct tb *tb, struct tb_switch *sw)
{
	struct tb_switch *parent_sw;
	int ret;

	if (!tb->cm_ops->approve_switch || !tb->cm_ops->add_switch_key)
		return -EPERM;

	/* The parent switch must be authorized before this one */
	parent_sw = tb_to_switch(sw->dev.parent);
	if (!parent_sw || !parent_sw->authorized)
		return -EINVAL;

	ret = tb->cm_ops->add_switch_key(tb, sw);
	if (ret)
		return ret;

	return tb->cm_ops->approve_switch(tb, sw);
}

/**
 * tb_domain_challenge_switch_key() - Challenge and approve switch
 * @tb: Domain the switch belongs to
 * @sw: Switch to approve
 *
 * For switches that support secure connect, this function generates
 * random challenge and sends it to the switch. The switch responds to
 * this and if the response matches our random challenge, the switch is
 * approved and connected.
 *
 * Return: %0 on success and negative errno in case of failure.
 */
int tb_domain_challenge_switch_key(struct tb *tb, struct tb_switch *sw)
{
	u8 challenge[TB_SWITCH_KEY_SIZE];
	u8 response[TB_SWITCH_KEY_SIZE];
	u8 hmac[TB_SWITCH_KEY_SIZE];
	struct tb_switch *parent_sw;
	int ret;

	if (!tb->cm_ops->approve_switch || !tb->cm_ops->challenge_switch_key)
		return -EPERM;

	/* The parent switch must be authorized before this one */
	parent_sw = tb_to_switch(sw->dev.parent);
	if (!parent_sw || !parent_sw->authorized)
		return -EINVAL;

	get_random_bytes(challenge, sizeof(challenge));
	ret = tb->cm_ops->challenge_switch_key(tb, sw, challenge, response);
	if (ret)
		return ret;

	static_assert(sizeof(hmac) == SHA256_DIGEST_SIZE);
	hmac_sha256_usingrawkey(sw->key, TB_SWITCH_KEY_SIZE,
				challenge, sizeof(challenge), hmac);

	/* The returned HMAC must match the one we calculated */
	if (crypto_memneq(response, hmac, sizeof(hmac)))
		return -EKEYREJECTED;

	return tb->cm_ops->approve_switch(tb, sw);
}

/**
 * tb_domain_disconnect_pcie_paths() - Disconnect all PCIe paths
 * @tb: Domain whose PCIe paths to disconnect
 *
 * This needs to be called in preparation for NVM upgrade of the host
 * controller. Makes sure all PCIe paths are disconnected.
 *
 * Return: %0 on success and negative errno in case of error.
 */
int tb_domain_disconnect_pcie_paths(struct tb *tb)
{
	if (!tb->cm_ops->disconnect_pcie_paths)
		return -EPERM;

	return tb->cm_ops->disconnect_pcie_paths(tb);
}

/**
 * tb_domain_approve_xdomain_paths() - Enable DMA paths for XDomain
 * @tb: Domain enabling the DMA paths
 * @xd: XDomain DMA paths are created to
 * @transmit_path: HopID we are using to send out packets
 * @transmit_ring: DMA ring used to send out packets
 * @receive_path: HopID the other end is using to send packets to us
 * @receive_ring: DMA ring used to receive packets from @receive_path
 *
 * Calls connection manager specific method to enable DMA paths to the
 * XDomain in question.
 *
 * Return:
 * * %0 - On success.
 * * %-ENOTSUPP - If the connection manager implementation does not support
 *   XDomains.
 * * Negative errno - An error occurred.
 */
int tb_domain_approve_xdomain_paths(struct tb *tb, struct tb_xdomain *xd,
				    int transmit_path, int transmit_ring,
				    int receive_path, int receive_ring)
{
	if (!tb->cm_ops->approve_xdomain_paths)
		return -ENOTSUPP;

	return tb->cm_ops->approve_xdomain_paths(tb, xd, transmit_path,
			transmit_ring, receive_path, receive_ring);
}

static void tb_domain_reset_interface(struct tb *tb)
{
	struct tb_nhi *nhi = tb->nhi;

	if (!nhi->ops->reset_interface)
		return;

	guard(mutex)(&tb->lock);

	/* The reset clears the ring state so stop the control channel */
	tb_ctl_stop(tb->ctl);
	nhi->ops->reset_interface(nhi);
	tb_ctl_start(tb->ctl);
}

/**
 * tb_domain_disconnect_xdomain_paths() - Disable DMA paths for XDomain
 * @tb: Domain disabling the DMA paths
 * @xd: XDomain whose DMA paths are disconnected
 * @transmit_path: HopID we are using to send out packets
 * @transmit_ring: DMA ring used to send out packets
 * @receive_path: HopID the other end is using to send packets to us
 * @receive_ring: DMA ring used to receive packets from @receive_path
 *
 * Calls connection manager specific method to disconnect DMA paths to
 * the XDomain in question.
 *
 * Return:
 * * %0 - On success.
 * * %-ENOTSUPP - If the connection manager implementation does not support
 *   XDomains.
 * * Negative errno - An error occurred.
 */
int tb_domain_disconnect_xdomain_paths(struct tb *tb, struct tb_xdomain *xd,
				       int transmit_path, int transmit_ring,
				       int receive_path, int receive_ring)
{
	int ret;

	if (!tb->cm_ops->disconnect_xdomain_paths)
		return -ENOTSUPP;

	ret = tb->cm_ops->disconnect_xdomain_paths(tb, xd, transmit_path,
			transmit_ring, receive_path, receive_ring);
	if (ret)
		return ret;

	if (tb->nhi->quirks & QUIRK_RESET_DMA_ON_TEARDOWN)
		tb_domain_reset_interface(tb);

	return 0;
}

static int disconnect_xdomain(struct device *dev, void *data)
{
	struct tb_xdomain *xd;
	struct tb *tb = data;
	int ret = 0;

	xd = tb_to_xdomain(dev);
	if (xd && xd->tb == tb)
		ret = tb_xdomain_disable_all_paths(xd);

	return ret;
}

/**
 * tb_domain_disconnect_all_paths() - Disconnect all paths for the domain
 * @tb: Domain whose paths are disconnected
 *
 * This function can be used to disconnect all paths (PCIe, XDomain) for
 * example in preparation for host NVM firmware upgrade. After this is
 * called the paths cannot be established without resetting the switch.
 *
 * Return: %0 in case of success and negative errno otherwise.
 */
int tb_domain_disconnect_all_paths(struct tb *tb)
{
	int ret;

	ret = tb_domain_disconnect_pcie_paths(tb);
	if (ret)
		return ret;

	return bus_for_each_dev(&tb_bus_type, NULL, tb, disconnect_xdomain);
}

struct unregister_context {
	const struct tb *tb;
	int n;
};

static int unregister_unplugged_xdomain(struct device *dev, void *data)
{
	struct unregister_context *ctx = data;
	struct tb_xdomain *xd;

	xd = tb_to_xdomain(dev);
	if (xd && xd->tb == ctx->tb && xd->is_unplugged) {
		tb_xdomain_unregister(xd);
		ctx->n++;
	}
	return 0;
}

int tb_domain_unregister_unplugged_xdomains(struct tb *tb)
{
	struct unregister_context ctx;

	ctx.tb = tb_domain_get(tb);
	ctx.n = 0;
	bus_for_each_dev(&tb_bus_type, NULL, &ctx, unregister_unplugged_xdomain);
	tb_domain_put(tb);

	return ctx.n;
}

int tb_domain_init(void)
{
	int ret;

	tb_configfs_init();
	tb_debugfs_init();
	tb_acpi_init();

	ret = tb_xdomain_init();
	if (ret)
		goto err_acpi;
	ret = bus_register(&tb_bus_type);
	if (ret)
		goto err_xdomain;
	tb_dp_pm_gate_init();

	return 0;

err_xdomain:
	tb_xdomain_exit();
err_acpi:
	tb_acpi_exit();
	tb_debugfs_exit();

	return ret;
}

void tb_domain_exit(void)
{
	tb_ctl_frames_exit();
	tb_dp_pm_gate_exit();
	bus_unregister(&tb_bus_type);
	ida_destroy(&tb_domain_ida);
	tb_nvm_exit();
	tb_xdomain_exit();
	tb_acpi_exit();
	tb_debugfs_exit();
	tb_configfs_exit();
}
