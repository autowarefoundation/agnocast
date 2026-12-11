// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_internal.h"

// =========================================
// Initialize and cleanup

#if KERNEL_VERSION(6, 2, 0) <= LINUX_VERSION_CODE
static char * agnocast_devnode(const struct device * dev, umode_t * mode)
#else
static char * agnocast_devnode(struct device * dev, umode_t * mode)
#endif
{
  if (mode) {
    *mode = 0666;
  }
  return NULL;
}

static const struct file_operations fops = {
  .owner = THIS_MODULE,
  .unlocked_ioctl = agnocast_ioctl,
  .release = agnocast_release,
};

int agnocast_init_device(void)
{
  int ret;

  major = register_chrdev(0, "agnocast" /*device driver name*/, &fops);
  if (major < 0) {
    pr_err("agnocast: register_chrdev failed: %d\n", major);
    return major;
  }

#if KERNEL_VERSION(6, 3, 0) <= LINUX_VERSION_CODE
  agnocast_class = class_create("agnocast_class");
#else
  agnocast_class = class_create(THIS_MODULE, "agnocast_class");
#endif
  if (IS_ERR(agnocast_class)) {
    ret = PTR_ERR(agnocast_class);
    pr_err("agnocast: class_create failed: %d\n", ret);
    goto err_unregister_chrdev;
  }

  agnocast_class->devnode = agnocast_devnode;
  agnocast_device =
    device_create(agnocast_class, NULL, MKDEV(major, 0), NULL, "agnocast" /*file name*/);
  if (IS_ERR(agnocast_device)) {
    ret = PTR_ERR(agnocast_device);
    pr_err("agnocast: device_create failed: %d\n", ret);
    goto err_class_destroy;
  }

  return 0;

err_class_destroy:
  class_destroy(agnocast_class);
err_unregister_chrdev:
  unregister_chrdev(major, "agnocast");
  return ret;
}
