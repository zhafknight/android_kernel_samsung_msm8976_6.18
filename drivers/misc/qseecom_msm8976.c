// SPDX-License-Identifier: GPL-2.0-only
/*
 * Legacy Qualcomm QSEECOM + ION character device compatibility driver
 * for MSM8976 / APQ8076 (Samsung Galaxy Tab S2 VE SM-T813 / SM-T819)
 * on mainline Linux 6.18.
 *
 * Provides:
 *   - /dev/ion      (legacy Android ION allocator backed by 32-bit DMA CMA + dma-buf)
 *   - /dev/qseecom  (Qualcomm QSEE TrustZone communicator using ARMv8 SMC ABI)
 */

#define pr_fmt(fmt) "qseecom: " fmt

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/freezer.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/iosys-map.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/sched/signal.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <uapi/linux/qseecom.h>

MODULE_IMPORT_NS("DMA_BUF");

/* =========================================================================
 * Part 1: Legacy /dev/ion Compatibility Shim (32-bit CMA DMA-BUF backed)
 * ========================================================================= */

typedef int ion_user_handle_t;

struct msm_ion_allocation_data {
	size_t len;
	size_t align;
	unsigned int heap_id_mask;
	unsigned int flags;
	ion_user_handle_t handle;
};

struct msm_ion_fd_data {
	ion_user_handle_t handle;
	int fd;
};

struct msm_ion_handle_data {
	ion_user_handle_t handle;
};

struct msm_ion_custom_data {
	unsigned int cmd;
	unsigned long arg;
};

#define MSM_ION_IOC_MAGIC	'I'
#define MSM_ION_IOC_ALLOC	_IOWR(MSM_ION_IOC_MAGIC, 0, struct msm_ion_allocation_data)
#define MSM_ION_IOC_FREE	_IOWR(MSM_ION_IOC_MAGIC, 1, struct msm_ion_handle_data)
#define MSM_ION_IOC_MAP		_IOWR(MSM_ION_IOC_MAGIC, 2, struct msm_ion_fd_data)
#define MSM_ION_IOC_SHARE	_IOWR(MSM_ION_IOC_MAGIC, 4, struct msm_ion_fd_data)
#define MSM_ION_IOC_IMPORT	_IOWR(MSM_ION_IOC_MAGIC, 5, struct msm_ion_fd_data)
#define MSM_ION_IOC_CUSTOM	_IOWR(MSM_ION_IOC_MAGIC, 6, struct msm_ion_custom_data)
#define MSM_ION_IOC_SYNC	_IOWR(MSM_ION_IOC_MAGIC, 7, struct msm_ion_fd_data)

#ifdef CONFIG_COMPAT
struct compat_msm_ion_allocation_data {
	compat_size_t len;
	compat_size_t align;
	compat_uint_t heap_id_mask;
	compat_uint_t flags;
	compat_int_t handle;
};

struct compat_msm_ion_handle_data {
	compat_int_t handle;
};

struct compat_msm_ion_custom_data {
	compat_uint_t cmd;
	compat_ulong_t arg;
};

#define COMPAT_MSM_ION_IOC_ALLOC	_IOWR(MSM_ION_IOC_MAGIC, 0, struct compat_msm_ion_allocation_data)
#define COMPAT_MSM_ION_IOC_FREE		_IOWR(MSM_ION_IOC_MAGIC, 1, struct compat_msm_ion_handle_data)
#define COMPAT_MSM_ION_IOC_CUSTOM	_IOWR(MSM_ION_IOC_MAGIC, 6, struct compat_msm_ion_custom_data)
#endif

struct msm_ion_buf {
	struct kref ref;
	struct device *dev;
	size_t size;
	void *virt;
	dma_addr_t dma_addr;
	struct dma_buf *ext_dmabuf;
};

struct msm_ion_attachment {
	struct sg_table sgt;
};

struct msm_ion_client {
	struct mutex lock;
	struct idr idr;
};

static struct device *msm_ion_default_dev;

static void msm_ion_buf_destroy(struct kref *kref)
{
	struct msm_ion_buf *buf = container_of(kref, struct msm_ion_buf, ref);

	if (buf->ext_dmabuf) {
		dma_buf_put(buf->ext_dmabuf);
		kfree(buf);
		return;
	}
	if (buf->virt)
		dma_free_coherent(buf->dev, buf->size, buf->virt, buf->dma_addr);
	kfree(buf);
}

static int msm_ion_dma_buf_attach(struct dma_buf *dmabuf,
				  struct dma_buf_attachment *attachment)
{
	struct msm_ion_buf *buf = dmabuf->priv;
	struct msm_ion_attachment *a;
	int ret;

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;

	ret = dma_get_sgtable(buf->dev, &a->sgt, buf->virt, buf->dma_addr,
			      buf->size);
	if (ret < 0) {
		kfree(a);
		return ret;
	}

	attachment->priv = a;
	return 0;
}

static void msm_ion_dma_buf_detach(struct dma_buf *dmabuf,
				   struct dma_buf_attachment *attachment)
{
	struct msm_ion_attachment *a = attachment->priv;

	if (!a)
		return;
	sg_free_table(&a->sgt);
	kfree(a);
}

static struct sg_table *
msm_ion_map_dma_buf(struct dma_buf_attachment *attachment,
		    enum dma_data_direction dir)
{
	struct msm_ion_attachment *a = attachment->priv;
	int ret;

	ret = dma_map_sgtable(attachment->dev, &a->sgt, dir, 0);
	if (ret)
		return ERR_PTR(ret);
	return &a->sgt;
}

static void msm_ion_unmap_dma_buf(struct dma_buf_attachment *attachment,
				  struct sg_table *table,
				  enum dma_data_direction dir)
{
	dma_unmap_sgtable(attachment->dev, table, dir, 0);
}

static int msm_ion_dma_buf_mmap(struct dma_buf *dmabuf,
				struct vm_area_struct *vma)
{
	struct msm_ion_buf *buf = dmabuf->priv;
	size_t size = vma->vm_end - vma->vm_start;

	if (size > buf->size)
		return -EINVAL;

	return dma_mmap_coherent(buf->dev, vma, buf->virt, buf->dma_addr, size);
}

static int msm_ion_dma_buf_vmap(struct dma_buf *dmabuf, struct iosys_map *map)
{
	struct msm_ion_buf *buf = dmabuf->priv;

	iosys_map_set_vaddr(map, buf->virt);
	return 0;
}

static void msm_ion_dma_buf_release(struct dma_buf *dmabuf)
{
	struct msm_ion_buf *buf = dmabuf->priv;

	kref_put(&buf->ref, msm_ion_buf_destroy);
}

static const struct dma_buf_ops msm_ion_dma_buf_ops = {
	.attach = msm_ion_dma_buf_attach,
	.detach = msm_ion_dma_buf_detach,
	.map_dma_buf = msm_ion_map_dma_buf,
	.unmap_dma_buf = msm_ion_unmap_dma_buf,
	.mmap = msm_ion_dma_buf_mmap,
	.vmap = msm_ion_dma_buf_vmap,
	.release = msm_ion_dma_buf_release,
};

static struct miscdevice msm_ion_miscdev;

static int msm_ion_open(struct inode *inode, struct file *file)
{
	struct msm_ion_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	mutex_init(&client->lock);
	idr_init(&client->idr);
	file->private_data = client;
	return 0;
}

static int msm_ion_release(struct inode *inode, struct file *file)
{
	struct msm_ion_client *client = file->private_data;
	struct msm_ion_buf *buf;
	int id;

	if (!client)
		return 0;

	mutex_lock(&client->lock);
	idr_for_each_entry(&client->idr, buf, id)
		kref_put(&buf->ref, msm_ion_buf_destroy);
	idr_destroy(&client->idr);
	mutex_unlock(&client->lock);
	kfree(client);
	return 0;
}

#define MSM_ION_FLAG_CACHED		BIT(0)
#define MSM_ION_FLAG_FORCE_CONTIGUOUS	BIT(30)
/* Exact contiguous ION heaps on MSM8976: CP_MM (8), QSEECOM (27), AUDIO (28) */
#define MSM_ION_CONTIG_HEAP_IDS	(BIT(8) | BIT(27) | BIT(28))

static struct dma_heap *msm_ion_sys_heap;
static struct dma_heap *msm_ion_sys_uncached_heap;

static struct dma_buf *msm_ion_alloc_sys_dmabuf(size_t len, unsigned int flags)
{
	struct dma_heap *heap;

	if (flags & MSM_ION_FLAG_CACHED) {
		heap = READ_ONCE(msm_ion_sys_heap);
		if (!heap) {
			heap = dma_heap_find("system");
			if (heap)
				WRITE_ONCE(msm_ion_sys_heap, heap);
		}
	} else {
		heap = READ_ONCE(msm_ion_sys_uncached_heap);
		if (!heap) {
			heap = dma_heap_find("system-uncached");
			if (heap)
				WRITE_ONCE(msm_ion_sys_uncached_heap, heap);
		}
		if (!heap) {
			heap = READ_ONCE(msm_ion_sys_heap);
			if (!heap) {
				heap = dma_heap_find("system");
				if (heap)
					WRITE_ONCE(msm_ion_sys_heap, heap);
			}
		}
	}

	if (!heap)
		return ERR_PTR(-ENODEV);

	return dma_heap_buffer_alloc(heap, PAGE_ALIGN(len),
				     O_RDWR | O_CLOEXEC, 0);
}

static int msm_ion_do_alloc(struct msm_ion_client *client,
			    struct msm_ion_allocation_data *req)
{
	struct device *alloc_dev;
	struct msm_ion_buf *buf;
	size_t size;
	int id;

	if (!req->len)
		return -EINVAL;

	/*
	 * Non-contiguous heaps (ION_IOMMU_HEAP_ID / ION_SYSTEM_HEAP_ID ONLY, or
	 * Codec2 C2AllocatorIon's wildcard ~0U mask) allocate from the
	 * scatter-gather system dma-heap so multi-MB camera/video buffers never
	 * exhaust 32-bit CMA.
	 * NEVER divert to system_heap if ANY explicit contiguous heap bit
	 * (e.g. BIT(27) ION_QSECOM_HEAP_ID) is set in a non-wildcard heap_id_mask,
	 * even when BIT(25) is also passed as a fallback mask by libQSEEComAPI.so!
	 */
	if ((req->heap_id_mask == ~0U ||
	     !(req->heap_id_mask & MSM_ION_CONTIG_HEAP_IDS)) &&
	    !(req->flags & MSM_ION_FLAG_FORCE_CONTIGUOUS)) {
		struct dma_buf *dmabuf;

		dmabuf = msm_ion_alloc_sys_dmabuf(req->len, req->flags);
		if (!IS_ERR(dmabuf)) {
			buf = kzalloc(sizeof(*buf), GFP_KERNEL);
			if (!buf) {
				dma_buf_put(dmabuf);
				return -ENOMEM;
			}
			kref_init(&buf->ref);
			buf->ext_dmabuf = dmabuf;
			buf->size = dmabuf->size;

			mutex_lock(&client->lock);
			id = idr_alloc(&client->idr, buf, 1, INT_MAX, GFP_KERNEL);
			mutex_unlock(&client->lock);
			if (id < 0) {
				kref_put(&buf->ref, msm_ion_buf_destroy);
				return id;
			}
			req->handle = id;
			return 0;
		}
	}

	/*
	 * Pad/align QSEE shared buffers to 64 KiB so QSEE XPU/MPU protection
	 * never overlaps adjacent CMA allocations on other CPUs.
	 */
	size = ALIGN(req->len, SZ_64K);
	if (size < req->len)
		return -EINVAL;

	alloc_dev = READ_ONCE(msm_ion_default_dev);
	if (!alloc_dev) {
		alloc_dev = msm_ion_miscdev.this_device;
		if (!alloc_dev)
			return -ENODEV;
		dma_coerce_mask_and_coherent(alloc_dev, DMA_BIT_MASK(32));
	}

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	kref_init(&buf->ref);
	buf->dev = alloc_dev;
	buf->size = size;
	buf->virt = dma_alloc_coherent(alloc_dev, size, &buf->dma_addr,
				       GFP_KERNEL);
	if (!buf->virt) {
		pr_err("ion dma_alloc_coherent(%zu) failed\n", size);
		kfree(buf);
		return -ENOMEM;
	}

	/*
	 * IMPORTANT: IDR handle MUST start at 1, never 0!
	 * Qualcomm's libQSEEComAPI.so checks `if (!alloc_data.handle)` and
	 * treats handle == 0 as an allocation failure.
	 */
	mutex_lock(&client->lock);
	id = idr_alloc(&client->idr, buf, 1, INT_MAX, GFP_KERNEL);
	mutex_unlock(&client->lock);
	if (id < 0) {
		dma_free_coherent(alloc_dev, size, buf->virt, buf->dma_addr);
		kfree(buf);
		return id;
	}

	req->handle = id;
	return 0;
}

static int msm_ion_do_free(struct msm_ion_client *client, int handle)
{
	struct msm_ion_buf *buf;

	if (handle <= 0)
		return -EINVAL;

	mutex_lock(&client->lock);
	buf = idr_remove(&client->idr, handle);
	mutex_unlock(&client->lock);
	if (!buf)
		return -EINVAL;

	kref_put(&buf->ref, msm_ion_buf_destroy);
	return 0;
}

static int msm_ion_do_share(struct msm_ion_client *client,
			    struct msm_ion_fd_data *req)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct msm_ion_buf *buf;
	struct dma_buf *dmabuf;
	int fd;

	if (req->handle <= 0)
		return -EINVAL;

	mutex_lock(&client->lock);
	buf = idr_find(&client->idr, req->handle);
	if (buf)
		kref_get(&buf->ref);
	mutex_unlock(&client->lock);
	if (!buf)
		return -EINVAL;

	if (buf->ext_dmabuf) {
		get_dma_buf(buf->ext_dmabuf);
		fd = dma_buf_fd(buf->ext_dmabuf, O_CLOEXEC);
		if (fd < 0)
			dma_buf_put(buf->ext_dmabuf);
		kref_put(&buf->ref, msm_ion_buf_destroy);
		if (fd < 0)
			return fd;
		req->fd = fd;
		return 0;
	}

	exp_info.ops = &msm_ion_dma_buf_ops;
	exp_info.size = buf->size;
	exp_info.flags = O_RDWR;
	exp_info.priv = buf;

	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		kref_put(&buf->ref, msm_ion_buf_destroy);
		return PTR_ERR(dmabuf);
	}

	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);
		return fd;
	}

	req->fd = fd;
	return 0;
}

static int msm_ion_do_import(struct msm_ion_client *client,
			     struct msm_ion_fd_data *req)
{
	struct dma_buf *dmabuf;
	struct msm_ion_buf *buf;
	int id;

	dmabuf = dma_buf_get(req->fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	if (dmabuf->ops == &msm_ion_dma_buf_ops) {
		buf = dmabuf->priv;
		kref_get(&buf->ref);
		dma_buf_put(dmabuf);
	} else {
		buf = kzalloc(sizeof(*buf), GFP_KERNEL);
		if (!buf) {
			dma_buf_put(dmabuf);
			return -ENOMEM;
		}
		kref_init(&buf->ref);
		buf->ext_dmabuf = dmabuf;
		buf->size = dmabuf->size;
	}

	mutex_lock(&client->lock);
	id = idr_alloc(&client->idr, buf, 1, INT_MAX, GFP_KERNEL);
	mutex_unlock(&client->lock);
	if (id < 0) {
		kref_put(&buf->ref, msm_ion_buf_destroy);
		return id;
	}

	req->handle = id;
	return 0;
}

struct msm_ion_flush_hdr {
	int handle;
	int fd;
};

static int msm_ion_do_custom_cache(struct msm_ion_client *client,
				   unsigned int custom_cmd,
				   void __user *custom_arg)
{
	struct msm_ion_flush_hdr fl;
	struct dma_buf *dmabuf = NULL;
	unsigned int nr = _IOC_NR(custom_cmd);

	if (_IOC_TYPE(custom_cmd) != 'M' || nr > 2) {
		mb();
		return 0;
	}

	if (!custom_arg || copy_from_user(&fl, custom_arg, sizeof(fl))) {
		mb();
		return 0;
	}

	if (fl.handle > 0) {
		struct msm_ion_buf *buf;

		mutex_lock(&client->lock);
		buf = idr_find(&client->idr, fl.handle);
		if (buf && buf->ext_dmabuf) {
			dmabuf = buf->ext_dmabuf;
			get_dma_buf(dmabuf);
		}
		mutex_unlock(&client->lock);
	}
	if (!dmabuf && fl.fd >= 0) {
		struct dma_buf *d = dma_buf_get(fl.fd);

		if (!IS_ERR(d)) {
			if (d->ops != &msm_ion_dma_buf_ops)
				dmabuf = d;
			else
				dma_buf_put(d);
		}
	}

	if (!dmabuf) {
		mb();
		return 0;
	}

	switch (nr) {
	case 0: /* ION_IOC_CLEAN_CACHES */
		dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE);
		break;
	case 1: /* ION_IOC_INV_CACHES */
		dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
		break;
	case 2: /* ION_IOC_CLEAN_INV_CACHES */
		dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE);
		dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
		break;
	}
	dma_buf_put(dmabuf);
	return 0;
}

static long msm_ion_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct msm_ion_client *client = file->private_data;
	void __user *argp = (void __user *)arg;
	int ret;

	switch (cmd) {
	case MSM_ION_IOC_ALLOC: {
		struct msm_ion_allocation_data data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		ret = msm_ion_do_alloc(client, &data);
		if (ret)
			return ret;
		if (copy_to_user(argp, &data, sizeof(data))) {
			msm_ion_do_free(client, data.handle);
			return -EFAULT;
		}
		return 0;
	}
	case MSM_ION_IOC_FREE: {
		struct msm_ion_handle_data data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		return msm_ion_do_free(client, data.handle);
	}
	case MSM_ION_IOC_MAP:
	case MSM_ION_IOC_SHARE: {
		struct msm_ion_fd_data data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		ret = msm_ion_do_share(client, &data);
		if (ret)
			return ret;
		if (copy_to_user(argp, &data, sizeof(data)))
			return -EFAULT;
		return 0;
	}
	case MSM_ION_IOC_IMPORT: {
		struct msm_ion_fd_data data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		ret = msm_ion_do_import(client, &data);
		if (ret)
			return ret;
		if (copy_to_user(argp, &data, sizeof(data))) {
			msm_ion_do_free(client, data.handle);
			return -EFAULT;
		}
		return 0;
	}
	case MSM_ION_IOC_SYNC: {
		struct msm_ion_fd_data data;
		struct dma_buf *dmabuf;

		if (!copy_from_user(&data, argp, sizeof(data)) && data.fd >= 0) {
			dmabuf = dma_buf_get(data.fd);
			if (!IS_ERR(dmabuf)) {
				if (dmabuf->ops != &msm_ion_dma_buf_ops)
					dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
				dma_buf_put(dmabuf);
			}
		}
		mb();
		return 0;
	}
	case MSM_ION_IOC_CUSTOM: {
		struct msm_ion_custom_data data;

		if (copy_from_user(&data, argp, sizeof(data)))
			return -EFAULT;
		return msm_ion_do_custom_cache(client, data.cmd,
					       (void __user *)data.arg);
	}
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long msm_ion_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct msm_ion_client *client = file->private_data;
	void __user *argp = compat_ptr(arg);
	int ret;

	switch (cmd) {
	case COMPAT_MSM_ION_IOC_ALLOC: {
		struct compat_msm_ion_allocation_data d32;
		struct msm_ion_allocation_data d64;

		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.len = d32.len;
		d64.align = d32.align;
		d64.heap_id_mask = d32.heap_id_mask;
		d64.flags = d32.flags;
		d64.handle = d32.handle;
		ret = msm_ion_do_alloc(client, &d64);
		if (ret)
			return ret;
		d32.handle = d64.handle;
		if (copy_to_user(argp, &d32, sizeof(d32))) {
			msm_ion_do_free(client, d64.handle);
			return -EFAULT;
		}
		return 0;
	}
	case COMPAT_MSM_ION_IOC_FREE: {
		struct compat_msm_ion_handle_data d32;

		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		return msm_ion_do_free(client, d32.handle);
	}
	case COMPAT_MSM_ION_IOC_CUSTOM: {
		struct compat_msm_ion_custom_data d32;

		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		return msm_ion_do_custom_cache(client, d32.cmd,
					       compat_ptr(d32.arg));
	}
	case MSM_ION_IOC_MAP:
	case MSM_ION_IOC_SHARE:
	case MSM_ION_IOC_IMPORT:
	case MSM_ION_IOC_SYNC:
		return msm_ion_ioctl(file, cmd, (unsigned long)argp);
	default:
		return -ENOTTY;
	}
}
#endif

static const struct file_operations msm_ion_fops = {
	.owner = THIS_MODULE,
	.open = msm_ion_open,
	.release = msm_ion_release,
	.unlocked_ioctl = msm_ion_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = msm_ion_compat_ioctl,
#endif
};

static struct miscdevice msm_ion_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ion",
	.fops = &msm_ion_fops,
	.mode = 0666,
};

/* =========================================================================
 * Part 2: Qualcomm QSEECOM TrustZone Driver (/dev/qseecom)
 * ========================================================================= */

#define QSEOS_VERSION_14			0x14
#define QSEE_VERSION_00				0x400000
#define QSEE_VERSION_02				0x402000
#define QSEE_VERSION_03				0x403000
#define QSEE_CE_CLK_100MHZ			100000000

#define FEATURE_ID_QSEE				10
#define FEATURE_ID_WHITELIST			15
#define MAKE_WHITELIST_VERSION(maj, min, pat) \
	((((maj) & 0x3FF) << 22) | (((min) & 0x3FF) << 12) | ((pat) & 0xFFF))

/* ARMv8 SMC Owner & Service IDs (from 3.10 include/soc/qcom/qseecomi.h) */
#define TZ_OWNER_SIP				2
#define TZ_OWNER_TZ_APPS			48
#define TZ_OWNER_QSEE_OS			50

#define TZ_SVC_APP_ID_PLACEHOLDER		0
#define TZ_SVC_APP_MGR				1
#define TZ_SVC_LISTENER				2
#define TZ_SVC_EXTERNAL				3
#define TZ_SVC_RPMB				4
#define TZ_SVC_INFO				6
#define TZ_SVC_ES				16

/* QSEOS response codes */
#define QSEOS_RESULT_SUCCESS			0
#define QSEOS_RESULT_INCOMPLETE			1
#define QSEOS_RESULT_FAILURE			0xFFFFFFFFU

#define QSEOS_APP_ID_RESP_TYPE			0xEE01U
#define QSEOS_LISTENER_ID_RESP_TYPE		0xEE02U

/* QSEOS service command IDs */
#define QSEOS_RPMB_PROVISION_KEY_COMMAND	0x0E
#define QSEOS_RPMB_ERASE_COMMAND		0x0F
#define QSEOS_RPMB_CHECK_PROV_STATUS_COMMAND	0x1B

#define RPMB_SERVICE				0x2000
#define SSD_SERVICE				0x3000

#define QSEECOM_MAX_SG_ENTRY			512
#define PHY_ADDR_4G				(1ULL << 32)

/* SCM parameter packing matching qcom_scm-smc.h */
#define QSEECOM_SCM_VAL				0x0
#define QSEECOM_SCM_RO				0x1
#define QSEECOM_SCM_RW				0x2

#define QSEECOM_SCM_ARGS_IMPL(num, a, b, c, d, e, f, g, h, ...) \
	(((num) & 0xf) | \
	 (((a) & 0x3) << 4) | (((b) & 0x3) << 6) | \
	 (((c) & 0x3) << 8) | (((d) & 0x3) << 10) | \
	 (((e) & 0x3) << 12) | (((f) & 0x3) << 14) | \
	 (((g) & 0x3) << 16) | (((h) & 0x3) << 18))
#define QSEECOM_SCM_ARGS(...) \
	QSEECOM_SCM_ARGS_IMPL(__VA_ARGS__, 0, 0, 0, 0, 0, 0, 0, 0)

struct sglist_info {
	u32 index_and_flags;
	u32 size_or_count;
};

#define SGLISTINFO_SET_INDEX_FLAG(contig, is64, idx) \
	((u32)((((contig) & 1U) << 31) | (((is64) & 1U) << 30) | ((idx) & 0x3fffffffU)))
#define SGLISTINFO_TABLE_SIZE	(sizeof(struct sglist_info) * MAX_ION_FD)

struct qseecom_scm_resp {
	u32 result;
	u32 resp_type;
	u32 data;
};

enum qseecom_handle_type {
	QSEECOM_CLIENT_APP = 1,
	QSEECOM_LISTENER_SERVICE,
	QSEECOM_SECURE_SERVICE,
	QSEECOM_GENERIC,
	QSEECOM_UNAVAILABLE_CLIENT_APP,
};

struct qseecom_dmabuf_map {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	struct iosys_map vmap_iosys;
	bool is_msm_ion;
	bool has_vmap;
	void *virt;
	phys_addr_t phys;
	size_t size;
	unsigned int nents;
};

struct qseecom_listener {
	struct list_head list;
	u32 id;
	void __user *user_virt_sb_base;
	u8 *sb_virt;
	phys_addr_t sb_phys;
	size_t sb_length;
	struct qseecom_dmabuf_map dma_map;
	wait_queue_head_t rcv_req_wq;
	int rcv_req_flag;
	int send_resp_flag;
	bool in_use;
	struct sglist_info sglistinfo[MAX_ION_FD];
	u32 sglist_cnt;
};

struct qseecom_app_entry {
	struct list_head list;
	u32 app_id;
	u32 ref_cnt;
	u32 app_arch;
	char app_name[MAX_APP_NAME_SIZE];
};

struct qseecom_client_state {
	u32 app_id;
	u32 app_arch;
	char app_name[MAX_APP_NAME_SIZE];
	u8 *sb_virt;
	phys_addr_t sb_phys;
	unsigned long user_virt_sb_base;
	size_t sb_length;
	struct qseecom_dmabuf_map dma_map;
};

struct qseecom_dev_handle {
	enum qseecom_handle_type type;
	struct qseecom_client_state client;
	u32 listener_id;
	bool released;
	int abort;
	wait_queue_head_t abort_wq;
	atomic_t ioctl_count;
	bool perf_enabled;
	struct sglist_info sglistinfo[MAX_ION_FD];
	u32 sglist_cnt;
};

struct qseecom_state {
	struct device *dev;
	struct list_head listener_list;
	spinlock_t listener_lock;
	struct list_head app_list;
	spinlock_t app_lock;
	wait_queue_head_t send_resp_wq;
	wait_queue_head_t listener_reg_wq;
	int send_resp_flag;

	u32 qseos_version;
	u32 qsee_version;
	bool whitelist_support;
	bool commonlib_loaded;
	bool appsbl_qseecom_support;

	struct clk *core_clk_src;
	struct clk *core_clk;
	struct clk *iface_clk;
	struct clk *bus_clk;
	unsigned int clk_refcnt;
	u32 ce_opp_freq_hz;

	void *log_buf_va;
	dma_addr_t log_buf_pa;
};

static struct qseecom_state qseecom;
static DEFINE_MUTEX(app_access_lock);
static DEFINE_MUTEX(clk_access_lock);

/* ----- Crypto Engine Clock Helpers ----- */

static int qseecom_clk_enable(void)
{
	int ret = 0;

	mutex_lock(&clk_access_lock);
	if (qseecom.clk_refcnt > 0) {
		qseecom.clk_refcnt++;
		mutex_unlock(&clk_access_lock);
		return 0;
	}

	if (qseecom.core_clk) {
		ret = clk_prepare_enable(qseecom.core_clk);
		if (ret)
			goto err_out;
	}
	if (qseecom.iface_clk) {
		ret = clk_prepare_enable(qseecom.iface_clk);
		if (ret)
			goto err_core;
	}
	if (qseecom.bus_clk) {
		ret = clk_prepare_enable(qseecom.bus_clk);
		if (ret)
			goto err_iface;
	}

	qseecom.clk_refcnt = 1;
	mutex_unlock(&clk_access_lock);
	return 0;

err_iface:
	if (qseecom.iface_clk)
		clk_disable_unprepare(qseecom.iface_clk);
err_core:
	if (qseecom.core_clk)
		clk_disable_unprepare(qseecom.core_clk);
err_out:
	mutex_unlock(&clk_access_lock);
	return ret;
}

static void qseecom_clk_disable(void)
{
	mutex_lock(&clk_access_lock);
	if (qseecom.clk_refcnt == 0) {
		mutex_unlock(&clk_access_lock);
		return;
	}
	qseecom.clk_refcnt--;
	if (qseecom.clk_refcnt == 0) {
		if (qseecom.bus_clk)
			clk_disable_unprepare(qseecom.bus_clk);
		if (qseecom.iface_clk)
			clk_disable_unprepare(qseecom.iface_clk);
		if (qseecom.core_clk)
			clk_disable_unprepare(qseecom.core_clk);
	}
	mutex_unlock(&clk_access_lock);
}

/* ----- DMA-BUF Mapping Helpers ----- */

static int qseecom_dmabuf_map_fd(int fd, bool need_vmap,
				 struct qseecom_dmabuf_map *out)
{
	struct dma_buf *dmabuf;
	int ret;

	memset(out, 0, sizeof(*out));
	if (fd <= 0)
		return -EINVAL;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	out->dmabuf = dmabuf;
	if (dmabuf->ops == &msm_ion_dma_buf_ops) {
		struct msm_ion_buf *buf = dmabuf->priv;

		out->is_msm_ion = true;
		out->virt = buf->virt;
		out->phys = (phys_addr_t)buf->dma_addr;
		out->size = buf->size;
		out->nents = 1;
		return 0;
	}

	if (!qseecom.dev) {
		dma_buf_put(dmabuf);
		memset(out, 0, sizeof(*out));
		return -ENODEV;
	}

	out->attach = dma_buf_attach(dmabuf, qseecom.dev);
	if (IS_ERR(out->attach)) {
		ret = PTR_ERR(out->attach);
		dma_buf_put(dmabuf);
		memset(out, 0, sizeof(*out));
		return ret;
	}

	out->sgt = dma_buf_map_attachment_unlocked(out->attach,
						   DMA_BIDIRECTIONAL);
	if (IS_ERR(out->sgt)) {
		ret = PTR_ERR(out->sgt);
		dma_buf_detach(dmabuf, out->attach);
		dma_buf_put(dmabuf);
		memset(out, 0, sizeof(*out));
		return ret;
	}

	if (out->sgt->nents == 0) {
		dma_buf_unmap_attachment_unlocked(out->attach, out->sgt,
						  DMA_BIDIRECTIONAL);
		dma_buf_detach(dmabuf, out->attach);
		dma_buf_put(dmabuf);
		memset(out, 0, sizeof(*out));
		return -EINVAL;
	}

	if (need_vmap) {
		ret = dma_buf_vmap_unlocked(dmabuf, &out->vmap_iosys);
		if (ret) {
			dma_buf_unmap_attachment_unlocked(out->attach, out->sgt,
							  DMA_BIDIRECTIONAL);
			dma_buf_detach(dmabuf, out->attach);
			dma_buf_put(dmabuf);
			memset(out, 0, sizeof(*out));
			return ret;
		}
		out->has_vmap = true;
		out->virt = out->vmap_iosys.vaddr;
	}

	out->phys = sg_dma_address(out->sgt->sgl);
	out->size = dmabuf->size;
	out->nents = out->sgt->nents;
	return 0;
}

static void qseecom_dmabuf_unmap(struct qseecom_dmabuf_map *map)
{
	if (!map->dmabuf)
		return;

	if (!map->is_msm_ion) {
		if (map->has_vmap)
			dma_buf_vunmap_unlocked(map->dmabuf, &map->vmap_iosys);
		if (map->sgt)
			dma_buf_unmap_attachment_unlocked(map->attach, map->sgt,
							  DMA_BIDIRECTIONAL);
		if (map->attach)
			dma_buf_detach(map->dmabuf, map->attach);
	}

	dma_buf_put(map->dmabuf);
	memset(map, 0, sizeof(*map));
}

static void qseecom_dmabuf_sync_for_device(struct qseecom_dmabuf_map *map)
{
	if (map->dmabuf && !map->is_msm_ion)
		dma_buf_end_cpu_access(map->dmabuf, DMA_BIDIRECTIONAL);
}

static void qseecom_dmabuf_sync_for_cpu(struct qseecom_dmabuf_map *map)
{
	if (map->dmabuf && !map->is_msm_ion)
		dma_buf_begin_cpu_access(map->dmabuf, DMA_BIDIRECTIONAL);
}

/* ----- ARMv8 SMC Wrappers ----- */

static int qseecom_scm_call(u32 owner, u32 svc, u32 cmd, u32 arginfo,
			    const u64 args[10], struct qseecom_scm_resp *resp)
{
	u64 res_out[3] = { 0, 0, 0 };
	int ret;

	mb();
	ret = qcom_scm_qseecom_raw_call(owner, svc, cmd, arginfo, args, res_out);
	mb();
	if (resp) {
		resp->result = (u32)res_out[0];
		resp->resp_type = (u32)res_out[1];
		resp->data = (u32)res_out[2];
	}
	return ret;
}

static int qseecom_scm_get_feat_version(u32 feat, u32 *ver_out)
{
	u64 args[10] = { feat };
	struct qseecom_scm_resp resp = { 0 };
	int ret;

	ret = qseecom_scm_call(TZ_OWNER_SIP, TZ_SVC_INFO, 0x03,
			       QSEECOM_SCM_ARGS(1, QSEECOM_SCM_VAL),
			       args, &resp);
	if (ret)
		return ret;
	*ver_out = resp.result;
	return 0;
}

static int qseecom_scm_app_lookup(const char *app_name,
				  struct qseecom_scm_resp *resp)
{
	struct qcom_tzmem_pool *pool = qcom_scm_get_tzmem_pool();
	u64 args[10] = { 0 };
	char *tzbuf;
	int ret;

	if (!pool)
		return -ENODEV;

	tzbuf = qcom_tzmem_alloc(pool, MAX_APP_NAME_SIZE, GFP_KERNEL);
	if (!tzbuf)
		return -ENOMEM;

	memset(tzbuf, 0, MAX_APP_NAME_SIZE);
	strscpy(tzbuf, app_name, MAX_APP_NAME_SIZE);
	args[0] = qcom_tzmem_to_phys(tzbuf);
	args[1] = strlen(tzbuf);

	ret = qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_APP_MGR, 0x03,
			       QSEECOM_SCM_ARGS(2, QSEECOM_SCM_RW, QSEECOM_SCM_VAL),
			       args, resp);
	qcom_tzmem_free(tzbuf);
	return ret;
}

static int qseecom_scm_app_start(u32 mdt_len, u32 img_len, phys_addr_t pa,
				 struct qseecom_scm_resp *resp)
{
	u64 args[10] = { mdt_len, img_len, pa };

	return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_APP_MGR, 0x01,
				QSEECOM_SCM_ARGS(3, QSEECOM_SCM_VAL,
						 QSEECOM_SCM_VAL, QSEECOM_SCM_VAL),
				args, resp);
}

static int qseecom_scm_app_shutdown(u32 app_id, struct qseecom_scm_resp *resp)
{
	u64 args[10] = { app_id };

	return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_APP_MGR, 0x02,
				QSEECOM_SCM_ARGS(1, QSEECOM_SCM_VAL),
				args, resp);
}

static int qseecom_scm_app_region_notify(phys_addr_t addr, size_t size,
					 struct qseecom_scm_resp *resp)
{
	u64 args[10] = { addr, size };

	return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_APP_MGR, 0x05,
				QSEECOM_SCM_ARGS(2, QSEECOM_SCM_RW, QSEECOM_SCM_VAL),
				args, resp);
}

#define QSEE_LOG_BUF_SIZE	0x8000

static int qseecom_scm_register_log_buf(phys_addr_t addr, size_t size,
					struct qseecom_scm_resp *resp)
{
	u64 args[10] = { addr, size };

	return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_APP_MGR, 0x06,
				QSEECOM_SCM_ARGS(2, QSEECOM_SCM_RW, QSEECOM_SCM_VAL),
				args, resp);
}

static int qseecom_scm_load_serv_image(u32 mdt_len, u32 img_len, phys_addr_t pa,
				       struct qseecom_scm_resp *resp)
{
	u64 args[10] = { mdt_len, img_len, pa };

	return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_APP_MGR, 0x07,
				QSEECOM_SCM_ARGS(3, QSEECOM_SCM_VAL,
						 QSEECOM_SCM_VAL, QSEECOM_SCM_VAL),
				args, resp);
}

static int qseecom_scm_reg_listener(u32 listener_id, phys_addr_t sb_pa,
				    size_t sb_len, struct qseecom_scm_resp *resp)
{
	u64 args[10] = { listener_id, sb_pa, sb_len };

	return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_LISTENER, 0x01,
				QSEECOM_SCM_ARGS(3, QSEECOM_SCM_VAL,
						 QSEECOM_SCM_RW, QSEECOM_SCM_VAL),
				args, resp);
}

static int qseecom_scm_dereg_listener(u32 listener_id,
				      struct qseecom_scm_resp *resp)
{
	u64 args[10] = { listener_id };

	return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_LISTENER, 0x02,
				QSEECOM_SCM_ARGS(1, QSEECOM_SCM_VAL),
				args, resp);
}

static int qseecom_scm_listener_rsp(u32 listener_id, u32 status,
				    const struct sglist_info *sgl,
				    struct qseecom_scm_resp *resp)
{
	u64 args[10] = { 0 };

	if (!qseecom.whitelist_support || !sgl) {
		args[0] = listener_id;
		args[1] = status;
		return qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_LISTENER, 0x03,
					QSEECOM_SCM_ARGS(2, QSEECOM_SCM_VAL,
							 QSEECOM_SCM_VAL),
					args, resp);
	} else {
		struct qcom_tzmem_pool *pool = qcom_scm_get_tzmem_pool();
		void *sg_tz;
		int ret;

		if (!pool)
			return -ENODEV;
		sg_tz = qcom_tzmem_alloc(pool, SGLISTINFO_TABLE_SIZE, GFP_KERNEL);
		if (!sg_tz)
			return -ENOMEM;

		memcpy(sg_tz, sgl, SGLISTINFO_TABLE_SIZE);
		args[0] = listener_id;
		args[1] = status;
		args[2] = qcom_tzmem_to_phys(sg_tz);
		args[3] = SGLISTINFO_TABLE_SIZE;

		ret = qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_LISTENER, 0x05,
				       QSEECOM_SCM_ARGS(4, QSEECOM_SCM_VAL,
							QSEECOM_SCM_VAL,
							QSEECOM_SCM_RW,
							QSEECOM_SCM_VAL),
				       args, resp);
		qcom_tzmem_free(sg_tz);
		return ret;
	}
}

static int qseecom_scm_client_send(u32 app_id, phys_addr_t req_pa, size_t req_len,
				   phys_addr_t rsp_pa, size_t rsp_len,
				   const struct sglist_info *sgl,
				   struct qseecom_scm_resp *resp)
{
	u64 args[10] = { 0 };

	if (!qseecom.whitelist_support) {
		args[0] = app_id;
		args[1] = req_pa;
		args[2] = req_len;
		args[3] = rsp_pa;
		args[4] = rsp_len;
		return qseecom_scm_call(TZ_OWNER_TZ_APPS,
					TZ_SVC_APP_ID_PLACEHOLDER, 0x01,
					QSEECOM_SCM_ARGS(5, QSEECOM_SCM_VAL,
							 QSEECOM_SCM_RW,
							 QSEECOM_SCM_VAL,
							 QSEECOM_SCM_RW,
							 QSEECOM_SCM_VAL),
					args, resp);
	} else {
		struct qcom_tzmem_pool *pool = qcom_scm_get_tzmem_pool();
		void *sg_tz;
		int ret;

		if (!pool)
			return -ENODEV;
		sg_tz = qcom_tzmem_alloc(pool, SGLISTINFO_TABLE_SIZE, GFP_KERNEL);
		if (!sg_tz)
			return -ENOMEM;

		memcpy(sg_tz, sgl, SGLISTINFO_TABLE_SIZE);
		args[0] = app_id;
		args[1] = req_pa;
		args[2] = req_len;
		args[3] = rsp_pa;
		args[4] = rsp_len;
		args[5] = qcom_tzmem_to_phys(sg_tz);
		args[6] = SGLISTINFO_TABLE_SIZE;

		ret = qseecom_scm_call(TZ_OWNER_TZ_APPS,
				       TZ_SVC_APP_ID_PLACEHOLDER, 0x06,
				       QSEECOM_SCM_ARGS(7, QSEECOM_SCM_VAL,
							QSEECOM_SCM_RW,
							QSEECOM_SCM_VAL,
							QSEECOM_SCM_RW,
							QSEECOM_SCM_VAL,
							QSEECOM_SCM_RW,
							QSEECOM_SCM_VAL),
				       args, resp);
		qcom_tzmem_free(sg_tz);
		return ret;
	}
}

/* ----- Listener & Incomplete Request Handling ----- */

static struct qseecom_listener *qseecom_find_listener(u32 listener_id)
{
	struct qseecom_listener *iter, *found = NULL;
	unsigned long flags;

	spin_lock_irqsave(&qseecom.listener_lock, flags);
	list_for_each_entry(iter, &qseecom.listener_list, list) {
		if (iter->id == listener_id) {
			found = iter;
			break;
		}
	}
	spin_unlock_irqrestore(&qseecom.listener_lock, flags);
	return found;
}

static void qseecom_clean_data_sglistinfo(struct qseecom_dev_handle *data)
{
	if (data->sglist_cnt) {
		memset(data->sglistinfo, 0, SGLISTINFO_TABLE_SIZE);
		data->sglist_cnt = 0;
	}
}

static void qseecom_clean_listener_sglistinfo(struct qseecom_listener *svc)
{
	if (svc->sglist_cnt) {
		memset(svc->sglistinfo, 0, SGLISTINFO_TABLE_SIZE);
		svc->sglist_cnt = 0;
	}
}

static int qseecom_process_incomplete_cmd(struct qseecom_dev_handle *data,
					  struct qseecom_scm_resp *resp)
{
	int ret = 0;
	int rc = 0;

	while (resp->result == QSEOS_RESULT_INCOMPLETE) {
		u32 lstnr = resp->data;
		struct qseecom_listener *svc;
		unsigned long flags;
		sigset_t new_sigset, old_sigset;
		u32 status;

		svc = qseecom_find_listener(lstnr);
		if (!svc) {
			/*
			 * Allow qseecomd a brief window to finish registering
			 * listeners at boot; release app_access_lock while waiting.
			 */
			mutex_unlock(&app_access_lock);
			wait_event_interruptible_timeout(
				qseecom.listener_reg_wq,
				qseecom_find_listener(lstnr) != NULL,
				msecs_to_jiffies(5000));
			mutex_lock(&app_access_lock);
			svc = qseecom_find_listener(lstnr);
		}

		if (!svc) {
			pr_err("Listener service 0x%x not registered\n", lstnr);
			qseecom_scm_listener_rsp(lstnr, QSEOS_RESULT_FAILURE,
						 NULL, resp);
			return -EINVAL;
		}

		qseecom_dmabuf_sync_for_cpu(&svc->dma_map);

		spin_lock_irqsave(&qseecom.listener_lock, flags);
		svc->in_use = true;
		svc->rcv_req_flag = 1;
		wake_up_interruptible(&svc->rcv_req_wq);
		spin_unlock_irqrestore(&qseecom.listener_lock, flags);

		sigfillset(&new_sigset);
		sigprocmask(SIG_SETMASK, &new_sigset, &old_sigset);
		do {
			if (!wait_event_freezable(qseecom.send_resp_wq,
						  qseecom.send_resp_flag != 0 ||
						  data->abort != 0))
				break;
		} while (1);
		sigprocmask(SIG_SETMASK, &old_sigset, NULL);

		if (data->abort) {
			rc = -ENODEV;
			status = QSEOS_RESULT_FAILURE;
		} else {
			status = QSEOS_RESULT_SUCCESS;
		}

		qseecom.send_resp_flag = 0;
		svc->send_resp_flag = 0;

		qseecom_dmabuf_sync_for_device(&svc->dma_map);

		if (lstnr == RPMB_SERVICE || lstnr == SSD_SERVICE)
			qseecom_clk_enable();

		ret = qseecom_scm_listener_rsp(lstnr, status, svc->sglistinfo,
					       resp);
		svc->in_use = false;
		qseecom_clean_listener_sglistinfo(svc);

		if (lstnr == RPMB_SERVICE || lstnr == SSD_SERVICE)
			qseecom_clk_disable();

		if (ret) {
			pr_err("listener_rsp scm failed: %d (lstnr=0x%x)\n",
			       ret, lstnr);
			return ret;
		}
		if (resp->result != QSEOS_RESULT_SUCCESS &&
		    resp->result != QSEOS_RESULT_INCOMPLETE) {
			pr_err("listener_rsp TZ result=0x%x (app=%u, lstnr=0x%x)\n",
			       resp->result, data->client.app_id, lstnr);
			ret = -EINVAL;
		}
	}

	return rc ? rc : ret;
}

/* ----- Listener Registration / Receive / Response ----- */

static int qseecom_register_listener(struct qseecom_dev_handle *data,
				     const struct qseecom_register_listener_req *req)
{
	struct qseecom_listener *svc;
	struct qseecom_scm_resp resp = { 0 };
	unsigned long flags;
	int ret;

	if (!access_ok(req->virt_sb_base, req->sb_size) || req->sb_size == 0)
		return -EFAULT;

	if (qseecom_find_listener(req->listener_id)) {
		pr_err("Listener 0x%x already registered\n", req->listener_id);
		data->released = true;
		return -EBUSY;
	}

	svc = kzalloc(sizeof(*svc), GFP_KERNEL);
	if (!svc)
		return -ENOMEM;

	ret = qseecom_dmabuf_map_fd(req->ifd_data_fd, true, &svc->dma_map);
	if (ret) {
		kfree(svc);
		return ret;
	}
	if (svc->dma_map.size < req->sb_size || svc->dma_map.nents != 1) {
		pr_err("reg_listener(0x%x): invalid non-contiguous or undersized dmabuf (nents=%u)\n",
		       req->listener_id, svc->dma_map.nents);
		qseecom_dmabuf_unmap(&svc->dma_map);
		kfree(svc);
		return -EINVAL;
	}

	svc->id = req->listener_id;
	svc->user_virt_sb_base = req->virt_sb_base;
	svc->sb_virt = svc->dma_map.virt;
	svc->sb_phys = svc->dma_map.phys;
	svc->sb_length = req->sb_size;
	init_waitqueue_head(&svc->rcv_req_wq);

	ret = qseecom_scm_reg_listener(svc->id, svc->sb_phys, svc->sb_length,
				       &resp);
	if (ret || resp.result != QSEOS_RESULT_SUCCESS) {
		pr_err("reg_listener(0x%x) failed: ret=%d result=0x%x\n",
		       svc->id, ret, resp.result);
		qseecom_dmabuf_unmap(&svc->dma_map);
		kfree(svc);
		return ret ? -EINVAL : -EPERM;
	}

	data->listener_id = svc->id;
	spin_lock_irqsave(&qseecom.listener_lock, flags);
	list_add_tail(&svc->list, &qseecom.listener_list);
	spin_unlock_irqrestore(&qseecom.listener_lock, flags);

	wake_up_all(&qseecom.listener_reg_wq);
	pr_info("Registered listener 0x%x (sb_len=0x%zx)\n",
		svc->id, svc->sb_length);
	return 0;
}

static int qseecom_unregister_listener(struct qseecom_dev_handle *data)
{
	struct qseecom_listener *iter, *svc = NULL;
	struct qseecom_scm_resp resp = { 0 };
	unsigned long flags;
	int ret;

	ret = qseecom_scm_dereg_listener(data->listener_id, &resp);
	if (ret || resp.result != QSEOS_RESULT_SUCCESS) {
		pr_err("dereg_listener(0x%x) failed: ret=%d result=0x%x\n",
		       data->listener_id, ret, resp.result);
		return ret ? ret : -EPERM;
	}

	data->abort = 1;
	spin_lock_irqsave(&qseecom.listener_lock, flags);
	list_for_each_entry(iter, &qseecom.listener_list, list) {
		if (iter->id == data->listener_id) {
			svc = iter;
			wake_up_all(&svc->rcv_req_wq);
			break;
		}
	}
	spin_unlock_irqrestore(&qseecom.listener_lock, flags);

	while (atomic_read(&data->ioctl_count) > 1) {
		if (wait_event_freezable(data->abort_wq,
					 atomic_read(&data->ioctl_count) <= 1)) {
			ret = -ERESTARTSYS;
			break;
		}
	}

	svc = NULL;
	spin_lock_irqsave(&qseecom.listener_lock, flags);
	list_for_each_entry(iter, &qseecom.listener_list, list) {
		if (iter->id == data->listener_id) {
			svc = iter;
			list_del(&svc->list);
			break;
		}
	}
	spin_unlock_irqrestore(&qseecom.listener_lock, flags);

	if (svc) {
		qseecom_dmabuf_unmap(&svc->dma_map);
		kfree(svc);
	}

	data->released = true;
	return ret;
}

static int qseecom_receive_req(struct qseecom_dev_handle *data)
{
	struct qseecom_listener *svc = qseecom_find_listener(data->listener_id);

	if (!svc)
		return -ENODATA;

	if (wait_event_freezable(svc->rcv_req_wq,
				 svc->rcv_req_flag != 0 || data->abort != 0))
		return -ERESTARTSYS;

	if (data->abort)
		return -ENODEV;

	svc->rcv_req_flag = 0;
	return 0;
}

static int qseecom_send_resp(struct qseecom_dev_handle *data)
{
	struct qseecom_listener *svc = qseecom_find_listener(data->listener_id);

	if (!svc)
		return -EINVAL;

	qseecom.send_resp_flag = 1;
	svc->send_resp_flag = 1;
	wake_up_interruptible(&qseecom.send_resp_wq);
	return 0;
}

/* ----- Client Shared Buffer & Modified-FD Scatter/Gather ----- */

static int qseecom_set_client_mem_param(struct qseecom_dev_handle *data,
					const struct qseecom_set_sb_mem_param_req *req)
{
	int ret;

	if (req->ifd_data_fd <= 0 || !req->virt_sb_base || req->sb_len == 0)
		return -EFAULT;
	if (!access_ok(req->virt_sb_base, req->sb_len))
		return -EFAULT;

	if (data->client.dma_map.dmabuf)
		qseecom_dmabuf_unmap(&data->client.dma_map);

	ret = qseecom_dmabuf_map_fd(req->ifd_data_fd, true, &data->client.dma_map);
	if (ret)
		return ret;

	if (data->client.dma_map.size < req->sb_len ||
	    data->client.dma_map.nents != 1) {
		pr_err("set_client_mem_param: non-contiguous or undersized dmabuf (nents=%u)\n",
		       data->client.dma_map.nents);
		qseecom_dmabuf_unmap(&data->client.dma_map);
		return -EINVAL;
	}

	data->client.sb_virt = data->client.dma_map.virt;
	data->client.sb_phys = data->client.dma_map.phys;
	data->client.sb_length = req->sb_len;
	data->client.user_virt_sb_base = (unsigned long)req->virt_sb_base;
	return 0;
}

static void qseecom_unmap_client_mem(struct qseecom_dev_handle *data)
{
	qseecom_dmabuf_unmap(&data->client.dma_map);
	memset(&data->client, 0, sizeof(data->client));
}

static phys_addr_t qseecom_uvirt_to_kphys(struct qseecom_dev_handle *data,
					  unsigned long uvirt)
{
	return data->client.sb_phys + (uvirt - data->client.user_virt_sb_base);
}

static void *qseecom_uvirt_to_kvirt(struct qseecom_dev_handle *data,
				    unsigned long uvirt)
{
	return data->client.sb_virt + (uvirt - data->client.user_virt_sb_base);
}

static int qseecom_validate_cmd_bufs(struct qseecom_dev_handle *data,
				     const struct qseecom_send_cmd_req *req)
{
	unsigned long req_u = (unsigned long)req->cmd_req_buf;
	unsigned long rsp_u = (unsigned long)req->resp_buf;
	unsigned long sb_base = data->client.user_virt_sb_base;
	size_t sb_len = data->client.sb_length;

	if (!data->client.dma_map.dmabuf || !data->client.sb_virt || !sb_len)
		return -EINVAL;
	if (!req->cmd_req_buf || (!req->resp_buf && req->resp_len != 0))
		return -EINVAL;
	if (req->cmd_req_len == 0 || req->cmd_req_len > sb_len ||
	    req->resp_len > sb_len)
		return -EINVAL;
	if (req->cmd_req_len > UINT_MAX - req->resp_len ||
	    req->cmd_req_len + req->resp_len > sb_len)
		return -ENOMEM;
	if (req_u < sb_base || req_u >= sb_base + sb_len ||
	    req_u + req->cmd_req_len > sb_base + sb_len)
		return -EINVAL;
	if (req->resp_buf &&
	    (rsp_u < sb_base || rsp_u >= sb_base + sb_len ||
	     rsp_u + req->resp_len > sb_base + sb_len))
		return -EINVAL;
	return 0;
}

static int qseecom_update_modfd_buf(struct qseecom_dev_handle *data,
				    u8 *kvirt_base, size_t buf_len,
				    u32 sg_base_offset,
				    const struct qseecom_ion_fd_info ifd[MAX_ION_FD],
				    bool is_64bit, bool cleanup,
				    struct sglist_info *sgl_out, u32 *sgl_cnt_out)
{
	int i;

	for (i = 0; i < MAX_ION_FD; i++) {
		struct qseecom_dmabuf_map map;
		u32 off = ifd[i].cmd_buf_offset;
		u8 *field;
		int ret;

		if (ifd[i].fd <= 0)
			continue;

		if (off >= buf_len)
			return -EINVAL;

		ret = qseecom_dmabuf_map_fd(ifd[i].fd, false, &map);
		if (ret)
			return ret;

		field = kvirt_base + off;
		if (map.nents == 1) {
			size_t need = is_64bit ? sizeof(u64) : sizeof(u32);

			if (buf_len < need || off > buf_len - need) {
				qseecom_dmabuf_unmap(&map);
				return -EINVAL;
			}
			if (is_64bit) {
				*(u64 *)field = cleanup ? 0 : (u64)map.phys;
			} else {
				if (!cleanup && (u64)map.phys + map.size > PHY_ADDR_4G) {
					qseecom_dmabuf_unmap(&map);
					return -EINVAL;
				}
				*(u32 *)field = cleanup ? 0 : (u32)map.phys;
			}
			if (!cleanup && sgl_out) {
				sgl_out[i].index_and_flags =
					SGLISTINFO_SET_INDEX_FLAG(1, is_64bit ? 1 : 0,
								  sg_base_offset + off);
				sgl_out[i].size_or_count = (u32)map.size;
				*sgl_cnt_out = i + 1;
			}
		} else {
			struct scatterlist *sg = map.sgt->sgl;
			size_t entry_sz = is_64bit ? SG_ENTRY_SZ_64BIT : SG_ENTRY_SZ;
			unsigned int j;

			if (map.nents > QSEECOM_MAX_SG_ENTRY ||
			    buf_len < entry_sz * map.nents ||
			    off > buf_len - entry_sz * map.nents) {
				qseecom_dmabuf_unmap(&map);
				return -EINVAL;
			}
			if (is_64bit) {
				struct qseecom_sg_entry_64bit *e =
					(struct qseecom_sg_entry_64bit *)field;
				for (j = 0; j < map.nents; j++, e++, sg = sg_next(sg)) {
					e->phys_addr = cleanup ? 0 : (u64)sg_dma_address(sg);
					e->len = cleanup ? 0 : sg->length;
				}
			} else {
				struct qseecom_sg_entry *e =
					(struct qseecom_sg_entry *)field;
				for (j = 0; j < map.nents; j++, e++, sg = sg_next(sg)) {
					e->phys_addr = cleanup ? 0 : (u32)sg_dma_address(sg);
					e->len = cleanup ? 0 : sg->length;
				}
			}
			if (!cleanup && sgl_out) {
				sgl_out[i].index_and_flags =
					SGLISTINFO_SET_INDEX_FLAG(0, is_64bit ? 1 : 0,
								  sg_base_offset + off);
				sgl_out[i].size_or_count = map.nents;
				*sgl_cnt_out = i + 1;
			}
		}

		qseecom_dmabuf_unmap(&map);
	}

	return 0;
}

static int qseecom_send_modfd_resp(struct qseecom_dev_handle *data,
				   const struct qseecom_send_modfd_listener_resp *resp,
				   bool is_64bit)
{
	struct qseecom_listener *svc = qseecom_find_listener(data->listener_id);
	unsigned long resp_u = (unsigned long)resp->resp_buf_ptr;
	unsigned long sb_u;
	u32 base_off;
	int ret;

	if (!svc || !resp->resp_buf_ptr || resp->resp_len == 0 ||
	    resp->resp_len > svc->sb_length)
		return -EINVAL;

	sb_u = (unsigned long)svc->user_virt_sb_base;
	if (resp_u < sb_u || resp_u >= sb_u + svc->sb_length ||
	    resp_u + resp->resp_len > sb_u + svc->sb_length)
		return -EINVAL;

	base_off = (u32)(resp_u - sb_u);
	ret = qseecom_update_modfd_buf(data, svc->sb_virt + base_off,
				       resp->resp_len, base_off,
				       resp->ifd_data, is_64bit, false,
				       svc->sglistinfo, &svc->sglist_cnt);
	if (ret)
		return ret;

	qseecom.send_resp_flag = 1;
	svc->send_resp_flag = 1;
	wake_up_interruptible(&qseecom.send_resp_wq);
	return 0;
}

/* ----- App Lookup / Load / Unload / Send Command ----- */

static int qseecom_check_app_exists(const char *app_name)
{
	struct qseecom_app_entry *iter;
	struct qseecom_scm_resp resp = { 0 };
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&qseecom.app_lock, flags);
	list_for_each_entry(iter, &qseecom.app_list, list) {
		if (!strncmp(iter->app_name, app_name, MAX_APP_NAME_SIZE)) {
			u32 id = iter->app_id;

			spin_unlock_irqrestore(&qseecom.app_lock, flags);
			return (int)id;
		}
	}
	spin_unlock_irqrestore(&qseecom.app_lock, flags);

	ret = qseecom_scm_app_lookup(app_name, &resp);
	if (!ret && resp.result == QSEOS_RESULT_FAILURE &&
	    !strcmp(app_name, "keymaste"))
		ret = qseecom_scm_app_lookup("keymaster", &resp);
	if (ret)
		return -EINVAL;
	if (resp.result == QSEOS_RESULT_FAILURE)
		return 0;
	if (resp.resp_type == QSEOS_LISTENER_ID_RESP_TYPE)
		return -EINVAL;
	if (resp.resp_type == QSEOS_APP_ID_RESP_TYPE)
		return (int)resp.data;
	return -ENODEV;
}

static int qseecom_load_commonlib_from_fw(struct qseecom_dev_handle *data,
					  const char *name)
{
	const struct firmware *fw_mdt = NULL;
	const struct firmware *fw_seg = NULL;
	char fw_name[MAX_APP_NAME_SIZE + 8];
	const struct elf32_hdr *ehdr;
	const struct elf32_phdr *phdr;
	size_t total_size = 0, offset = 0;
	u32 mdt_len = 0;
	int num_segs, i, ret;
	void *img_virt = NULL;
	dma_addr_t img_pa = 0;
	struct qseecom_scm_resp resp = { 0 };

	snprintf(fw_name, sizeof(fw_name), "%s.mdt", name);
	ret = request_firmware(&fw_mdt, fw_name, qseecom.dev);
	if (ret)
		return ret;

	if (fw_mdt->size < sizeof(*ehdr)) {
		release_firmware(fw_mdt);
		return -EINVAL;
	}
	ehdr = (const struct elf32_hdr *)fw_mdt->data;
	num_segs = ehdr->e_phnum;
	mdt_len = fw_mdt->size;
	total_size = mdt_len;

	for (i = 0; i < num_segs; i++) {
		snprintf(fw_name, sizeof(fw_name), "%s.b%02d", name, i);
		ret = request_firmware(&fw_seg, fw_name, qseecom.dev);
		if (ret) {
			release_firmware(fw_mdt);
			return ret;
		}
		total_size = ALIGN(total_size, 4) + fw_seg->size;
		release_firmware(fw_seg);
	}

	total_size = PAGE_ALIGN(total_size);
	img_virt = dma_alloc_coherent(qseecom.dev, total_size, &img_pa,
				      GFP_KERNEL);
	if (!img_virt) {
		release_firmware(fw_mdt);
		return -ENOMEM;
	}

	memcpy(img_virt, fw_mdt->data, mdt_len);
	offset = mdt_len;
	phdr = (const struct elf32_phdr *)(fw_mdt->data + sizeof(*ehdr));

	for (i = 0; i < num_segs; i++) {
		if (phdr[i].p_filesz) {
			snprintf(fw_name, sizeof(fw_name), "%s.b%02d", name, i);
			ret = request_firmware(&fw_seg, fw_name, qseecom.dev);
			if (ret)
				goto out_free;
			memcpy(img_virt + offset, fw_seg->data, fw_seg->size);
			offset += fw_seg->size;
			release_firmware(fw_seg);
		}
	}

	ret = qseecom_scm_load_serv_image(mdt_len, offset, img_pa, &resp);
	if (!ret && resp.result == QSEOS_RESULT_INCOMPLETE)
		ret = qseecom_process_incomplete_cmd(data, &resp);
	if (!ret && resp.result != QSEOS_RESULT_SUCCESS)
		ret = -EINVAL;

out_free:
	dma_free_coherent(qseecom.dev, total_size, img_virt, img_pa);
	release_firmware(fw_mdt);
	return ret;
}

static int qseecom_query_app_loaded(struct qseecom_dev_handle *data,
				    struct qseecom_qseos_app_load_query *query)
{
	struct qseecom_app_entry *iter, *found = NULL;
	unsigned long flags;
	u32 app_arch = ELFCLASS32;
	int ret;

	query->app_name[MAX_APP_NAME_SIZE - 1] = '\0';
	ret = qseecom_check_app_exists(query->app_name);
	if (ret < 0)
		return ret;
	if (ret == 0)
		return 0; /* App is NOT loaded yet */

	spin_lock_irqsave(&qseecom.app_lock, flags);
	list_for_each_entry(iter, &qseecom.app_list, list) {
		if (iter->app_id == (u32)ret) {
			found = iter;
			if (iter->app_arch)
				app_arch = iter->app_arch;
			iter->ref_cnt++;
			break;
		}
	}
	spin_unlock_irqrestore(&qseecom.app_lock, flags);

	data->client.app_id = (u32)ret;
	data->client.app_arch = app_arch;
	strscpy(data->client.app_name, query->app_name, MAX_APP_NAME_SIZE);

	query->app_id = ret;
	query->app_arch = app_arch;

	if (!found) {
		found = kzalloc(sizeof(*found), GFP_KERNEL);
		if (!found)
			return -ENOMEM;
		found->app_id = (u32)ret;
		found->ref_cnt = 1;
		found->app_arch = app_arch;
		strscpy(found->app_name, query->app_name, MAX_APP_NAME_SIZE);

		spin_lock_irqsave(&qseecom.app_lock, flags);
		list_add_tail(&found->list, &qseecom.app_list);
		spin_unlock_irqrestore(&qseecom.app_lock, flags);
	}

	/* Stock 3.10 returns -EEXIST when the app IS already loaded */
	return -EEXIST;
}

static int qseecom_load_app(struct qseecom_dev_handle *data,
			    struct qseecom_load_img_req *req)
{
	struct qseecom_app_entry *iter, *entry = NULL;
	struct qseecom_dmabuf_map img_map;
	struct qseecom_scm_resp resp = { 0 };
	unsigned long flags;
	u32 app_id = 0;
	int ret;

	req->img_name[MAX_APP_NAME_SIZE - 1] = '\0';
	if (!req->app_arch)
		req->app_arch = ELFCLASS32;

	if (!qseecom.commonlib_loaded && req->app_arch == ELFCLASS32) {
		ret = qseecom_load_commonlib_from_fw(data, "cmnlib");
		if (ret) {
			pr_warn("cmnlib load returned %d, continuing\n", ret);
		} else {
			qseecom.commonlib_loaded = true;
		}
	}

	qseecom_clk_enable();

	ret = qseecom_check_app_exists(req->img_name);
	if (ret < 0)
		goto out_clk;

	if (ret > 0) {
		app_id = (u32)ret;
		spin_lock_irqsave(&qseecom.app_lock, flags);
		list_for_each_entry(iter, &qseecom.app_list, list) {
			if (iter->app_id == app_id) {
				iter->ref_cnt++;
				entry = iter;
				break;
			}
		}
		spin_unlock_irqrestore(&qseecom.app_lock, flags);
		ret = 0;
	} else {
		ret = qseecom_dmabuf_map_fd(req->ifd_data_fd, false, &img_map);
		if (ret)
			goto out_clk;

		if (req->mdt_len > img_map.size || req->img_len > img_map.size ||
		    img_map.nents != 1) {
			pr_err("load_app(%s): non-contiguous or undersized dmabuf (nents=%u)\n",
			       req->img_name, img_map.nents);
			qseecom_dmabuf_unmap(&img_map);
			ret = -EINVAL;
			goto out_clk;
		}

		ret = qseecom_scm_app_start(req->mdt_len, req->img_len,
					    img_map.phys, &resp);
		if (!ret && resp.result == QSEOS_RESULT_INCOMPLETE)
			ret = qseecom_process_incomplete_cmd(data, &resp);

		qseecom_dmabuf_unmap(&img_map);

		if (ret || resp.result != QSEOS_RESULT_SUCCESS) {
			pr_err("load_app(%s) failed: ret=%d result=0x%x\n",
			       req->img_name, ret, resp.result);
			ret = ret ? ret : -EFAULT;
			goto out_clk;
		}

		app_id = resp.data;
		entry = kzalloc(sizeof(*entry), GFP_KERNEL);
		if (!entry) {
			ret = -ENOMEM;
			goto out_clk;
		}
		entry->app_id = app_id;
		entry->ref_cnt = 1;
		entry->app_arch = req->app_arch;
		strscpy(entry->app_name, req->img_name, MAX_APP_NAME_SIZE);

		spin_lock_irqsave(&qseecom.app_lock, flags);
		list_add_tail(&entry->list, &qseecom.app_list);
		spin_unlock_irqrestore(&qseecom.app_lock, flags);

		pr_info("Loaded TZ app '%s' (app_id=%u)\n", req->img_name, app_id);
	}

	data->client.app_id = app_id;
	data->client.app_arch = req->app_arch;
	strscpy(data->client.app_name, req->img_name, MAX_APP_NAME_SIZE);
	req->app_id = (int)app_id;

out_clk:
	qseecom_clk_disable();
	return ret;
}

static int qseecom_unload_app(struct qseecom_dev_handle *data, bool app_crash)
{
	struct qseecom_app_entry *iter, *ptr_app = NULL;
	struct qseecom_scm_resp resp = { 0 };
	unsigned long flags;
	bool unload = false;
	int ret = 0;

	if (!strncmp(data->client.app_name, "keymaste", strlen("keymaste")))
		goto unload_exit;

	if (data->client.app_id > 0) {
		spin_lock_irqsave(&qseecom.app_lock, flags);
		list_for_each_entry(iter, &qseecom.app_list, list) {
			if (iter->app_id == data->client.app_id) {
				ptr_app = iter;
				if (app_crash || ptr_app->ref_cnt <= 1)
					unload = true;
				break;
			}
		}
		spin_unlock_irqrestore(&qseecom.app_lock, flags);
	}

	if (unload && ptr_app) {
		qseecom_clk_enable();
		ret = qseecom_scm_app_shutdown(data->client.app_id, &resp);
		if (!ret && resp.result == QSEOS_RESULT_INCOMPLETE)
			ret = qseecom_process_incomplete_cmd(data, &resp);
		qseecom_clk_disable();

		if (!ret && resp.result == QSEOS_RESULT_SUCCESS)
			pr_info("Unloaded TZ app '%s' (app_id=%u)\n",
				data->client.app_name, data->client.app_id);
	}

	if (ptr_app) {
		spin_lock_irqsave(&qseecom.app_lock, flags);
		if (unload) {
			list_del(&ptr_app->list);
			kfree(ptr_app);
		} else if (ptr_app->ref_cnt > 1) {
			ptr_app->ref_cnt--;
		}
		spin_unlock_irqrestore(&qseecom.app_lock, flags);
	}

unload_exit:
	qseecom_unmap_client_mem(data);
	data->released = true;
	return ret;
}

static int qseecom_do_send_cmd(struct qseecom_dev_handle *data,
			       const struct qseecom_send_cmd_req *req)
{
	struct qseecom_scm_resp resp = { 0 };
	phys_addr_t req_pa, rsp_pa;
	int ret;

	ret = qseecom_validate_cmd_bufs(data, req);
	if (ret)
		return ret;

	req_pa = qseecom_uvirt_to_kphys(data, (unsigned long)req->cmd_req_buf);
	rsp_pa = qseecom_uvirt_to_kphys(data, (unsigned long)req->resp_buf);

	qseecom_dmabuf_sync_for_device(&data->client.dma_map);

	ret = qseecom_scm_client_send(data->client.app_id, req_pa,
				      req->cmd_req_len, rsp_pa, req->resp_len,
				      data->sglistinfo, &resp);
	if (!ret && resp.result == QSEOS_RESULT_INCOMPLETE) {
		ret = qseecom_process_incomplete_cmd(data, &resp);
	} else if (!ret && resp.result != QSEOS_RESULT_SUCCESS) {
		pr_err("send_cmd(app=%u) failed: result=0x%x\n",
		       data->client.app_id, resp.result);
		ret = -EINVAL;
	}

	qseecom_dmabuf_sync_for_cpu(&data->client.dma_map);
	return ret;
}

static int qseecom_do_send_modfd_cmd(struct qseecom_dev_handle *data,
				     const struct qseecom_send_modfd_cmd_req *req,
				     bool is_64bit)
{
	struct qseecom_send_cmd_req base_req = {
		.cmd_req_buf = req->cmd_req_buf,
		.cmd_req_len = req->cmd_req_len,
		.resp_buf = req->resp_buf,
		.resp_len = req->resp_len,
	};
	u8 *req_kvirt;
	int i, ret;

	ret = qseecom_validate_cmd_bufs(data, &base_req);
	if (ret)
		return ret;

	for (i = 0; i < MAX_ION_FD; i++) {
		if (req->ifd_data[i].cmd_buf_offset >= req->cmd_req_len)
			return -EINVAL;
	}

	req_kvirt = qseecom_uvirt_to_kvirt(data, (unsigned long)req->cmd_req_buf);
	ret = qseecom_update_modfd_buf(data, req_kvirt, req->cmd_req_len, 0,
				       req->ifd_data, is_64bit, false,
				       data->sglistinfo, &data->sglist_cnt);
	if (ret)
		return ret;

	ret = qseecom_do_send_cmd(data, &base_req);
	qseecom_update_modfd_buf(data, req_kvirt, req->cmd_req_len, 0,
				 req->ifd_data, is_64bit, true, NULL, NULL);
	return ret;
}

static int qseecom_send_service_cmd(struct qseecom_dev_handle *data,
				    const struct qseecom_send_svc_cmd_req *req)
{
	struct qseecom_send_cmd_req val_req = {
		.cmd_req_buf = req->cmd_req_buf,
		.cmd_req_len = req->cmd_req_len,
		.resp_buf = req->resp_buf,
		.resp_len = req->resp_len,
	};
	struct qseecom_scm_resp resp = { 0 };
	u64 args[10] = { 0 };
	u32 svc_cmd = 0, arginfo = 0;
	int ret;

	if (qseecom_validate_cmd_bufs(data, &val_req))
		return -EINVAL;

	if ((unsigned long)req->cmd_req_buf != data->client.user_virt_sb_base)
		return -EINVAL;

	switch (req->cmd_id) {
	case QSEOS_RPMB_PROVISION_KEY_COMMAND:
		if (data->client.sb_length < sizeof(u32))
			return -EINVAL;
		args[0] = *(u32 *)data->client.sb_virt;
		svc_cmd = 0x01;
		arginfo = QSEECOM_SCM_ARGS(1, QSEECOM_SCM_VAL);
		break;
	case QSEOS_RPMB_ERASE_COMMAND:
		svc_cmd = 0x02;
		arginfo = QSEECOM_SCM_ARGS(0);
		break;
	case QSEOS_RPMB_CHECK_PROV_STATUS_COMMAND:
		svc_cmd = 0x03;
		arginfo = QSEECOM_SCM_ARGS(0);
		break;
	default:
		pr_err("Unsupported service cmd_id 0x%x\n", req->cmd_id);
		return -EINVAL;
	}

	qseecom_clk_enable();
	ret = qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_RPMB, svc_cmd,
			       arginfo, args, &resp);
	if (ret) {
		qseecom_clk_disable();
		return ret;
	}

	switch (resp.result) {
	case QSEOS_RESULT_SUCCESS:
		if (req->cmd_id == QSEOS_RPMB_CHECK_PROV_STATUS_COMMAND) {
			if (put_user(resp.result, (u32 __user *)req->resp_buf))
				ret = -EFAULT;
		}
		break;
	case QSEOS_RESULT_INCOMPLETE:
		ret = qseecom_process_incomplete_cmd(data, &resp);
		if (req->cmd_id == QSEOS_RPMB_CHECK_PROV_STATUS_COMMAND) {
			pr_info("RPMB provision status: 0x%x\n", resp.result);
			if (put_user(resp.result, (u32 __user *)req->resp_buf))
				ret = -EINVAL;
			else
				ret = 0;
		}
		break;
	default:
		if (req->cmd_id == QSEOS_RPMB_CHECK_PROV_STATUS_COMMAND) {
			pr_info("RPMB provision status (direct): 0x%x\n",
				resp.result);
			if (put_user(resp.result, (u32 __user *)req->resp_buf))
				ret = -EINVAL;
			else
				ret = 0;
		} else {
			ret = -EINVAL;
		}
		break;
	}

	qseecom_clk_disable();
	return ret;
}

static int qseecom_load_external_elf(struct qseecom_dev_handle *data,
				     const struct qseecom_load_img_req *req)
{
	struct qseecom_dmabuf_map map;
	struct qseecom_scm_resp resp = { 0 };
	u64 args[10] = { 0 };
	int ret;

	ret = qseecom_dmabuf_map_fd(req->ifd_data_fd, false, &map);
	if (ret)
		return ret;
	if (req->mdt_len > map.size || req->img_len > map.size) {
		qseecom_dmabuf_unmap(&map);
		return -EINVAL;
	}

	qseecom_clk_enable();
	args[0] = req->mdt_len;
	args[1] = req->img_len;
	args[2] = map.phys;
	ret = qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_EXTERNAL, 0x01,
			       QSEECOM_SCM_ARGS(3, QSEECOM_SCM_VAL,
						QSEECOM_SCM_VAL, QSEECOM_SCM_VAL),
			       args, &resp);
	if (!ret && resp.result == QSEOS_RESULT_INCOMPLETE)
		ret = qseecom_process_incomplete_cmd(data, &resp);
	else if (!ret && resp.result != QSEOS_RESULT_SUCCESS)
		ret = -EFAULT;

	qseecom_clk_disable();
	qseecom_dmabuf_unmap(&map);
	return ret;
}

static int qseecom_unload_external_elf(struct qseecom_dev_handle *data)
{
	struct qseecom_scm_resp resp = { 0 };
	u64 args[10] = { 0 };
	int ret;

	data->type = QSEECOM_UNAVAILABLE_CLIENT_APP;
	ret = qseecom_scm_call(TZ_OWNER_QSEE_OS, TZ_SVC_EXTERNAL, 0x02,
			       QSEECOM_SCM_ARGS(0), args, &resp);
	if (!ret && resp.result == QSEOS_RESULT_INCOMPLETE)
		ret = qseecom_process_incomplete_cmd(data, &resp);
	else if (!ret && resp.result != QSEOS_RESULT_SUCCESS)
		ret = -EFAULT;
	return ret;
}

/* ----- File Operations (/dev/qseecom) ----- */

static int qseecom_open(struct inode *inode, struct file *file)
{
	struct qseecom_dev_handle *data;

	if (!qseecom.dev)
		return -ENODEV;

	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->type = QSEECOM_GENERIC;
	init_waitqueue_head(&data->abort_wq);
	atomic_set(&data->ioctl_count, 0);
	file->private_data = data;
	return 0;
}

static int qseecom_release(struct inode *inode, struct file *file)
{
	struct qseecom_dev_handle *data = file->private_data;
	int ret = 0;

	if (!data)
		return 0;

	if (!data->released) {
		switch (data->type) {
		case QSEECOM_LISTENER_SERVICE:
			mutex_lock(&app_access_lock);
			ret = qseecom_unregister_listener(data);
			mutex_unlock(&app_access_lock);
			break;
		case QSEECOM_CLIENT_APP:
			mutex_lock(&app_access_lock);
			ret = qseecom_unload_app(data, true);
			mutex_unlock(&app_access_lock);
			break;
		case QSEECOM_SECURE_SERVICE:
		case QSEECOM_GENERIC:
			qseecom_unmap_client_mem(data);
			break;
		default:
			break;
		}
	}

	if (data->perf_enabled) {
		qseecom_clk_disable();
		data->perf_enabled = false;
	}

	kfree(data);
	return ret;
}

static long qseecom_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qseecom_dev_handle *data = file->private_data;
	void __user *argp = (void __user *)arg;
	long ret = 0;

	if (!data || data->abort)
		return -ENODEV;

	switch (cmd) {
	case QSEECOM_IOCTL_REGISTER_LISTENER_REQ: {
		struct qseecom_register_listener_req req;

		if (data->type != QSEECOM_GENERIC)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		data->type = QSEECOM_LISTENER_SERVICE;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_register_listener(data, &req);
		atomic_dec(&data->ioctl_count);
		wake_up_all(&data->abort_wq);
		mutex_unlock(&app_access_lock);
		break;
	}
	case QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ:
		if (data->listener_id == 0 || data->type != QSEECOM_LISTENER_SERVICE)
			return -EINVAL;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_unregister_listener(data);
		atomic_dec(&data->ioctl_count);
		wake_up_all(&data->abort_wq);
		mutex_unlock(&app_access_lock);
		break;

	case QSEECOM_IOCTL_RECEIVE_REQ:
		if (data->listener_id == 0 || data->type != QSEECOM_LISTENER_SERVICE)
			return -EINVAL;
		atomic_inc(&data->ioctl_count);
		ret = qseecom_receive_req(data);
		atomic_dec(&data->ioctl_count);
		wake_up_all(&data->abort_wq);
		break;

	case QSEECOM_IOCTL_SEND_RESP_REQ:
		if (data->listener_id == 0 || data->type != QSEECOM_LISTENER_SERVICE)
			return -EINVAL;
		atomic_inc(&data->ioctl_count);
		ret = qseecom_send_resp(data);
		atomic_dec(&data->ioctl_count);
		wake_up_all(&data->abort_wq);
		break;

	case QSEECOM_IOCTL_SEND_MODFD_RESP:
	case QSEECOM_IOCTL_SEND_MODFD_RESP_64: {
		struct qseecom_send_modfd_listener_resp req;

		if (data->listener_id == 0 || data->type != QSEECOM_LISTENER_SERVICE)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		atomic_inc(&data->ioctl_count);
		ret = qseecom_send_modfd_resp(data, &req,
					      cmd == QSEECOM_IOCTL_SEND_MODFD_RESP_64);
		atomic_dec(&data->ioctl_count);
		wake_up_all(&data->abort_wq);
		qseecom_clean_data_sglistinfo(data);
		break;
	}
	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ: {
		struct qseecom_set_sb_mem_param_req req;

		if (data->type != QSEECOM_CLIENT_APP &&
		    data->type != QSEECOM_GENERIC &&
		    data->type != QSEECOM_SECURE_SERVICE)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_set_client_mem_param(data, &req);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);
		break;
	}
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ: {
		struct qseecom_qseos_app_load_query query;

		if (data->type != QSEECOM_GENERIC && data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&query, argp, sizeof(query)))
			return -EFAULT;

		data->type = QSEECOM_CLIENT_APP;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_query_app_loaded(data, &query);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);

		if (ret == -EEXIST) {
			if (copy_to_user(argp, &query, sizeof(query)))
				return -EFAULT;
		}
		break;
	}
	case QSEECOM_IOCTL_LOAD_APP_REQ: {
		struct qseecom_load_img_req req;

		if (data->type != QSEECOM_GENERIC && data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		data->type = QSEECOM_CLIENT_APP;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_load_app(data, &req);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);

		if (!ret && copy_to_user(argp, &req, sizeof(req)))
			return -EFAULT;
		break;
	}
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
		if (data->client.app_id == 0 || data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_unload_app(data, false);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);
		break;

	case QSEECOM_IOCTL_SEND_CMD_REQ: {
		struct qseecom_send_cmd_req req;

		if (data->client.app_id == 0 || data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		mutex_lock(&app_access_lock);
		qseecom_clk_enable();
		atomic_inc(&data->ioctl_count);
		ret = qseecom_do_send_cmd(data, &req);
		atomic_dec(&data->ioctl_count);
		qseecom_clk_disable();
		wake_up_all(&data->abort_wq);
		mutex_unlock(&app_access_lock);
		break;
	}
	case QSEECOM_IOCTL_SEND_MODFD_CMD_REQ:
	case QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ: {
		struct qseecom_send_modfd_cmd_req req;

		if (data->client.app_id == 0 || data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		mutex_lock(&app_access_lock);
		qseecom_clk_enable();
		atomic_inc(&data->ioctl_count);
		ret = qseecom_do_send_modfd_cmd(
			data, &req, cmd == QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ);
		atomic_dec(&data->ioctl_count);
		qseecom_clk_disable();
		wake_up_all(&data->abort_wq);
		qseecom_clean_data_sglistinfo(data);
		mutex_unlock(&app_access_lock);
		break;
	}
	case QSEECOM_IOCTL_SEND_CMD_SERVICE_REQ: {
		struct qseecom_send_svc_cmd_req req;

		if (data->type != QSEECOM_GENERIC &&
		    data->type != QSEECOM_SECURE_SERVICE)
			return -EINVAL;
		if (qseecom.qsee_version < QSEE_VERSION_03)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		data->type = QSEECOM_SECURE_SERVICE;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_send_service_cmd(data, &req);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);
		break;
	}
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ: {
		struct qseecom_qseos_version_req req = {
			.qseos_version = qseecom.qseos_version,
		};

		if (copy_to_user(argp, &req, sizeof(req)))
			return -EFAULT;
		break;
	}
	case QSEECOM_IOCTL_GET_QSEE_VERSION_REQ: {
		struct qseecom_qsee_version_req req = {
			.qsee_version = qseecom.qsee_version,
		};

		if (copy_to_user(argp, &req, sizeof(req)))
			return -EFAULT;
		break;
	}
	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
		if (!data->perf_enabled) {
			ret = qseecom_clk_enable();
			if (!ret)
				data->perf_enabled = true;
		}
		break;

	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
		if (data->perf_enabled) {
			qseecom_clk_disable();
			data->perf_enabled = false;
		}
		break;

	case QSEECOM_IOCTL_SET_BUS_SCALING_REQ: {
		int req_mode = 0;

		if (copy_from_user(&req_mode, argp, sizeof(req_mode)))
			return -EFAULT;
		if (req_mode > HIGH || req_mode < INACTIVE)
			return -EINVAL;
		if (req_mode != INACTIVE && !data->perf_enabled) {
			ret = qseecom_clk_enable();
			if (!ret)
				data->perf_enabled = true;
		} else if (req_mode == INACTIVE && data->perf_enabled) {
			qseecom_clk_disable();
			data->perf_enabled = false;
		}
		break;
	}
	case QSEECOM_IOCTL_LOAD_EXTERNAL_ELF_REQ: {
		struct qseecom_load_img_req req;

		if (data->type != QSEECOM_GENERIC)
			return -EINVAL;
		if (copy_from_user(&req, argp, sizeof(req)))
			return -EFAULT;

		data->type = QSEECOM_UNAVAILABLE_CLIENT_APP;
		data->released = true;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_load_external_elf(data, &req);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);
		break;
	}
	case QSEECOM_IOCTL_UNLOAD_EXTERNAL_ELF_REQ:
		if (data->type != QSEECOM_UNAVAILABLE_CLIENT_APP)
			return -EINVAL;
		data->released = true;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_unload_external_elf(data);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);
		break;

	default:
		pr_err("Unsupported ioctl 0x%x\n", cmd);
		return -EINVAL;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
struct compat_qseecom_register_listener_req {
	compat_ulong_t listener_id;
	compat_long_t ifd_data_fd;
	compat_uptr_t virt_sb_base;
	compat_ulong_t sb_size;
};

struct compat_qseecom_send_cmd_req {
	compat_uptr_t cmd_req_buf;
	compat_uint_t cmd_req_len;
	compat_uptr_t resp_buf;
	compat_uint_t resp_len;
};

struct compat_qseecom_ion_fd_info {
	compat_long_t fd;
	compat_ulong_t cmd_buf_offset;
};

struct compat_qseecom_send_modfd_cmd_req {
	compat_uptr_t cmd_req_buf;
	compat_uint_t cmd_req_len;
	compat_uptr_t resp_buf;
	compat_uint_t resp_len;
	struct compat_qseecom_ion_fd_info ifd_data[MAX_ION_FD];
};

struct compat_qseecom_load_img_req {
	compat_ulong_t mdt_len;
	compat_ulong_t img_len;
	compat_long_t ifd_data_fd;
	char img_name[MAX_APP_NAME_SIZE];
	compat_ulong_t app_arch;
	compat_int_t app_id;
};

struct compat_qseecom_set_sb_mem_param_req {
	compat_long_t ifd_data_fd;
	compat_uptr_t virt_sb_base;
	compat_ulong_t sb_len;
};

struct compat_qseecom_qseos_version_req {
	compat_uint_t qseos_version;
};

struct compat_qseecom_qsee_version_req {
	compat_uint_t qsee_version;
};

struct compat_qseecom_qseos_app_load_query {
	char app_name[MAX_APP_NAME_SIZE];
	compat_int_t app_id;
	compat_ulong_t app_arch;
};

struct compat_qseecom_send_svc_cmd_req {
	compat_ulong_t cmd_id;
	compat_uptr_t cmd_req_buf;
	compat_uint_t cmd_req_len;
	compat_uptr_t resp_buf;
	compat_uint_t resp_len;
};

struct compat_qseecom_send_modfd_listener_resp {
	compat_uptr_t resp_buf_ptr;
	compat_uint_t resp_len;
	struct compat_qseecom_ion_fd_info ifd_data[MAX_ION_FD];
};

#define COMPAT_QSEECOM_IOCTL_REGISTER_LISTENER_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 1, struct compat_qseecom_register_listener_req)
#define COMPAT_QSEECOM_IOCTL_SEND_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 3, struct compat_qseecom_send_cmd_req)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 4, struct compat_qseecom_send_modfd_cmd_req)
#define COMPAT_QSEECOM_IOCTL_LOAD_APP_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 7, struct compat_qseecom_load_img_req)
#define COMPAT_QSEECOM_IOCTL_SET_MEM_PARAM_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 8, struct compat_qseecom_set_sb_mem_param_req)
#define COMPAT_QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 10, struct compat_qseecom_qseos_version_req)
#define COMPAT_QSEECOM_IOCTL_LOAD_EXTERNAL_ELF_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 13, struct compat_qseecom_load_img_req)
#define COMPAT_QSEECOM_IOCTL_APP_LOADED_QUERY_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 15, struct compat_qseecom_qseos_app_load_query)
#define COMPAT_QSEECOM_IOCTL_SEND_CMD_SERVICE_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 16, struct compat_qseecom_send_svc_cmd_req)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP \
	_IOWR(QSEECOM_IOC_MAGIC, 21, struct compat_qseecom_send_modfd_listener_resp)
#define COMPAT_QSEECOM_IOCTL_SET_BUS_SCALING_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 23, compat_int_t)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 35, struct compat_qseecom_send_modfd_cmd_req)
#define COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP_64 \
	_IOWR(QSEECOM_IOC_MAGIC, 36, struct compat_qseecom_send_modfd_listener_resp)
#define COMPAT_QSEECOM_IOCTL_GET_QSEE_VERSION_REQ \
	_IOWR(QSEECOM_IOC_MAGIC, 37, struct compat_qseecom_qsee_version_req)

static long qseecom_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct qseecom_dev_handle *data = file->private_data;
	void __user *argp = compat_ptr(arg);
	long ret = 0;
	int i;

	if (!data || data->abort)
		return -ENODEV;

	switch (cmd) {
	case QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ:
	case QSEECOM_IOCTL_RECEIVE_REQ:
	case QSEECOM_IOCTL_SEND_RESP_REQ:
	case QSEECOM_IOCTL_UNLOAD_APP_REQ:
	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
	case QSEECOM_IOCTL_UNLOAD_EXTERNAL_ELF_REQ:
	case COMPAT_QSEECOM_IOCTL_SET_BUS_SCALING_REQ:
	case COMPAT_QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ:
	case COMPAT_QSEECOM_IOCTL_GET_QSEE_VERSION_REQ:
		return qseecom_ioctl(file, cmd, (unsigned long)argp);

	case COMPAT_QSEECOM_IOCTL_REGISTER_LISTENER_REQ: {
		struct compat_qseecom_register_listener_req d32;
		struct qseecom_register_listener_req d64;

		if (data->type != QSEECOM_GENERIC)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.listener_id = d32.listener_id;
		d64.ifd_data_fd = d32.ifd_data_fd;
		d64.virt_sb_base = compat_ptr(d32.virt_sb_base);
		d64.sb_size = d32.sb_size;

		data->type = QSEECOM_LISTENER_SERVICE;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_register_listener(data, &d64);
		atomic_dec(&data->ioctl_count);
		wake_up_all(&data->abort_wq);
		mutex_unlock(&app_access_lock);
		return ret;
	}
	case COMPAT_QSEECOM_IOCTL_SET_MEM_PARAM_REQ: {
		struct compat_qseecom_set_sb_mem_param_req d32;
		struct qseecom_set_sb_mem_param_req d64;

		if (data->type != QSEECOM_CLIENT_APP &&
		    data->type != QSEECOM_GENERIC &&
		    data->type != QSEECOM_SECURE_SERVICE)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.ifd_data_fd = d32.ifd_data_fd;
		d64.virt_sb_base = compat_ptr(d32.virt_sb_base);
		d64.sb_len = d32.sb_len;

		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_set_client_mem_param(data, &d64);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);
		return ret;
	}
	case COMPAT_QSEECOM_IOCTL_APP_LOADED_QUERY_REQ: {
		struct compat_qseecom_qseos_app_load_query d32;
		struct qseecom_qseos_app_load_query d64;

		if (data->type != QSEECOM_GENERIC && data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		memcpy(d64.app_name, d32.app_name, MAX_APP_NAME_SIZE);
		d64.app_id = d32.app_id;
		d64.app_arch = d32.app_arch;

		data->type = QSEECOM_CLIENT_APP;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_query_app_loaded(data, &d64);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);

		if (ret == -EEXIST) {
			d32.app_id = d64.app_id;
			d32.app_arch = d64.app_arch;
			if (copy_to_user(argp, &d32, sizeof(d32)))
				return -EFAULT;
		}
		return ret;
	}
	case COMPAT_QSEECOM_IOCTL_LOAD_APP_REQ: {
		struct compat_qseecom_load_img_req d32;
		struct qseecom_load_img_req d64;

		if (data->type != QSEECOM_GENERIC && data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.mdt_len = d32.mdt_len;
		d64.img_len = d32.img_len;
		d64.ifd_data_fd = d32.ifd_data_fd;
		memcpy(d64.img_name, d32.img_name, MAX_APP_NAME_SIZE);
		d64.app_arch = d32.app_arch;
		d64.app_id = d32.app_id;

		data->type = QSEECOM_CLIENT_APP;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_load_app(data, &d64);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);

		if (!ret) {
			d32.app_id = d64.app_id;
			if (copy_to_user(argp, &d32, sizeof(d32)))
				return -EFAULT;
		}
		return ret;
	}
	case COMPAT_QSEECOM_IOCTL_SEND_CMD_REQ: {
		struct compat_qseecom_send_cmd_req d32;
		struct qseecom_send_cmd_req d64;

		if (data->client.app_id == 0 || data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.cmd_req_buf = compat_ptr(d32.cmd_req_buf);
		d64.cmd_req_len = d32.cmd_req_len;
		d64.resp_buf = compat_ptr(d32.resp_buf);
		d64.resp_len = d32.resp_len;

		mutex_lock(&app_access_lock);
		qseecom_clk_enable();
		atomic_inc(&data->ioctl_count);
		ret = qseecom_do_send_cmd(data, &d64);
		atomic_dec(&data->ioctl_count);
		qseecom_clk_disable();
		wake_up_all(&data->abort_wq);
		mutex_unlock(&app_access_lock);
		return ret;
	}
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_REQ:
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ: {
		struct compat_qseecom_send_modfd_cmd_req d32;
		struct qseecom_send_modfd_cmd_req d64;

		if (data->client.app_id == 0 || data->type != QSEECOM_CLIENT_APP)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.cmd_req_buf = compat_ptr(d32.cmd_req_buf);
		d64.cmd_req_len = d32.cmd_req_len;
		d64.resp_buf = compat_ptr(d32.resp_buf);
		d64.resp_len = d32.resp_len;
		for (i = 0; i < MAX_ION_FD; i++) {
			d64.ifd_data[i].fd = d32.ifd_data[i].fd;
			d64.ifd_data[i].cmd_buf_offset = d32.ifd_data[i].cmd_buf_offset;
		}

		mutex_lock(&app_access_lock);
		qseecom_clk_enable();
		atomic_inc(&data->ioctl_count);
		ret = qseecom_do_send_modfd_cmd(
			data, &d64,
			cmd == COMPAT_QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ);
		atomic_dec(&data->ioctl_count);
		qseecom_clk_disable();
		wake_up_all(&data->abort_wq);
		qseecom_clean_data_sglistinfo(data);
		mutex_unlock(&app_access_lock);
		return ret;
	}
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP:
	case COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP_64: {
		struct compat_qseecom_send_modfd_listener_resp d32;
		struct qseecom_send_modfd_listener_resp d64;

		if (data->listener_id == 0 || data->type != QSEECOM_LISTENER_SERVICE)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.resp_buf_ptr = compat_ptr(d32.resp_buf_ptr);
		d64.resp_len = d32.resp_len;
		for (i = 0; i < MAX_ION_FD; i++) {
			d64.ifd_data[i].fd = d32.ifd_data[i].fd;
			d64.ifd_data[i].cmd_buf_offset = d32.ifd_data[i].cmd_buf_offset;
		}

		atomic_inc(&data->ioctl_count);
		ret = qseecom_send_modfd_resp(
			data, &d64,
			cmd == COMPAT_QSEECOM_IOCTL_SEND_MODFD_RESP_64);
		atomic_dec(&data->ioctl_count);
		wake_up_all(&data->abort_wq);
		qseecom_clean_data_sglistinfo(data);
		return ret;
	}
	case COMPAT_QSEECOM_IOCTL_SEND_CMD_SERVICE_REQ: {
		struct compat_qseecom_send_svc_cmd_req d32;
		struct qseecom_send_svc_cmd_req d64;

		if (data->type != QSEECOM_GENERIC &&
		    data->type != QSEECOM_SECURE_SERVICE)
			return -EINVAL;
		if (qseecom.qsee_version < QSEE_VERSION_03)
			return -EINVAL;
		if (copy_from_user(&d32, argp, sizeof(d32)))
			return -EFAULT;
		d64.cmd_id = d32.cmd_id;
		d64.cmd_req_buf = compat_ptr(d32.cmd_req_buf);
		d64.cmd_req_len = d32.cmd_req_len;
		d64.resp_buf = compat_ptr(d32.resp_buf);
		d64.resp_len = d32.resp_len;

		data->type = QSEECOM_SECURE_SERVICE;
		mutex_lock(&app_access_lock);
		atomic_inc(&data->ioctl_count);
		ret = qseecom_send_service_cmd(data, &d64);
		atomic_dec(&data->ioctl_count);
		mutex_unlock(&app_access_lock);
		return ret;
	}
	default:
		return -EINVAL;
	}
}
#endif

static const struct file_operations qseecom_fops = {
	.owner = THIS_MODULE,
	.open = qseecom_open,
	.release = qseecom_release,
	.unlocked_ioctl = qseecom_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = qseecom_compat_ioctl,
#endif
};

static struct miscdevice qseecom_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qseecom",
	.fops = &qseecom_fops,
	.mode = 0660,
};

/* ----- Platform Driver Probe ----- */

static int qseecom_msm8976_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 wl_ver = 0;
	int ret;

	if (!qcom_scm_is_available() || !qcom_scm_get_tzmem_pool())
		return -EPROBE_DEFER;

	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	INIT_LIST_HEAD(&qseecom.listener_list);
	spin_lock_init(&qseecom.listener_lock);
	INIT_LIST_HEAD(&qseecom.app_list);
	spin_lock_init(&qseecom.app_lock);
	init_waitqueue_head(&qseecom.send_resp_wq);
	init_waitqueue_head(&qseecom.listener_reg_wq);

	if (of_property_read_u32(dev->of_node, "qcom,ce-opp-freq",
				 &qseecom.ce_opp_freq_hz))
		qseecom.ce_opp_freq_hz = QSEE_CE_CLK_100MHZ;

	qseecom.core_clk_src = devm_clk_get_optional(dev, "core_clk_src");
	if (IS_ERR(qseecom.core_clk_src))
		return dev_err_probe(dev, PTR_ERR(qseecom.core_clk_src),
				     "failed to get core_clk_src\n");
	if (qseecom.core_clk_src)
		clk_set_rate(qseecom.core_clk_src, qseecom.ce_opp_freq_hz);

	qseecom.core_clk = devm_clk_get_optional(dev, "core_clk");
	if (IS_ERR(qseecom.core_clk))
		return dev_err_probe(dev, PTR_ERR(qseecom.core_clk),
				     "failed to get core_clk\n");

	qseecom.iface_clk = devm_clk_get_optional(dev, "iface_clk");
	if (IS_ERR(qseecom.iface_clk))
		return dev_err_probe(dev, PTR_ERR(qseecom.iface_clk),
				     "failed to get iface_clk\n");

	qseecom.bus_clk = devm_clk_get_optional(dev, "bus_clk");
	if (IS_ERR(qseecom.bus_clk))
		return dev_err_probe(dev, PTR_ERR(qseecom.bus_clk),
				     "failed to get bus_clk\n");

	ret = qseecom_scm_get_feat_version(FEATURE_ID_QSEE,
					   &qseecom.qsee_version);
	if (ret)
		return dev_err_probe(dev, ret, "failed to query QSEE version\n");

	qseecom.qseos_version = QSEOS_VERSION_14;
	qseecom.appsbl_qseecom_support =
		of_property_read_bool(dev->of_node, "qcom,appsbl-qseecom-support");
	qseecom.commonlib_loaded = qseecom.appsbl_qseecom_support;

	if (!qseecom_scm_get_feat_version(FEATURE_ID_WHITELIST, &wl_ver))
		qseecom.whitelist_support =
			wl_ver >= MAKE_WHITELIST_VERSION(1, 0, 0);

	if (qseecom.qsee_version >= QSEE_VERSION_02 &&
	    !qseecom.appsbl_qseecom_support) {
		struct resource *res;
		struct qseecom_scm_resp resp = { 0 };

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   "secapp-region");
		if (res) {
			ret = qseecom_scm_app_region_notify(
				res->start, resource_size(res), &resp);
			if (ret || resp.result != QSEOS_RESULT_SUCCESS)
				dev_warn(dev,
					 "secapp-region notify ret=%d res=0x%x\n",
					 ret, resp.result);
		}
	}

	/*
	 * Register a dedicated 32 KiB DMA-coherent QSEE log ring buffer with
	 * TrustZone (QSEOS_REGISTER_LOG_BUF_COMMAND = SCM_QSEEOS_FNID(1, 6)).
	 * Without this, TZ continues writing its ASCII logs (<3>securefp,
	 * <3>authhat, <3>keymaster) to the bootloader's old DRAM log buffer,
	 * which Linux reclaims as normal RAM and corrupts random page-cache
	 * pages (e.g. Launcher3 APK/ODEX). Never free once registered.
	 */
	if (!qseecom.log_buf_va) {
		struct qseecom_scm_resp log_resp = { 0 };

		qseecom.log_buf_va = dma_alloc_coherent(dev, QSEE_LOG_BUF_SIZE,
							&qseecom.log_buf_pa,
							GFP_KERNEL);
		if (qseecom.log_buf_va) {
			memset(qseecom.log_buf_va, 0, QSEE_LOG_BUF_SIZE);
			ret = qseecom_scm_register_log_buf(qseecom.log_buf_pa,
							   QSEE_LOG_BUF_SIZE,
							   &log_resp);
			dev_info(dev,
				 "QSEE log buffer pa=0x%llx size=0x%x ret=%d res=0x%x\n",
				 (unsigned long long)qseecom.log_buf_pa,
				 QSEE_LOG_BUF_SIZE, ret, log_resp.result);
		} else {
			dev_err(dev, "failed to allocate QSEE log buffer\n");
		}
	}

	WRITE_ONCE(msm_ion_default_dev, dev);
	qseecom.dev = dev;

	ret = misc_register(&msm_ion_miscdev);
	if (ret) {
		qseecom.dev = NULL;
		return dev_err_probe(dev, ret, "failed to register /dev/ion\n");
	}

	ret = misc_register(&qseecom_miscdev);
	if (ret) {
		misc_deregister(&msm_ion_miscdev);
		qseecom.dev = NULL;
		return dev_err_probe(dev, ret, "failed to register /dev/qseecom\n");
	}

	dev_info(dev,
		 "probed: qsee_version=0x%x whitelist=%d appsbl_cmnlib=%d\n",
		 qseecom.qsee_version, qseecom.whitelist_support,
		 qseecom.commonlib_loaded);
	return 0;
}

static void qseecom_msm8976_remove(struct platform_device *pdev)
{
	misc_deregister(&qseecom_miscdev);
	misc_deregister(&msm_ion_miscdev);
	WRITE_ONCE(msm_ion_default_dev, NULL);
	qseecom.dev = NULL;
}

static const struct of_device_id qseecom_msm8976_of_match[] = {
	{ .compatible = "qcom,qseecom-msm8976" },
	{}
};
MODULE_DEVICE_TABLE(of, qseecom_msm8976_of_match);

static struct platform_driver qseecom_msm8976_driver = {
	.probe = qseecom_msm8976_probe,
	.remove = qseecom_msm8976_remove,
	.driver = {
		.name = "qseecom-msm8976",
		.of_match_table = qseecom_msm8976_of_match,
	},
};
module_platform_driver(qseecom_msm8976_driver);

MODULE_DESCRIPTION("Qualcomm MSM8976 Legacy QSEECOM & ION Compatibility Driver");
MODULE_LICENSE("GPL");
