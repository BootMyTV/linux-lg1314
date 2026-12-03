// SPDX-License-Identifier: GPL-2.0
/*
 * vb2 memory for the DE firmware's capture rings: buffers the firmware owns
 * (no-map memory, no struct pages), exposed as they are. MMAP maps them
 * write-combined; dma-buf export hands out their physical address through
 * dma_map_resource(). The queue's drv_priv must start with a struct
 * lg1314_capbuf saying where each buffer's planes are.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>

#include <media/videobuf2-core.h>

#include "lg1314_drm.h"

MODULE_IMPORT_NS("DMA_BUF");

struct capbuf_plane {
	phys_addr_t		phys;
	size_t			size;
	refcount_t		refs;
};

/*
 * vb2 allocates a buffer's planes in order, recording each before the next: plane
 * 0 is the Y plane, plane 1 the chroma (smaller for 4:2:0, larger for 4:4:4).
 */
static void *capbuf_alloc(struct vb2_buffer *vb, struct device *dev, unsigned long size)
{
	struct lg1314_capbuf *cb = vb2_get_drv_priv(vb->vb2_queue);
	bool chroma = vb->planes[0].mem_priv;
	struct capbuf_plane *p;

	if (vb->index >= cb->nbufs)
		return ERR_PTR(-EINVAL);
	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return ERR_PTR(-ENOMEM);
	p->phys = chroma ? cb->c[vb->index] : cb->y[vb->index];
	p->size = size;
	refcount_set(&p->refs, 1);
	return p;
}

static void capbuf_put(void *buf_priv)
{
	struct capbuf_plane *p = buf_priv;

	if (refcount_dec_and_test(&p->refs))
		kfree(p);
}

static int capbuf_mmap(void *buf_priv, struct vm_area_struct *vma)
{
	struct capbuf_plane *p = buf_priv;

	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return vm_iomap_memory(vma, p->phys, p->size);
}

static unsigned int capbuf_num_users(void *buf_priv)
{
	return refcount_read(&((struct capbuf_plane *)buf_priv)->refs);
}

static void *capbuf_cookie(struct vb2_buffer *vb, void *buf_priv)
{
	return &((struct capbuf_plane *)buf_priv)->phys;
}

static struct sg_table *capbuf_dmabuf_map(struct dma_buf_attachment *at,
					  enum dma_data_direction dir)
{
	struct capbuf_plane *p = at->dmabuf->priv;
	struct sg_table *sgt;
	dma_addr_t addr;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	if (sg_alloc_table(sgt, 1, GFP_KERNEL)) {
		kfree(sgt);
		return ERR_PTR(-ENOMEM);
	}
	addr = dma_map_resource(at->dev, p->phys, p->size, dir, 0);
	if (dma_mapping_error(at->dev, addr)) {
		sg_free_table(sgt);
		kfree(sgt);
		return ERR_PTR(-EIO);
	}
	sg_dma_address(sgt->sgl) = addr;
	sg_dma_len(sgt->sgl) = p->size;
	return sgt;
}

static void capbuf_dmabuf_unmap(struct dma_buf_attachment *at, struct sg_table *sgt,
				enum dma_data_direction dir)
{
	struct capbuf_plane *p = at->dmabuf->priv;

	dma_unmap_resource(at->dev, sg_dma_address(sgt->sgl), p->size, dir, 0);
	sg_free_table(sgt);
	kfree(sgt);
}

static void capbuf_dmabuf_release(struct dma_buf *dbuf)
{
	capbuf_put(dbuf->priv);
}

static int capbuf_dmabuf_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	return capbuf_mmap(dbuf->priv, vma);
}

static const struct dma_buf_ops capbuf_dmabuf_ops = {
	.map_dma_buf	= capbuf_dmabuf_map,
	.unmap_dma_buf	= capbuf_dmabuf_unmap,
	.release	= capbuf_dmabuf_release,
	.mmap		= capbuf_dmabuf_mmap,
};

static struct dma_buf *capbuf_get_dmabuf(struct vb2_buffer *vb, void *buf_priv,
					 unsigned long flags)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct capbuf_plane *p = buf_priv;
	struct dma_buf *dbuf;

	info.ops = &capbuf_dmabuf_ops;
	info.size = p->size;
	info.flags = flags;
	info.priv = p;
	refcount_inc(&p->refs);
	dbuf = dma_buf_export(&info);
	if (IS_ERR(dbuf))
		capbuf_put(p);
	return dbuf;
}

const struct vb2_mem_ops lg1314_capbuf_mem_ops = {
	.alloc		= capbuf_alloc,
	.put		= capbuf_put,
	.get_dmabuf	= capbuf_get_dmabuf,
	.mmap		= capbuf_mmap,
	.num_users	= capbuf_num_users,
	.cookie		= capbuf_cookie,
};
