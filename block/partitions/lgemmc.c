// SPDX-License-Identifier: GPL-2.0
/*
 * LG eMMC partition map ("partinfo"), as used by LG webOS TVs.
 *
 * Partition numbering and the size of the "apps" partition follow LG's own
 * parser (the lgemmc parser in LG's GPL kernel sources), so the
 * partitions have the same numbers as under the stock kernel.
 *
 * The map is a table at byte 1 MiB of the device. Partitions with redundant
 * copies (A/B) appear once per copy, under the same name; the copy in use has
 * its "used" flag set. Each partition is labelled (PARTNAME, PARTLABEL=) with
 * its name if it has a single copy or is the copy in use, "<name>_inactive"
 * for the other copy, and "<name>_<partno>" where neither applies.
 *
 * All partitions are read-only except those named by the lgemmc.rw= kernel
 * parameter: a comma-separated list of labels, or "*" for all of them. The
 * default is "apps", the partition that holds user data.
 */

#include <linux/build_bug.h>
#include <linux/init.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include "check.h"

#define LGEMMC_MAP_OFFSET	0x100000ULL	/* bytes */
#define LGEMMC_MAGIC		0x20120716
#define LGEMMC_MAX_PARTS	64
#define LGEMMC_NAME_LEN		32

struct lgemmc_device_info {
	char	name[LGEMMC_NAME_LEN];
	__le64	size;
	__le64	phys;
	__le32	virt;
	__le32	cached;
	__le32	bankwidth;
	__le32	used;
};

struct lgemmc_part_info {
	char	name[LGEMMC_NAME_LEN];
	__le64	offset;			/* bytes */
	__le64	size;			/* bytes */
	char	filename[LGEMMC_NAME_LEN];
	__le32	filesize;
	__le32	sw_ver;
	u8	used;
	u8	valid;
	u8	pad[2];
	__le32	mask_flags;
};

struct lgemmc_map {
	__le32	magic;
	__le32	cur_epk_ver;
	__le32	old_epk_ver;
	u8	npartition;
	u8	pad[3];
	struct lgemmc_device_info dev;
	struct lgemmc_part_info part[LGEMMC_MAX_PARTS];
};

static_assert(sizeof(struct lgemmc_device_info) == 64);
static_assert(sizeof(struct lgemmc_part_info) == 96);
static_assert(offsetof(struct lgemmc_map, part) == 0x50);

#define LGEMMC_MAP_SECTORS	DIV_ROUND_UP(sizeof(struct lgemmc_map), SECTOR_SIZE)

static char *lgemmc_rw = "apps";

static int __init lgemmc_rw_setup(char *s)
{
	lgemmc_rw = s;
	return 1;
}
__setup("lgemmc.rw=", lgemmc_rw_setup);

/* Whether @label is in the lgemmc.rw= list. */
static bool lgemmc_writable(const char *label)
{
	const char *p = lgemmc_rw;
	size_t len = strlen(label);

	while (*p) {
		size_t tok = strcspn(p, ",");

		if ((tok == 1 && *p == '*') ||
		    (tok == len && !strncmp(p, label, len)))
			return true;
		p += tok;
		if (*p == ',')
			p++;
	}
	return false;
}

static void lgemmc_name(const struct lgemmc_part_info *pi, char *buf)
{
	memcpy(buf, pi->name, LGEMMC_NAME_LEN);
	buf[LGEMMC_NAME_LEN] = '\0';
}

/*
 * Label for exposed entry @i of @n: the plain name if it's the only entry of
 * that name, or the only one of its copies in use; "<name>_inactive" if it's
 * the only copy not in use beside exactly one in use; else "<name>_<partno>".
 */
static void lgemmc_label(const struct lgemmc_map *map, int i, int n,
			 char *label, size_t size)
{
	const struct lgemmc_part_info *pi = &map->part[i];
	char name[LGEMMC_NAME_LEN + 1];
	int copies = 0, used = 0, j;

	lgemmc_name(pi, name);
	for (j = 0; j < n; j++) {
		if (strncmp(map->part[j].name, pi->name, LGEMMC_NAME_LEN))
			continue;
		copies++;
		if (map->part[j].used)
			used++;
	}

	if (copies == 1 || (pi->used && used == 1))
		strscpy(label, name, size);
	else if (!pi->used && used == 1 && copies == 2)
		snprintf(label, size, "%s_inactive", name);
	else
		snprintf(label, size, "%s_%d", name, i + 1);
}

/* Read the map at LGEMMC_MAP_OFFSET into @map. */
static int lgemmc_read_map(struct parsed_partitions *state,
			   struct lgemmc_map *map)
{
	sector_t first = LGEMMC_MAP_OFFSET >> SECTOR_SHIFT;
	u8 *buf = (u8 *)map;
	size_t i;

	for (i = 0; i < LGEMMC_MAP_SECTORS; i++) {
		size_t len = min_t(size_t, SECTOR_SIZE,
				   sizeof(*map) - i * SECTOR_SIZE);
		Sector sect;
		void *data;

		data = read_part_sector(state, first + i, &sect);
		if (!data)
			return -EIO;
		memcpy(buf + i * SECTOR_SIZE, data, len);
		put_dev_sector(sect);
	}
	return 0;
}

int lgemmc_partition(struct parsed_partitions *state)
{
	u64 disk_bytes = (u64)get_capacity(state->disk) << SECTOR_SHIFT;
	struct lgemmc_map *map;
	char tmp[sizeof(state->parts[0].info.volname) + 4];
	int n, i, ret;

	if (get_capacity(state->disk) <
	    (LGEMMC_MAP_OFFSET >> SECTOR_SHIFT) + LGEMMC_MAP_SECTORS)
		return 0;

	map = kmalloc(sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;

	ret = lgemmc_read_map(state, map);
	if (ret)
		goto out;

	ret = 0;
	if (get_unaligned_le32(&map->magic) != LGEMMC_MAGIC)
		goto out;
	if (!map->npartition || map->npartition > LGEMMC_MAX_PARTS) {
		pr_warn("%s: lgemmc: bad partition count %u\n",
			state->disk->disk_name, map->npartition);
		goto out;
	}

	/* As LG's parser: the last entry isn't exposed. */
	n = map->npartition - 1;

	for (i = 0; i < n; i++) {
		struct lgemmc_part_info *pi = &map->part[i];
		struct partition_meta_info *info = &state->parts[i + 1].info;
		u64 offset = get_unaligned_le64(&pi->offset);
		u64 size = get_unaligned_le64(&pi->size);

		if (i + 1 >= state->limit)
			break;

		/*
		 * As LG's parser: on a device larger than 4 GiB (or smaller
		 * than 3696 MiB), "apps" extends to the end of the device.
		 */
		if ((disk_bytes > SZ_4G || disk_bytes < 0xe7000000ULL) &&
		    !strncmp(pi->name, "apps", 4) && offset < disk_bytes)
			size = disk_bytes - offset;

		put_partition(state, i + 1, offset >> SECTOR_SHIFT,
			      size >> SECTOR_SHIFT);

		lgemmc_label(map, i, n, info->volname, sizeof(info->volname));
		state->parts[i + 1].has_info = true;
		if (!lgemmc_writable(info->volname))
			state->parts[i + 1].flags |= ADDPART_FLAG_READONLY;

		snprintf(tmp, sizeof(tmp), "(%s)", info->volname);
		strlcat(state->pp_buf, tmp, PAGE_SIZE);
	}
	strlcat(state->pp_buf, "\n", PAGE_SIZE);
	ret = 1;
out:
	kfree(map);
	return ret;
}
