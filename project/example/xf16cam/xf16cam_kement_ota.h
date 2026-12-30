#ifndef XF16CAM_KEMENT_OTA_H
#define XF16CAM_KEMENT_OTA_H

#include <string.h>
#include "ota/ota.h"

#define XF16CAM_KEMENT_TAG "KEM4XZ01"
#define XF16CAM_TAG_SIZE (sizeof(XF16CAM_KEMENT_TAG) - 1)
#define XF16CAM_KEMENT_MAX_SIZE (1024 * 1024)
#define XF16CAM_A9_MAX_SIZE (372 * 1024)

static inline int xf16cam_kement_layout_ok(const image_ota_param_t *map, uint32_t size)
{
	return size == 4096 * 1024 && map && map->bl_size == 32768 &&
	       map->img_max_size == 1500 && map->ota_addr == 1536 * 1024 &&
	       map->ota_size == 4096 && map->img_xz_max_size == 1024;
}

static inline int xf16cam_package_ok(const char *prefix, uint32_t length, int kement)
{
	section_header_t header;
	uint32_t tag = kement ? XF16CAM_TAG_SIZE : 0;
	uint32_t limit = kement ? XF16CAM_KEMENT_MAX_SIZE : XF16CAM_A9_MAX_SIZE;
	uint32_t overhead = tag + IMAGE_HEADER_SIZE + sizeof(ota_verify_data_t);
	if (length <= overhead || length > limit + tag ||
	    (kement && memcmp(prefix, XF16CAM_KEMENT_TAG, tag)))
		return 0;
	memcpy(&header, prefix + tag, sizeof(header));
	return header.magic_number == IMAGE_MAGIC_NUMBER && header.id == IMAGE_APP_ID &&
	       header.attribute == 0x11 && header.next_addr == IMAGE_INVALID_ADDR &&
	       header.priv[0] == 0x1000ff && header.priv[1] == (kement ? 1536U : 640U) * 1024 &&
	       header.priv[2] == ((limit / 1024 << 16) | (kement ? 1532U : 636U)) &&
	       header.data_size == length - overhead && header.body_len == header.data_size;
}

#endif
