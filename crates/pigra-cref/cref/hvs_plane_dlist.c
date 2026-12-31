// SPDX-License-Identifier: GPL-2.0-only
enum drm_color_encoding {
	DRM_COLOR_YCBCR_BT601,
	DRM_COLOR_YCBCR_BT709,
	DRM_COLOR_YCBCR_BT2020,
	DRM_COLOR_ENCODING_MAX,
};
enum drm_color_range {
	DRM_COLOR_YCBCR_LIMITED_RANGE,
	DRM_COLOR_YCBCR_FULL_RANGE,
	DRM_COLOR_RANGE_MAX,
};
/* SPDX-License-Identifier: GPL-2.0
 *
 * C reference for the VC6 plane dlist builder: `vc6_plane_mode_set` and every
 * local function it calls, from Linux 7.4 drivers/gpu/drm/vc4/vc4_plane.c. The
 * tests compare the words it builds for a plane state with the words
 * `pigra_hvs::dlist::compute_plane_dlist` builds for the same state.
 *
 * The comparison starts after clipping. `vc4_plane_setup_clipping_and_scaling`
 * (:572-689) first calls `drm_atomic_helper_check_plane_state`, a DRM core
 * helper that clips the rectangles; the Rust driver calls it too. Both sides
 * get the clipped state here. The one value upstream reads from before the clip
 * is the requested width `drm_plane_state.crtc_w`, which bounds the LBM
 * (:900-905); the caller passes it as `unclipped_crtc_w`. What follows the
 * clipping (:607-688), the choice of the scaling mode and its refusals, is
 * included.
 *
 * Copied from vc4_plane.c:
 *   vc4_get_scaling_mode (:328-340),
 *   vc4_plane_setup_clipping_and_scaling after the clip (:607-688),
 *   vc4_src_span (:792-795), __vc4_lbm_size (:797-844),
 *   vc4_lbm_channel_size (:884-924), __vc6_lbm_size (:926-935),
 *   vc4_plane_calc_load (:1028-1081), vc4_plane_set_vdownsample (:1415-1448),
 *   vc6_plane_mode_set (:2014-2437), vc4_format_mod_supported (:2755-2831),
 *   and the small helpers and tables they use.
 *
 * Apart from the stubs and the entry points this is unchanged kernel code. The
 * register field macros come from vc4_regs.h by a script, not by hand.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint32_t __u32;
typedef uint64_t __u64;
typedef uint64_t dma_addr_t;

/* Kernel helpers, with the same results. */
#define GENMASK(h, l) (((~0UL) - (1UL << (l)) + 1) & (~0UL >> (64 - 1 - (h))))
#define FIELD_PREP(mask, val) (((u32)(val) << (__builtin_ctzll(mask))) & (mask))
#define FIELD_GET(mask, val) (((val) & (mask)) >> (__builtin_ctzll(mask)))
#define FIELD_MAX(mask) ((typeof(mask))((mask) >> __builtin_ctzll(mask)))
#define FIELD_FIT(mask, val) (!((((u32)(val)) << __builtin_ctzll(mask)) & ~(mask)))
extern int cref_warn_count;
#define WARN_ON(c) ({ int __c = !!(c); if (__c) cref_warn_count++; __c; })
#define WARN_ON_ONCE(c) WARN_ON(c)
#define BIT(n) (1UL << (n))
#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((typeof(x))(a) - 1))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))
#define round_up(x, y) ((((x) + ((y) - 1)) / (y)) * (y))
/* kernel.h roundup(): like round_up(), for any `y`. __vc4_lbm_size uses it
 * (vc4_plane.c:838). */
#define roundup(x, y) round_up(x, y)
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define clamp_t(t, v, lo, hi) min_t(t, max_t(t, v, lo), hi)
#define drm_dbg_driver(...) do { } while (0)
#define DRM_DEBUG_KMS(...) do { } while (0)
#define drm_err(...) do { } while (0)
#define EINVAL 22
#define INT_MAX 2147483647
#define DRM_FORMAT_MAX_PLANES 4

/* DRM constants, copied by a script. */
#define fourcc_code(a, b, c, d) ((__u32)(a) | ((__u32)(b) << 8) | \
				 ((__u32)(c) << 16) | ((__u32)(d) << 24))
#define DRM_FORMAT_MOD_VENDOR_NONE 0
#define DRM_FORMAT_MOD_VENDOR_BROADCOM 0x07
#define fourcc_mod_code(vendor, val) \
	((((__u64)DRM_FORMAT_MOD_VENDOR_##vendor) << 56) | ((val) & 0x00ffffffffffffffULL))
#define __fourcc_mod_broadcom_param_shift 8
#define __fourcc_mod_broadcom_param_bits 48
#define fourcc_mod_broadcom_code(val, params) \
	fourcc_mod_code(BROADCOM, ((((__u64)params) << __fourcc_mod_broadcom_param_shift) | val))
#define fourcc_mod_broadcom_param(m) \
	((int)(((m) >> __fourcc_mod_broadcom_param_shift) & \
	       ((1ULL << __fourcc_mod_broadcom_param_bits) - 1)))
#define fourcc_mod_broadcom_mod(m) \
	((m) & ~(((1ULL << __fourcc_mod_broadcom_param_bits) - 1) << \
		 __fourcc_mod_broadcom_param_shift))
#define DRM_FORMAT_MOD_LINEAR fourcc_mod_code(NONE, 0)
#define DRM_FORMAT_MOD_BROADCOM_SAND64 fourcc_mod_broadcom_code(3, 0)
#define DRM_FORMAT_MOD_BROADCOM_SAND128 fourcc_mod_broadcom_code(4, 0)
#define DRM_FORMAT_MOD_BROADCOM_SAND256 fourcc_mod_broadcom_code(5, 0)
#define DRM_FORMAT_P030 fourcc_code('P', '0', '3', '0')
#define DRM_FORMAT_YUV444 fourcc_code('Y', 'U', '2', '4')
#define DRM_FORMAT_YVU444 fourcc_code('Y', 'V', '2', '4')
#define DRM_MODE_BLEND_PREMULTI 0
#define DRM_MODE_BLEND_COVERAGE 1
#define DRM_MODE_BLEND_PIXEL_NONE 2
#define DRM_BLEND_ALPHA_OPAQUE 0xffff
#define DRM_MODE_ROTATE_0 (1 << 0)
#define DRM_MODE_REFLECT_X (1 << 4)
#define DRM_MODE_REFLECT_Y (1 << 5)
/* uapi/drm/drm_mode.h:170-172, :179-183, :204-206, for drm_rotation_simplify. */
#define DRM_MODE_ROTATE_90 (1 << 1)
#define DRM_MODE_ROTATE_180 (1 << 2)
#define DRM_MODE_ROTATE_270 (1 << 3)
#define DRM_MODE_ROTATE_MASK (DRM_MODE_ROTATE_0 | DRM_MODE_ROTATE_90 | \
			      DRM_MODE_ROTATE_180 | DRM_MODE_ROTATE_270)
#define DRM_MODE_REFLECT_MASK (DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y)
#define DRM_SCALING_FILTER_DEFAULT 0
#define DRM_SCALING_FILTER_NEAREST_NEIGHBOR 1
/* drm_mode.h:61-62: the two flags drm_mode_vrefresh reads. */
#define DRM_MODE_FLAG_INTERLACE (1 << 4)
#define DRM_MODE_FLAG_DBLSCAN (1 << 5)

#define SCALER6D_CTL2_CSC_ENABLE		BIT(19)
#define SCALER6D_CTL2_BRCM_CFC_CONTROL_MASK	VC4_MASK(22, 20)
#define SCALER6C_CTL2_CSC_ENABLE		BIT(25)
#define SCALER6C_CTL2_BRCM_CFC_CONTROL_MASK	VC4_MASK(18, 16)
#define upper_32_bits(n) ((u32)(((n) >> 16) >> 16))
#define lower_32_bits(n) ((u32)((n) & 0xffffffff))

/* drm_fb_dma_get_gem_obj (drm_gem_dma_helper.h): the GEM object behind memory
 * plane `n`. The entry point fills in the addresses. */
struct drm_gem_dma_object { u64 dma_addr; };
struct drm_framebuffer;
extern struct drm_gem_dma_object cref_gem_objs[DRM_FORMAT_MAX_PLANES];
static inline struct drm_gem_dma_object *
drm_fb_dma_get_gem_obj(struct drm_framebuffer *fb, unsigned int n)
{
	(void)fb;
	return &cref_gem_objs[n < DRM_FORMAT_MAX_PLANES ? n : 0];
}
struct drm_gem_dma_object cref_gem_objs[DRM_FORMAT_MAX_PLANES];

/* Stub state, with the fields of vc4_drv.h and drm_plane.h. */
struct drm_format_info {
	u32 format;
	u8 num_planes;
	u8 cpp[DRM_FORMAT_MAX_PLANES];
	u8 hsub, vsub;
	bool is_yuv;
	bool has_alpha;
};
struct drm_framebuffer {
	const struct drm_format_info *format;
	u64 modifier;
	u32 pitches[DRM_FORMAT_MAX_PLANES];
	u32 offsets[DRM_FORMAT_MAX_PLANES];
	u32 width, height;
};
struct drm_rect { int x1, y1, x2, y2; };
struct drm_plane;
struct drm_crtc;
struct drm_plane_state {
	struct drm_framebuffer *fb;
	struct drm_rect src, dst;
	/* drm_plane.h:121, :107: the request before the clip, next to the
	 * clipped `src` and `dst`. vc4_lbm_channel_size (vc4_plane.c:900-905)
	 * reads `crtc_w` here, not `vc4_state->crtc_w`. Nothing reads
	 * `src_w`. */
	u32 src_w;
	u32 crtc_w;
	u16 alpha;
	u16 pixel_blend_mode;
	enum drm_color_encoding color_encoding;
	enum drm_color_range color_range;
	unsigned int rotation;
	int scaling_filter;
	u32 chroma_siting_h, chroma_siting_v;
	struct drm_plane *plane;
	struct drm_crtc *crtc;
	struct drm_atomic_state *state;
	u8 normalized_zpos;
};
enum drm_color_encoding;
enum drm_color_range;
enum vc4_scaling_mode { VC4_SCALING_NONE, VC4_SCALING_TPZ, VC4_SCALING_PPF };
struct vc4_plane_state {
	struct drm_plane_state base;
	u32 *dlist;
	u32 dlist_size;
	u32 dlist_count;
	u32 pos0_offset;
	u32 pos2_offset;
	u32 ptr0_offset[DRM_FORMAT_MAX_PLANES];
	/* Offset of the first pixel scanned out from the start of the fb */
	u32 ptr0_src_offset;
	u32 lbm_offset;
	u32 *hw_dlist;
	int crtc_x, crtc_y, crtc_w, crtc_h;
	u32 src_x, src_y;
	u32 src_w[2], src_h[2];
	enum vc4_scaling_mode x_scaling[2], y_scaling[2];
	bool is_unity;
	bool is_yuv;
	bool is_yuv444_unity;
	unsigned int vdownsample;
	unsigned int lbm_handle;
	unsigned int upm_handle[DRM_FORMAT_MAX_PLANES];
	unsigned int upm_buffer_lines;
	bool needs_bg_fill;
	bool dlist_initialized;
	u64 hvs_load;
	u64 membus_load;
};
int cref_warn_count;

/* The other stubs: the allocator, the device, the container casts. */
#include <stdlib.h>
#define GFP_KERNEL 0
#define kmalloc_array(n, sz, fl) malloc((n) * (sz))
#define kfree(p) free(p)
struct drm_device { void *dev; };
struct drm_atomic_state { struct drm_device *dev; };
struct drm_plane { struct drm_device *dev; struct { int id; } base; const char *name; };
/* drm_modes.h: the timing fields drm_mode_vrefresh reads, and the two of the
 * active area for the covers_screen test of vc6_plane_mode_set. */
struct drm_display_mode { int clock, hdisplay, htotal, vdisplay, vtotal, vscan; unsigned int flags; };
struct drm_crtc { struct drm_device *dev; struct drm_display_mode mode; };
/* drm_crtc.h: the one field vc4_plane_calc_load reads. */
struct drm_crtc_state { struct drm_display_mode adjusted_mode; };
#define SCALER_PPF_KERNEL_OFFSET_MASK		VC4_MASK(13, 0)
#define SCALER_PPF_KERNEL_OFFSET_SHIFT		0
#define SCALER6_PTR0_UPPER_ADDR_MASK		VC4_MASK(7, 0)
/* vc4_regs.h:1481-1487: the UPM fields vc6_plane_allocate_upm ORs into the PTR0
 * word that vc6_plane_mode_set wrote. */
#define SCALER6_PTR0_UPM_BASE_MASK		VC4_MASK(28, 16)
#define SCALER6_PTR0_UPM_HANDLE_MASK		VC4_MASK(14, 10)
#define SCALER6_PTR0_UPM_BUFF_SIZE_MASK		VC4_MASK(9, 8)
#define SCALER6_PTR0_UPM_BUFF_SIZE_2_LINES	0
/* vc4_drv.h:417 */
#define HVS_UBM_WORD_SIZE 256

/* drm_mm_node: only `.start` is read, for the pointer to the filter kernel
 * (vc4_plane.c:2391). vc4_hvs: vc6_plane_mode_set reaches only the two filter
 * allocations; the entry point sets their offsets. */
struct drm_mm_node { u64 start; u64 size; };
/* What vc4_plane_calc_load (vc4_plane.c:1028-1081) needs outside the plane
 * state. drm_atomic_get_new_crtc_state (drm_atomic.h) looks the state up in the
 * commit; there is one CRTC state here. */
/* _Thread_local: cargo runs tests in parallel threads, and a plain static would
 * be shared between them. */
static _Thread_local struct drm_crtc_state cref_crtc_state;
#define drm_atomic_get_new_crtc_state(state, crtc) (&cref_crtc_state)
#define check_mul_overflow(a, b, d) __builtin_mul_overflow(a, b, d)
#define mul_u32_u32(a, b) ((u64)(a) * (u64)(b))
#define DIV_ROUND_CLOSEST_ULL(x, divisor) (((x) + ((divisor) / 2)) / (divisor))
/* drm_modes.c:1287-1309 */
static int drm_mode_vrefresh(const struct drm_display_mode *mode)
{
	unsigned int num = 1, den = 1;

	if (mode->htotal == 0 || mode->vtotal == 0)
		return 0;

	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		num *= 2;
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		den *= 2;
	if (mode->vscan > 1)
		den *= mode->vscan;

	if (check_mul_overflow(mode->clock, num, &num))
		return 0;

	if (check_mul_overflow(mode->htotal * mode->vtotal, den, &den))
		return 0;

	return DIV_ROUND_CLOSEST_ULL(mul_u32_u32(num, 1000), den);
}
struct vc4_hvs {
	struct drm_mm_node mitchell_netravali_filter;
	struct drm_mm_node nearest_neighbour_filter;
};
struct vc4_dev { int gen; struct vc4_hvs *hvs; };
/* There is one plane state and one device, so the container_of casts are direct
 * references. */
extern struct vc4_dev cref_vc4_dev;
#define to_vc4_dev(drm) (&cref_vc4_dev)
#define to_vc4_plane_state(s) ((struct vc4_plane_state *)(s))
struct vc4_dev cref_vc4_dev = { 0 };
enum vc4_gen {
	VC4_GEN_4,
	VC4_GEN_5,
	VC4_GEN_6_C,
	VC4_GEN_6_D,
};
typedef int32_t s32;
#define PHASE_BITS 6
#define SCALER_CTL0_SCL_H_PPF_V_PPF		0
#define SCALER_CTL0_SCL_H_TPZ_V_PPF		1
#define SCALER_CTL0_SCL_H_PPF_V_TPZ		2
#define SCALER_CTL0_SCL_H_TPZ_V_TPZ		3
#define SCALER_CTL0_SCL_H_PPF_V_NONE		4
#define SCALER_CTL0_SCL_H_NONE_V_PPF		5
#define SCALER_CTL0_SCL_H_NONE_V_TPZ		6
#define SCALER_CTL0_SCL_H_TPZ_V_NONE		7
#define SCALER5_CTL2_ALPHA_MODE_MASK		VC4_MASK(31, 30)
#define SCALER5_CTL2_ALPHA_MODE_SHIFT		30
#define SCALER5_CTL2_ALPHA_MODE_PIPELINE		0
#define SCALER5_CTL2_ALPHA_MODE_FIXED		1
#define SCALER5_CTL2_ALPHA_MODE_FIXED_NONZERO	2
#define SCALER5_CTL2_ALPHA_MODE_FIXED_OVER_0x07	3

#define SCALER_PPF_NOINTERP			BIT(31)
#define SCALER_PPF_AGC				BIT(30)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define SCALER6_PTR2_ALPHA_BPP_MASK		VC4_MASK(31, 31)
#define SCALER6_PTR2_ALPHA_ORDER_MASK		VC4_MASK(30, 30)
#define SCALER6_PTR2_ALPHA_OFFS_MASK		VC4_MASK(29, 27)
#define SCALER6_PTR2_LSKIP_MASK			VC4_MASK(26, 24)
#define SCALER6_PTR2_PITCH_MASK			VC4_MASK(16, 0)
#define SCALER6_PTR2_FETCH_COUNT_MASK		VC4_MASK(26, 16)
#define SCALER6_PTR2_TILE_LSKIP_MASK		VC4_MASK(31, 29)
#define SCALER6_PTR2_TILE_FETCH_COUNT_MASK	VC4_MASK(26, 16)
#define SCALER6_PTR2_TILE_HEIGHT_MASK		VC4_MASK(16, 0)
#define HVS_PIXEL_ORDER_RGBA			0
#define HVS_PIXEL_ORDER_BGRA			1
#define HVS_PIXEL_ORDER_ARGB			2
#define HVS_PIXEL_ORDER_ABGR			3
#define HVS_PIXEL_ORDER_XBRG			0
#define HVS_PIXEL_ORDER_XRBG			1
#define HVS_PIXEL_ORDER_XRGB			2
#define HVS_PIXEL_ORDER_XBGR			3
#define HVS_PIXEL_ORDER_XYCBCR			0
#define HVS_PIXEL_ORDER_XYCRCB			1
#define HVS_PIXEL_ORDER_YXCBCR			2
#define HVS_PIXEL_ORDER_YXCRCB			3
#define SCALER6_POS0_START_Y_MASK		VC4_MASK(28, 16)
#define SCALER6_POS0_START_X_MASK		VC4_MASK(12, 0)
#define SCALER6_POS1_SCL_LINES_MASK		VC4_MASK(28, 16)
#define SCALER6_POS1_SCL_WIDTH_MASK		VC4_MASK(12, 0)
#define SCALER6_POS2_SRC_LINES_MASK		VC4_MASK(28, 16)
#define SCALER6_POS2_SRC_WIDTH_MASK		VC4_MASK(12, 0)
#define DRM_FORMAT_ABGR2101010	fourcc_code('A', 'B', '3', '0') 
#define DRM_FORMAT_ABGR4444	fourcc_code('A', 'B', '1', '2') 
#define DRM_FORMAT_ABGR8888	fourcc_code('A', 'B', '2', '4') 
#define DRM_FORMAT_ARGB1555	fourcc_code('A', 'R', '1', '5') 
#define DRM_FORMAT_ARGB2101010	fourcc_code('A', 'R', '3', '0') 
#define DRM_FORMAT_ARGB4444	fourcc_code('A', 'R', '1', '2') 
#define DRM_FORMAT_ARGB8888	fourcc_code('A', 'R', '2', '4') 
#define DRM_FORMAT_BGR233	fourcc_code('B', 'G', 'R', '8') 
#define DRM_FORMAT_BGR565	fourcc_code('B', 'G', '1', '6') 
#define DRM_FORMAT_BGR888	fourcc_code('B', 'G', '2', '4') 
#define DRM_FORMAT_BGRA4444	fourcc_code('B', 'A', '1', '2') 
#define DRM_FORMAT_BGRA8888	fourcc_code('B', 'A', '2', '4') 
#define DRM_FORMAT_BGRX4444	fourcc_code('B', 'X', '1', '2') 
#define DRM_FORMAT_BGRX8888	fourcc_code('B', 'X', '2', '4') 
#define DRM_FORMAT_NV12		fourcc_code('N', 'V', '1', '2') 
#define DRM_FORMAT_NV16		fourcc_code('N', 'V', '1', '6') 
#define DRM_FORMAT_NV21		fourcc_code('N', 'V', '2', '1') 
#define DRM_FORMAT_NV61		fourcc_code('N', 'V', '6', '1') 
#define DRM_FORMAT_P010		fourcc_code('P', '0', '1', '0') 
#define DRM_FORMAT_P012		fourcc_code('P', '0', '1', '2') 
#define DRM_FORMAT_P016		fourcc_code('P', '0', '1', '6') 
#define DRM_FORMAT_P030		fourcc_code('P', '0', '3', '0') 
#define DRM_FORMAT_RGB332	fourcc_code('R', 'G', 'B', '8') 
#define DRM_FORMAT_RGB565	fourcc_code('R', 'G', '1', '6') 
#define DRM_FORMAT_RGB888	fourcc_code('R', 'G', '2', '4') 
#define DRM_FORMAT_RGBA4444	fourcc_code('R', 'A', '1', '2') 
#define DRM_FORMAT_RGBA8888	fourcc_code('R', 'A', '2', '4') 
#define DRM_FORMAT_RGBX4444	fourcc_code('R', 'X', '1', '2') 
#define DRM_FORMAT_RGBX8888	fourcc_code('R', 'X', '2', '4') 
#define DRM_FORMAT_S010	fourcc_code('S', '0', '1', '0') 
#define DRM_FORMAT_S012	fourcc_code('S', '0', '1', '2') 
#define DRM_FORMAT_S016	fourcc_code('S', '0', '1', '6') 
#define DRM_FORMAT_XBGR2101010	fourcc_code('X', 'B', '3', '0') 
#define DRM_FORMAT_XBGR4444	fourcc_code('X', 'B', '1', '2') 
#define DRM_FORMAT_XBGR8888	fourcc_code('X', 'B', '2', '4') 
#define DRM_FORMAT_XRGB1555	fourcc_code('X', 'R', '1', '5') 
#define DRM_FORMAT_XRGB2101010	fourcc_code('X', 'R', '3', '0') 
#define DRM_FORMAT_XRGB4444	fourcc_code('X', 'R', '1', '2') 
#define DRM_FORMAT_XRGB8888	fourcc_code('X', 'R', '2', '4') 
#define DRM_FORMAT_YUV420	fourcc_code('Y', 'U', '1', '2') 
#define DRM_FORMAT_YUV422	fourcc_code('Y', 'U', '1', '6') 
#define DRM_FORMAT_YUV444	fourcc_code('Y', 'U', '2', '4') 
#define DRM_FORMAT_YVU420	fourcc_code('Y', 'V', '1', '2') 
#define DRM_FORMAT_YVU422	fourcc_code('Y', 'V', '1', '6') 
#define DRM_FORMAT_YVU444	fourcc_code('Y', 'V', '2', '4') 
#define VC4_MASK(high, low) ((u32)GENMASK(high, low))
#define VC4_SET_FIELD(value, field)					\
	({								\
		WARN_ON(!FIELD_FIT(field##_MASK, value));		\
		FIELD_PREP(field##_MASK, value);			\
	 })
#define VC4_GET_FIELD(word, field) FIELD_GET(field##_MASK, word)
#define SCALER5_CTL2_ALPHA_MASK			VC4_MASK(15, 4)
#define SCALER5_CTL2_ALPHA_SHIFT		4
#define SCALER6_CTL0_ADDR_MODE_MASK		VC4_MASK(22, 20)
#define SCALER6_CTL0_ALPHA_MASK_MASK		VC4_MASK(19, 18)
#define SCALER6_CTL0_NEXT_MASK			VC4_MASK(29, 24)
#define SCALER6_CTL0_ORDERRGBA_MASK		VC4_MASK(14, 13)
#define SCALER6_CTL0_PIXEL_FORMAT_MASK		VC4_MASK(4, 0)
#define SCALER6_CTL0_SCL0_MODE_MASK		VC4_MASK(7, 5)
#define SCALER6_CTL0_SCL1_MODE_MASK		VC4_MASK(10, 8)
#define SCALER6_POS0_START_X_MASK		VC4_MASK(12, 0)
#define SCALER6_POS0_START_Y_MASK		VC4_MASK(28, 16)
#define SCALER6_PTR2_TILE_HEIGHT_MASK		VC4_MASK(16, 0)
#define SCALER_PPF_IPHASE_MASK			VC4_MASK(6, 0)
#define SCALER_PPF_IPHASE_SHIFT			0
#define SCALER_PPF_SCALE_MASK			VC4_MASK(24, 8)
#define SCALER_PPF_SCALE_SHIFT			8
#define SCALER_TILE_HEIGHT_MASK			VC4_MASK(15, 0)
#define SCALER_TILE_HEIGHT_SHIFT		0
#define SCALER_TPZ0_IPHASE_MASK			VC4_MASK(7, 0)
#define SCALER_TPZ0_IPHASE_SHIFT		0
#define SCALER_TPZ0_SCALE_MASK			VC4_MASK(28, 8)
#define SCALER_TPZ0_SCALE_SHIFT			8
#define SCALER_TPZ1_RECIP_MASK			VC4_MASK(15, 0)
#define SCALER_TPZ1_RECIP_SHIFT			0
#define SCALER5_CTL2_ALPHA_MODE_FIXED		1
#define SCALER5_CTL2_ALPHA_MODE_PIPELINE		0
#define SCALER5_CTL2_ALPHA_PREMULT		BIT(29)
#define SCALER6D_CTL0_ALPHA_MASK_FIXED		3
#define SCALER6_CTL0_ADDR_MODE_128B		1
#define SCALER6_CTL0_ADDR_MODE_256B		2
#define SCALER6_CTL0_ADDR_MODE_LINEAR		0
#define SCALER6_CTL0_ALPHA_MASK_NONE		0
#define SCALER6_CTL0_END			BIT(31)
#define SCALER6_CTL0_UNITY			BIT(15)
#define SCALER6_CTL0_VALID			BIT(30)
#define SCALER6_CTL2_ALPHA_MIX			BIT(28)
#define SCALER6_POS0_HFLIP			BIT(15)
#define SCALER6_PTR0_VFLIP			BIT(31)
enum hvs_pixel_format {
	/* 8bpp */
	HVS_PIXEL_FORMAT_RGB332 = 0,
	/* 16bpp */
	HVS_PIXEL_FORMAT_RGBA4444 = 1,
	HVS_PIXEL_FORMAT_RGB555 = 2,
	HVS_PIXEL_FORMAT_RGBA5551 = 3,
	HVS_PIXEL_FORMAT_RGB565 = 4,
	/* 24bpp */
	HVS_PIXEL_FORMAT_RGB888 = 5,
	HVS_PIXEL_FORMAT_RGBA6666 = 6,
	/* 32bpp */
	HVS_PIXEL_FORMAT_RGBA8888 = 7,

	HVS_PIXEL_FORMAT_YCBCR_YUV420_3PLANE = 8,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_2PLANE = 9,
	HVS_PIXEL_FORMAT_YCBCR_YUV422_3PLANE = 10,
	HVS_PIXEL_FORMAT_YCBCR_YUV422_2PLANE = 11,
	HVS_PIXEL_FORMAT_H264 = 12,
	HVS_PIXEL_FORMAT_PALETTE = 13,
	HVS_PIXEL_FORMAT_YUV444_RGB = 14,
	HVS_PIXEL_FORMAT_AYUV444_RGB = 15,
	HVS_PIXEL_FORMAT_RGBA1010102 = 16,
	HVS_PIXEL_FORMAT_YCBCR_10BIT = 17,
	/* 10 bit YUV420 formats with data with various different alignments */
	HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_2PLANE = 24,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_3PLANE = 25,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_13_4_2PLANE = 26,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_13_4_3PLANE = 27,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_11_2_2PLANE = 28,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_11_2_3PLANE = 29,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_9_0_2PLANE = 30,
	HVS_PIXEL_FORMAT_YCBCR_YUV420_9_0_3PLANE = 31,
};
/* drm_rotation_simplify, drm_blend.c:379-390 */
static inline unsigned int drm_rotation_simplify(unsigned int rotation,
						 unsigned int supported_rotations)
{
	if (rotation & ~supported_rotations) {
		rotation ^= DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y;
		rotation = (rotation & DRM_MODE_REFLECT_MASK) |
			    BIT((__builtin_ffs(rotation & DRM_MODE_ROTATE_MASK) + 1)
			    % 4);
	}

	return rotation;
}

static u32 vc6_plane_get_csc_mode(struct vc4_plane_state *vc4_state)
{
	struct drm_plane_state *state = &vc4_state->base;
	struct vc4_dev *vc4 = to_vc4_dev(state->plane->dev);
	u32 ret = 0;

	if (vc4_state->is_yuv) {
		enum drm_color_encoding color_encoding = state->color_encoding;
		enum drm_color_range color_range = state->color_range;

		/* CSC pre-loaded with:
		 * 0 = BT601 limited range
		 * 1 = BT709 limited range
		 * 2 = BT2020 limited range
		 * 3 = BT601 full range
		 * 4 = BT709 full range
		 * 5 = BT2020 full range
		 */
		if (color_encoding > DRM_COLOR_YCBCR_BT2020)
			color_encoding = DRM_COLOR_YCBCR_BT601;
		if (color_range > DRM_COLOR_YCBCR_FULL_RANGE)
			color_range = DRM_COLOR_YCBCR_LIMITED_RANGE;

		if (vc4->gen == VC4_GEN_6_C) {
			ret |= SCALER6C_CTL2_CSC_ENABLE;
			ret |= VC4_SET_FIELD(color_encoding + (color_range * 3),
					     SCALER6C_CTL2_BRCM_CFC_CONTROL);
		} else {
			ret |= SCALER6D_CTL2_CSC_ENABLE;
			ret |= VC4_SET_FIELD(color_encoding + (color_range * 3),
					     SCALER6D_CTL2_BRCM_CFC_CONTROL);
		}
	}

	return ret;
}static const struct hvs_format {
	u32 drm; /* DRM_FORMAT_* */
	u32 hvs; /* HVS_FORMAT_* */
	u32 pixel_order;
	u32 pixel_order_hvs5;
	bool hvs5_only;
	bool hvs6_only;
	bool hvs6_swap_chroma_pointers;
} hvs_formats[] = {
	{
		.drm = DRM_FORMAT_XRGB8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_ABGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
	},
	{
		.drm = DRM_FORMAT_ARGB8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_ABGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
	},
	{
		.drm = DRM_FORMAT_ABGR8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_ARGB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ABGR,
	},
	{
		.drm = DRM_FORMAT_XBGR8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_ARGB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ABGR,
	},
	{
		.drm = DRM_FORMAT_RGBX8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_RGBA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_RGBA,
	},
	{
		.drm = DRM_FORMAT_RGBA8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_RGBA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_RGBA,
	},
	{
		.drm = DRM_FORMAT_BGRX8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_BGRA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_BGRA,
	},
	{
		.drm = DRM_FORMAT_BGRA8888,
		.hvs = HVS_PIXEL_FORMAT_RGBA8888,
		.pixel_order = HVS_PIXEL_ORDER_BGRA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_BGRA,
	},
	{
		.drm = DRM_FORMAT_RGB565,
		.hvs = HVS_PIXEL_FORMAT_RGB565,
		.pixel_order = HVS_PIXEL_ORDER_XRGB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XRGB,
	},
	{
		.drm = DRM_FORMAT_BGR565,
		.hvs = HVS_PIXEL_FORMAT_RGB565,
		.pixel_order = HVS_PIXEL_ORDER_XBGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XBGR,
	},
	{
		.drm = DRM_FORMAT_ARGB1555,
		.hvs = HVS_PIXEL_FORMAT_RGBA5551,
		.pixel_order = HVS_PIXEL_ORDER_ABGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
	},
	{
		.drm = DRM_FORMAT_XRGB1555,
		.hvs = HVS_PIXEL_FORMAT_RGBA5551,
		.pixel_order = HVS_PIXEL_ORDER_ABGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
	},
	{
		.drm = DRM_FORMAT_RGB888,
		.hvs = HVS_PIXEL_FORMAT_RGB888,
		.pixel_order = HVS_PIXEL_ORDER_XRGB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XRGB,
	},
	{
		.drm = DRM_FORMAT_BGR888,
		.hvs = HVS_PIXEL_FORMAT_RGB888,
		.pixel_order = HVS_PIXEL_ORDER_XBGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XBGR,
	},
	{
		.drm = DRM_FORMAT_YUV422,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV422_3PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCBCR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
	},
	{
		.drm = DRM_FORMAT_YVU422,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV422_3PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCRCB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCRCB,
		.hvs6_swap_chroma_pointers = true,
	},
	{
		.drm = DRM_FORMAT_YUV444,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV422_3PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCBCR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
	},
	{
		.drm = DRM_FORMAT_YVU444,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV422_3PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCRCB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCRCB,
		.hvs6_swap_chroma_pointers = true,
	},
	{
		.drm = DRM_FORMAT_YUV420,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_3PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCBCR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
	},
	{
		.drm = DRM_FORMAT_YVU420,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_3PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCRCB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCRCB,
		.hvs6_swap_chroma_pointers = true,
	},
	{
		.drm = DRM_FORMAT_NV12,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_2PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCBCR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
	},
	{
		.drm = DRM_FORMAT_NV21,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_2PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCRCB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCRCB,
	},
	{
		.drm = DRM_FORMAT_NV16,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV422_2PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCBCR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
	},
	{
		.drm = DRM_FORMAT_NV61,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV422_2PLANE,
		.pixel_order = HVS_PIXEL_ORDER_XYCRCB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCRCB,
	},
	{
		.drm = DRM_FORMAT_P030,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_10BIT,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
		.hvs5_only = true,
	},
	{
		.drm = DRM_FORMAT_XRGB2101010,
		.hvs = HVS_PIXEL_FORMAT_RGBA1010102,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
		.hvs5_only = true,
	},
	{
		.drm = DRM_FORMAT_ARGB2101010,
		.hvs = HVS_PIXEL_FORMAT_RGBA1010102,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
		.hvs5_only = true,
	},
	{
		.drm = DRM_FORMAT_ABGR2101010,
		.hvs = HVS_PIXEL_FORMAT_RGBA1010102,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ABGR,
		.hvs5_only = true,
	},
	{
		.drm = DRM_FORMAT_XBGR2101010,
		.hvs = HVS_PIXEL_FORMAT_RGBA1010102,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ABGR,
		.hvs5_only = true,
	},
	{
		.drm = DRM_FORMAT_RGB332,
		.hvs = HVS_PIXEL_FORMAT_RGB332,
		.pixel_order = HVS_PIXEL_ORDER_ARGB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
	},
	{
		.drm = DRM_FORMAT_BGR233,
		.hvs = HVS_PIXEL_FORMAT_RGB332,
		.pixel_order = HVS_PIXEL_ORDER_ABGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ABGR,
	},
	{
		.drm = DRM_FORMAT_XRGB4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_ABGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
	},
	{
		.drm = DRM_FORMAT_ARGB4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_ABGR,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ARGB,
	},
	{
		.drm = DRM_FORMAT_XBGR4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_ARGB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ABGR,
	},
	{
		.drm = DRM_FORMAT_ABGR4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_ARGB,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_ABGR,
	},
	{
		.drm = DRM_FORMAT_BGRX4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_RGBA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_BGRA,
	},
	{
		.drm = DRM_FORMAT_BGRA4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_RGBA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_BGRA,
	},
	{
		.drm = DRM_FORMAT_RGBX4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_BGRA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_RGBA,
	},
	{
		.drm = DRM_FORMAT_RGBA4444,
		.hvs = HVS_PIXEL_FORMAT_RGBA4444,
		.pixel_order = HVS_PIXEL_ORDER_BGRA,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_RGBA,
	},
	{
		.drm = DRM_FORMAT_P010,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_2PLANE,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
		.hvs6_only = true,
	},
	{
		.drm = DRM_FORMAT_P012,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_2PLANE,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
		.hvs6_only = true,
	},
	{
		.drm = DRM_FORMAT_P016,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_2PLANE,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
		.hvs6_only = true,
	},
	{
		.drm = DRM_FORMAT_S010,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_9_0_3PLANE,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
		.hvs6_only = true,
	},
	{
		.drm = DRM_FORMAT_S012,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_11_2_3PLANE,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
		.hvs6_only = true,
	},
	{
		.drm = DRM_FORMAT_S016,
		.hvs = HVS_PIXEL_FORMAT_YCBCR_YUV420_15_6_3PLANE,
		.pixel_order_hvs5 = HVS_PIXEL_ORDER_XYCBCR,
		.hvs6_only = true,
	},
};

static const struct hvs_format *vc4_get_hvs_format(u32 drm_format)
{
	unsigned i;

	for (i = 0; i < ARRAY_SIZE(hvs_formats); i++) {
		if (hvs_formats[i].drm == drm_format)
			return &hvs_formats[i];
	}

	return NULL;
}

static enum vc4_scaling_mode vc4_get_scaling_mode(u32 src, u32 dst)
{
	if (dst << 16 == src)
		return VC4_SCALING_NONE;

	if (src <= (1 << 16))
		/* Source rectangle <= 1 pixel can use TPZ for resize/upscale */
		return VC4_SCALING_TPZ;
	else if (3 * dst >= 2 * (src >> 16))
		return VC4_SCALING_PPF;
	else
		return VC4_SCALING_TPZ;
}

/*
 * vc4_plane_setup_clipping_and_scaling (vc4_plane.c:572-689) without the clip
 * by drm_atomic_helper_check_plane_state and the TV margins: the caller's state
 * is clipped already. The rest (:607-688), the choice of the scaling mode and
 * its refusals, is unchanged. The locals are those of the start of the function
 * (:574-580).
 */
static int vc4_plane_setup_clipping_and_scaling(struct drm_plane_state *state)
{
	struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	struct drm_framebuffer *fb = state->fb;
	int num_planes = fb->format->num_planes;
	u32 h_subsample = fb->format->hsub;
	u32 v_subsample = fb->format->vsub;

	vc4_state->x_scaling[0] = vc4_get_scaling_mode(vc4_state->src_w[0],
						       vc4_state->crtc_w);
	vc4_state->y_scaling[0] = vc4_get_scaling_mode(vc4_state->src_h[0],
						       vc4_state->crtc_h);

	/* A fractional start fetches an extra pixel, which needs scaling out */
	if (vc4_state->x_scaling[0] == VC4_SCALING_NONE && (vc4_state->src_x & 0xffff))
		vc4_state->x_scaling[0] = VC4_SCALING_PPF;
	if (vc4_state->y_scaling[0] == VC4_SCALING_NONE && (vc4_state->src_y & 0xffff))
		vc4_state->y_scaling[0] = VC4_SCALING_PPF;

	vc4_state->is_unity = (vc4_state->x_scaling[0] == VC4_SCALING_NONE &&
			       vc4_state->y_scaling[0] == VC4_SCALING_NONE);

	if (num_planes > 1) {
		/*
		 * A source smaller than one chroma sample is rendered the wrong
		 * colour, and on BCM2712 one that narrow corrupts other planes.
		 */
		if ((vc4_state->src_w[0] >> 16) < h_subsample ||
		    (vc4_state->src_h[0] >> 16) < v_subsample)
			return -EINVAL;

		vc4_state->is_yuv = true;

		vc4_state->src_w[1] = vc4_state->src_w[0] / h_subsample;
		vc4_state->src_h[1] = vc4_state->src_h[0] / v_subsample;

		vc4_state->x_scaling[1] =
			vc4_get_scaling_mode(vc4_state->src_w[1],
					     vc4_state->crtc_w);
		/* The BCM2835 HVS misplaces chroma with a PPF downscale of exactly 1.5 */
		if (to_vc4_dev(state->plane->dev)->gen == VC4_GEN_4 &&
		    vc4_state->x_scaling[1] == VC4_SCALING_PPF &&
		    vc4_state->src_w[1] * 2 >= (vc4_state->crtc_w * 3) << 16)
			vc4_state->x_scaling[1] = VC4_SCALING_TPZ;
		vc4_state->y_scaling[1] =
			vc4_get_scaling_mode(vc4_state->src_h[1],
					     vc4_state->crtc_h);

		/* YUV conversion requires that horizontal scaling be enabled
		 * on the UV plane even if vc4_get_scaling_mode() returned
		 * VC4_SCALING_NONE (which can happen when the down-scaling
		 * ratio is 0.5). Let's force it to VC4_SCALING_PPF in this
		 * case.
		 */
		if (vc4_state->x_scaling[1] == VC4_SCALING_NONE)
			vc4_state->x_scaling[1] = VC4_SCALING_PPF;

		/* Similarly UV needs vertical scaling to be enabled.
		 * Without this a 1:1 scaled YUV422 plane isn't rendered.
		 */
		if (vc4_state->y_scaling[1] == VC4_SCALING_NONE)
			vc4_state->y_scaling[1] = VC4_SCALING_PPF;
	} else {
		vc4_state->is_yuv = false;
		vc4_state->x_scaling[1] = VC4_SCALING_NONE;
		vc4_state->y_scaling[1] = VC4_SCALING_NONE;
	}

	/*
	 * The 1 pixel TPZ upscale renders YUV wrongly, and with a fractional
	 * start it repeats the extra pixel fetched beyond the source, so use
	 * PPF for those.
	 */
	for (int i = 0; i < 2; i++) {
		if (vc4_state->x_scaling[i] == VC4_SCALING_TPZ &&
		    (vc4_state->crtc_w << 16) > vc4_state->src_w[i] &&
		    (vc4_state->is_yuv || (vc4_state->src_x & 0xffff)))
			vc4_state->x_scaling[i] = VC4_SCALING_PPF;
		if (vc4_state->y_scaling[i] == VC4_SCALING_TPZ &&
		    (vc4_state->crtc_h << 16) > vc4_state->src_h[i] &&
		    (vc4_state->is_yuv || (vc4_state->src_y & 0xffff)))
			vc4_state->y_scaling[i] = VC4_SCALING_PPF;

		if (vc4_state->x_scaling[i] == VC4_SCALING_TPZ &&
		    vc4_state->src_w[i] / vc4_state->crtc_w >
		    FIELD_MAX(SCALER_TPZ0_SCALE_MASK))
			return -EINVAL;
	}

	return 0;
}

static void vc4_dlist_counter_increment(struct vc4_plane_state *vc4_state)
{
	if (vc4_state->dlist_count == vc4_state->dlist_size) {
		u32 new_size = max(4u, vc4_state->dlist_count * 2);
		u32 *new_dlist = kmalloc_array(new_size, 4, GFP_KERNEL);

		if (!new_dlist)
			return;
		memcpy(new_dlist, vc4_state->dlist, vc4_state->dlist_count * 4);

		kfree(vc4_state->dlist);
		vc4_state->dlist = new_dlist;
		vc4_state->dlist_size = new_size;
	}

	vc4_state->dlist_count++;
}

static void vc4_dlist_write(struct vc4_plane_state *vc4_state, u32 val)
{
	unsigned int idx = vc4_state->dlist_count;

	vc4_dlist_counter_increment(vc4_state);
	vc4_state->dlist[idx] = val;
}

static u32 vc4_get_scl_field(struct drm_plane_state *state, int plane)
{
	struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);

	switch (vc4_state->x_scaling[plane] << 2 | vc4_state->y_scaling[plane]) {
	case VC4_SCALING_PPF << 2 | VC4_SCALING_PPF:
		return SCALER_CTL0_SCL_H_PPF_V_PPF;
	case VC4_SCALING_TPZ << 2 | VC4_SCALING_PPF:
		return SCALER_CTL0_SCL_H_TPZ_V_PPF;
	case VC4_SCALING_PPF << 2 | VC4_SCALING_TPZ:
		return SCALER_CTL0_SCL_H_PPF_V_TPZ;
	case VC4_SCALING_TPZ << 2 | VC4_SCALING_TPZ:
		return SCALER_CTL0_SCL_H_TPZ_V_TPZ;
	case VC4_SCALING_PPF << 2 | VC4_SCALING_NONE:
		return SCALER_CTL0_SCL_H_PPF_V_NONE;
	case VC4_SCALING_NONE << 2 | VC4_SCALING_PPF:
		return SCALER_CTL0_SCL_H_NONE_V_PPF;
	case VC4_SCALING_NONE << 2 | VC4_SCALING_TPZ:
		return SCALER_CTL0_SCL_H_NONE_V_TPZ;
	case VC4_SCALING_TPZ << 2 | VC4_SCALING_NONE:
		return SCALER_CTL0_SCL_H_TPZ_V_NONE;
	default:
	case VC4_SCALING_NONE << 2 | VC4_SCALING_NONE:
		/* The unity case is independently handled by
		 * SCALER_CTL0_UNITY.
		 */
		return 0;
	}
}

static void vc4_write_tpz(struct vc4_plane_state *vc4_state, u32 src, u32 dst)
{
	struct vc4_dev *vc4 = to_vc4_dev(vc4_state->base.plane->dev);
	u32 scale, recip;

	WARN_ON_ONCE(vc4->gen > VC4_GEN_6_D);

	if ((dst << 16) < src) {
		scale = src / dst;

		/* The specs note that while the reciprocal would be defined
		 * as (1<<32)/scale, ~0 is close enough.
		 */
		recip = ~0 / scale;
	} else {
		scale = (1 << 16) + 1;
		recip = (1 << 16) - 1;
	}

	vc4_dlist_write(vc4_state,
			/*
			 * The BCM2712 is lacking BIT(31) compared to
			 * the previous generations, but we don't use
			 * it.
			 */
			VC4_SET_FIELD(scale, SCALER_TPZ0_SCALE) |
			VC4_SET_FIELD(0, SCALER_TPZ0_IPHASE));
	vc4_dlist_write(vc4_state,
			VC4_SET_FIELD(recip, SCALER_TPZ1_RECIP));
}

static void vc4_write_ppf(struct vc4_plane_state *vc4_state, u32 src, u32 dst,
			  u32 xy, int channel, unsigned int subsample,
			  int chroma_offset, bool no_interpolate)
{
	struct vc4_dev *vc4 = to_vc4_dev(vc4_state->base.plane->dev);
	unsigned int sub_shift = subsample == 2 ? 1 : 0;
	u32 scale = src / dst;
	s32 offset, offset2;
	s32 phase;

	WARN_ON_ONCE(vc4->gen > VC4_GEN_6_D);

	if (!channel) {
		/*
		 * This is a kludge to make sure the scaling factors are
		 * consistent with YUV's luma scaling. We lose 1-bit precision
		 * because of this.
		 */
		scale &= ~1;
	}

	/*
	 * Start the phase at 1/2 pixel from the 1st pixel at src_x, less the
	 * chroma siting offset. The phase is relative to scale_src->x, so
	 * shift it for the display list's x value. Everything is computed in
	 * luma pixels and then converted to this channel's pixels, so that a
	 * subsampled chroma channel lands on the same position as the luma.
	 */
	offset = (xy & ((0x10000 << sub_shift) - 1)) >> (16 - PHASE_BITS);
	offset -= chroma_offset >> (16 - PHASE_BITS);
	offset -= 1 << PHASE_BITS >> 1;
	offset >>= sub_shift;

	/*
	 * Output pixel r samples the source at (r + 1/2) * scale - 1/2, so the
	 * phase the first output pixel starts at needs half a destination
	 * pixel's worth of source added to it.
	 */
	offset += (s32)(scale >> (17 - PHASE_BITS));

	/*
	 * There may be a also small error introduced by precision of scale.
	 * Add half of that as a compromise
	 */
	offset2 = src - dst * scale;
	offset2 >>= 16 - PHASE_BITS;
	phase = offset + (offset2 >> 1);

	/* Ensure +ve values don't touch the sign bit, then truncate negative values */
	if (phase >= 1 << PHASE_BITS)
		phase = (1 << PHASE_BITS) - 1;

	phase &= SCALER_PPF_IPHASE_MASK;

	vc4_dlist_write(vc4_state,
			(no_interpolate ? SCALER_PPF_NOINTERP : 0) |
			SCALER_PPF_AGC |
			VC4_SET_FIELD(scale, SCALER_PPF_SCALE) |
			/*
			 * The register layout documentation is slightly
			 * different to setup the phase in the BCM2712,
			 * but they seem equivalent.
			 */
			VC4_SET_FIELD(phase, SCALER_PPF_IPHASE));
}

/* ------------------------------------------------------------------------
 * LBM and UPM sizes, vc4_plane.c:791-979.
 *
 * They are not dlist words. They size the two pools the HVS scaler needs: the
 * LBM is the line buffer of the vertical scaler, the UPM the prefetch buffer of
 * the fetcher. vc4_plane_atomic_check (:2446-2491) computes them right after
 * vc6_plane_mode_set, so the entry point reports them with the words: an
 * allocation that is too small corrupts the picture of a correct dlist.
 *
 * vc4_lbm_channel_size reads the clipped source (`vc4_state->src_x`,
 * `->src_w[0]`) but `state->crtc_w`, the width requested before the clip
 * (drm_plane.h:107), not `vc4_state->crtc_w`.
 * ---------------------------------------------------------------------- */
/* Number of whole pixels covered by a 16.16 source start and size */
static u32 vc4_src_span(u32 start, u32 size)
{
	return ((start + size + 0xffff) >> 16) - (start >> 16);
}

static u32 __vc4_lbm_size(struct drm_plane_state *state)
{
	struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	struct vc4_dev *vc4 = to_vc4_dev(state->plane->dev);
	u32 pix_per_line;
	u32 lbm;

	/* LBM is not needed when there's no vertical scaling. */
	if (vc4_state->y_scaling[0] == VC4_SCALING_NONE &&
	    vc4_state->y_scaling[1] == VC4_SCALING_NONE)
		return 0;

	/*
	 * This can be further optimized in the RGB/YUV444 case if the PPF
	 * decimation factor is between 0.5 and 1.0 by using crtc_w.
	 *
	 * It's not an issue though, since in that case since src_w[0] is going
	 * to be greater than or equal to crtc_w.
	 */
	if (vc4_state->x_scaling[0] == VC4_SCALING_TPZ)
		pix_per_line = vc4_state->crtc_w;
	else
		pix_per_line = vc4_src_span(vc4_state->src_x,
					    vc4_state->src_w[0]);

	if (!vc4_state->is_yuv) {
		if (vc4_state->y_scaling[0] == VC4_SCALING_TPZ)
			lbm = pix_per_line * 8;
		else {
			/* In special cases, this multiplier might be 12. */
			lbm = pix_per_line * 16;
		}
	} else {
		/* There are cases for this going down to a multiplier
		 * of 2, but according to the firmware source, the
		 * table in the docs is somewhat wrong.
		 */
		lbm = pix_per_line * 16;
	}

	/* Align it to 64 or 128 (hvs5) bytes */
	lbm = roundup(lbm, vc4->gen == VC4_GEN_5 ? 128 : 64);

	/* Each "word" of the LBM memory contains 2 or 4 (hvs5) pixels */
	lbm /= vc4->gen == VC4_GEN_5 ? 4 : 2;

	return lbm;
}

static unsigned int vc4_lbm_words_per_component(const struct drm_plane_state *state,
						unsigned int channel)
{
	const struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);

	switch (vc4_state->y_scaling[channel]) {
	case VC4_SCALING_PPF:
		return 4;

	case VC4_SCALING_TPZ:
		return 2;

	default:
		return 0;
	}
}

static unsigned int vc4_lbm_components(const struct drm_plane_state *state,
				       unsigned int channel)
{
	const struct drm_format_info *info = state->fb->format;
	const struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);

	if (vc4_state->y_scaling[channel] == VC4_SCALING_NONE)
		return 0;

	if (info->is_yuv)
		return channel ? 2 : 1;

	if (vc4_state->y_scaling[channel] == VC4_SCALING_TPZ)
		return 4;

	if (info->has_alpha && state->alpha == DRM_BLEND_ALPHA_OPAQUE)
		return 4;

	return 3;
}

static unsigned int vc4_lbm_channel_size(const struct drm_plane_state *state,
					 unsigned int channel)
{
	const struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	const struct drm_format_info *info = state->fb->format;
	unsigned int components, words, wpc;
	unsigned int width, lines, src_w;

	src_w = vc4_src_span(vc4_state->src_x, vc4_state->src_w[0]);

	/* LBM is meant to use the smaller of source or dest width, but there
	 * is a issue with UV scaling that the size required for the second
	 * channel is based on the source width only.
	 * H-TPZ runs before the vertical scaler and, when upscaling a 1 pixel
	 * source, repeats that pixel out to crtc_w, so it needs crtc_w.
	 */
	if (info->hsub > 1 && channel == 1)
		width = src_w;
	else if (vc4_state->x_scaling[channel] == VC4_SCALING_TPZ)
		width = state->crtc_w;
	else
		width = min(src_w, state->crtc_w);
	/* vc6_plane_mode_set() programs double the width for YUV444 */
	if (info->format == DRM_FORMAT_YUV444 || info->format == DRM_FORMAT_YVU444)
		width *= 2;
	width = round_up(DIV_ROUND_UP(width, info->hsub), 4);

	wpc = vc4_lbm_words_per_component(state, channel);
	if (!wpc)
		return 0;

	components = vc4_lbm_components(state, channel);
	if (!components)
		return 0;

	words = width * wpc * components;

	lines = DIV_ROUND_UP(words, 128 / info->hsub);

	return lines;
}

static unsigned int __vc6_lbm_size(const struct drm_plane_state *state)
{
	const struct drm_format_info *info = state->fb->format;

	if (info->is_yuv)
		return max(vc4_lbm_channel_size(state, 0),
			   vc4_lbm_channel_size(state, 1));
	else
		return vc4_lbm_channel_size(state, 0);
}

static u32 vc4_lbm_size(struct drm_plane_state *state)
{
	struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	struct vc4_dev *vc4 = to_vc4_dev(state->plane->dev);

	/* LBM is not needed when there's no vertical scaling. */
	if (vc4_state->y_scaling[0] == VC4_SCALING_NONE &&
	    vc4_state->y_scaling[1] == VC4_SCALING_NONE)
		return 0;

	if (vc4->gen >= VC4_GEN_6_C)
		return __vc6_lbm_size(state);
	else
		return __vc4_lbm_size(state);
}

/* The size part of vc4_plane_allocate_lbm (vc4_plane.c:1096-1107): how much it
 * asks `hvs->lbm_mm` for. The ida and drm_mm part is device state and left
 * out. */
static u32 vc4_plane_lbm_alloc_size(struct drm_plane_state *state)
{
	struct vc4_dev *vc4 = to_vc4_dev(state->plane->dev);
	u32 lbm_size;

	lbm_size = vc4_lbm_size(state);
	if (!lbm_size)
		return 0;

	/*
	 * NOTE: BCM2712 doesn't need to be aligned, since the size
	 * returned by vc4_lbm_size() is in words already.
	 */
	if (vc4->gen == VC4_GEN_5)
		lbm_size = ALIGN(lbm_size, 64);
	else if (vc4->gen == VC4_GEN_4)
		lbm_size = ALIGN(lbm_size, 32);

	return lbm_size;
}

static size_t vc6_upm_size(const struct drm_plane_state *state,
			   unsigned int plane)
{
	const struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	unsigned int stride = state->fb->pitches[plane];
	u64 base_format_mod = fourcc_mod_broadcom_mod(state->fb->modifier);

	if (base_format_mod == DRM_FORMAT_MOD_BROADCOM_SAND128) {
		if (state->fb->format->format == DRM_FORMAT_P030)
			stride = (ALIGN(state->fb->width, 96) * 4) / 3;
		else
			stride = ALIGN(state->fb->width, 128);
	}
	if (!plane && (state->fb->format->format == DRM_FORMAT_YUV444 ||
		       state->fb->format->format == DRM_FORMAT_YVU444))
		stride <<= 1;
	/*
	 * TODO: This only works for raster formats, and is sub-optimal
	 * for buffers with a stride aligned on 32 bytes.
	 */
	unsigned int words_per_line = (stride + 62) / 32;
	unsigned int fetch_region_size = words_per_line * 32;
	unsigned int buffer_lines = 2 << vc4_state->upm_buffer_lines;
	unsigned int buffer_size = fetch_region_size * buffer_lines;

	return ALIGN(buffer_size, HVS_UBM_WORD_SIZE);
}

static void vc4_write_scaling_parameters(struct drm_plane_state *state,
					 int channel)
{
	struct vc4_dev *vc4 = to_vc4_dev(state->plane->dev);
	struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	const struct drm_format_info *info = state->fb->format;
	bool no_interpolate = state->scaling_filter == DRM_SCALING_FILTER_NEAREST_NEIGHBOR;
	unsigned int hsub = channel ? info->hsub : 1;
	unsigned int vsub = channel ? info->vsub : 1;
	/* Chroma siting only has any meaning on a subsampled axis */
	int siting_h = hsub > 1 ? state->chroma_siting_h : 0;
	int siting_v = vsub > 1 ? state->chroma_siting_v : 0;

	if (vc4_state->is_yuv444_unity)
		no_interpolate = 1;

	WARN_ON_ONCE(vc4->gen > VC4_GEN_6_D);

	/* Ch0 H-PPF Word 0: Scaling Parameters */
	if (vc4_state->x_scaling[channel] == VC4_SCALING_PPF) {
		vc4_write_ppf(vc4_state, vc4_state->src_w[channel],
			      vc4_state->crtc_w, vc4_state->src_x, channel,
			      hsub, siting_h, no_interpolate);
	}

	/* Ch0 V-PPF Words 0-1: Scaling Parameters, Context */
	if (vc4_state->y_scaling[channel] == VC4_SCALING_PPF) {
		vc4_write_ppf(vc4_state, vc4_state->src_h[channel],
			      vc4_state->crtc_h, vc4_state->src_y, channel,
			      vsub, siting_v, no_interpolate);
		vc4_dlist_write(vc4_state, 0xc0c0c0c0);
	}

	/* Ch0 H-TPZ Words 0-1: Scaling Parameters, Recip */
	if (vc4_state->x_scaling[channel] == VC4_SCALING_TPZ) {
		vc4_write_tpz(vc4_state, vc4_state->src_w[channel],
			      vc4_state->crtc_w);
	}

	/* Ch0 V-TPZ Words 0-2: Scaling Parameters, Recip, Context */
	if (vc4_state->y_scaling[channel] == VC4_SCALING_TPZ) {
		vc4_write_tpz(vc4_state, vc4_state->src_h[channel] / vc4_state->vdownsample,
			      vc4_state->crtc_h);
		vc4_dlist_write(vc4_state, 0xc0c0c0c0);
	}
}

static u32 vc4_hvs5_get_alpha_blend_mode(struct drm_plane_state *state)
{
	struct drm_device *dev = state->state->dev;
	struct vc4_dev *vc4 = to_vc4_dev(dev);

	WARN_ON_ONCE(vc4->gen != VC4_GEN_5 && vc4->gen != VC4_GEN_6_C &&
		     vc4->gen != VC4_GEN_6_D);

	switch (vc4->gen) {
	default:
	case VC4_GEN_5:
	case VC4_GEN_6_C:
		if (!state->fb->format->has_alpha)
			return VC4_SET_FIELD(SCALER5_CTL2_ALPHA_MODE_FIXED,
					     SCALER5_CTL2_ALPHA_MODE);

		switch (state->pixel_blend_mode) {
		case DRM_MODE_BLEND_PIXEL_NONE:
			return VC4_SET_FIELD(SCALER5_CTL2_ALPHA_MODE_FIXED,
					     SCALER5_CTL2_ALPHA_MODE);
		default:
		case DRM_MODE_BLEND_PREMULTI:
			return VC4_SET_FIELD(SCALER5_CTL2_ALPHA_MODE_PIPELINE,
					     SCALER5_CTL2_ALPHA_MODE) |
				SCALER5_CTL2_ALPHA_PREMULT;
		case DRM_MODE_BLEND_COVERAGE:
			return VC4_SET_FIELD(SCALER5_CTL2_ALPHA_MODE_PIPELINE,
					     SCALER5_CTL2_ALPHA_MODE);
		}
	case VC4_GEN_6_D:
		/* 2712-D configures fixed alpha mode in CTL0 */
		return state->fb->format->has_alpha &&
		       state->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI ?
			SCALER5_CTL2_ALPHA_PREMULT : 0;
	}
}

static u32 vc4_hvs6_get_alpha_mask_mode(struct drm_plane_state *state)
{
	struct drm_device *dev = state->state->dev;
	struct vc4_dev *vc4 = to_vc4_dev(dev);

	WARN_ON_ONCE(vc4->gen != VC4_GEN_6_C && vc4->gen != VC4_GEN_6_D);

	if (vc4->gen == VC4_GEN_6_D &&
	    (!state->fb->format->has_alpha ||
	     state->pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE))
		return VC4_SET_FIELD(SCALER6D_CTL0_ALPHA_MASK_FIXED,
				     SCALER6_CTL0_ALPHA_MASK);

	return VC4_SET_FIELD(SCALER6_CTL0_ALPHA_MASK_NONE, SCALER6_CTL0_ALPHA_MASK);
}

static int vc6_get_plane_idx(const struct hvs_format *format, int plane)
{
	if (!plane || !format->hvs6_swap_chroma_pointers)
		return plane;

	return (plane == 1) ? 2 : 1;
}

/* vc4_plane.c:1028-1081. It is in front of its caller, not in the upstream
 * place; the body is unchanged. */
static void vc4_plane_calc_load(struct drm_plane_state *state)
{
	unsigned int hvs_load_shift, vrefresh, i;
	struct drm_framebuffer *fb = state->fb;
	struct vc4_plane_state *vc4_state;
	struct drm_crtc_state *crtc_state;
	unsigned int vscale_factor;

	vc4_state = to_vc4_plane_state(state);
	crtc_state = drm_atomic_get_new_crtc_state(state->state, state->crtc);
	vrefresh = drm_mode_vrefresh(&crtc_state->adjusted_mode);

	/* The HVS is able to process 2 pixels/cycle when scaling the source,
	 * 4 pixels/cycle otherwise.
	 * Alpha blending step seems to be pipelined and it's always operating
	 * at 4 pixels/cycle, so the limiting aspect here seems to be the
	 * scaler block.
	 * HVS load is expressed in clk-cycles/sec (AKA Hz).
	 */
	if (vc4_state->x_scaling[0] != VC4_SCALING_NONE ||
	    vc4_state->x_scaling[1] != VC4_SCALING_NONE ||
	    vc4_state->y_scaling[0] != VC4_SCALING_NONE ||
	    vc4_state->y_scaling[1] != VC4_SCALING_NONE)
		hvs_load_shift = 1;
	else
		hvs_load_shift = 2;

	vc4_state->membus_load = 0;
	vc4_state->hvs_load = 0;
	for (i = 0; i < fb->format->num_planes; i++) {
		/* Even if the bandwidth/plane required for a single frame is
		 *
		 * (vc4_state->src_w[i] >> 16) * (vc4_state->src_h[i] >> 16) *
		 *  cpp * vrefresh
		 *
		 * when downscaling, we have to read more pixels per line in
		 * the time frame reserved for a single line, so the bandwidth
		 * demand can be punctually higher. To account for that, we
		 * calculate the down-scaling factor and multiply the plane
		 * load by this number. We're likely over-estimating the read
		 * demand, but that's better than under-estimating it.
		 */
		vscale_factor = DIV_ROUND_UP(vc4_state->src_h[i] >> 16,
					     vc4_state->crtc_h);
		vc4_state->membus_load += (vc4_state->src_w[i] >> 16) *
					  (vc4_state->src_h[i] >> 16) *
					  vscale_factor * fb->format->cpp[i];
		vc4_state->hvs_load += vc4_state->crtc_h * vc4_state->crtc_w;
	}

	vc4_state->hvs_load *= vrefresh;
	vc4_state->hvs_load >>= hvs_load_shift;
	vc4_state->membus_load *= vrefresh;
}

/*
 * Skips source lines for a vertical TPZ downscale of more than x3, to limit
 * SDRAM bandwidth. The skip is applied through the pitch or the tile line
 * skip field, so it is capped to what those hold, and to keep the chroma
 * downscaling.
 */
static int vc4_plane_set_vdownsample(struct drm_plane_state *state,
				     u32 max_pitch, u32 max_tile_skip)
{
	struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	struct drm_framebuffer *fb = state->fb;
	u64 mod = fourcc_mod_broadcom_mod(fb->modifier);
	u32 vds = 1, max;

	if (vc4_state->y_scaling[0] == VC4_SCALING_TPZ &&
	    vc4_state->src_h[0] / vc4_state->crtc_h > (3 << 16)) {
		vds = ((vc4_state->src_h[0] / (vc4_state->crtc_h * 3)) >> 16) + 1;

		if (mod == DRM_FORMAT_MOD_BROADCOM_SAND64 ||
		    mod == DRM_FORMAT_MOD_BROADCOM_SAND128 ||
		    mod == DRM_FORMAT_MOD_BROADCOM_SAND256)
			max = max_tile_skip;
		else if (mod == DRM_FORMAT_MOD_LINEAR)
			max = max_pitch / fb->pitches[0];
		else
			max = 1;
		if (fb->format->num_planes > 1)
			max = min(max, (vc4_state->src_h[1] / vc4_state->crtc_h) >> 16);
		vds = clamp_t(u32, max, 1, vds);
	}
	vc4_state->vdownsample = vds;

	for (int i = 0; i < 2; i++)
		if (vc4_state->y_scaling[i] == VC4_SCALING_TPZ &&
		    vc4_state->src_h[i] / vds / vc4_state->crtc_h >
		    FIELD_MAX(SCALER_TPZ0_SCALE_MASK))
			return -EINVAL;

	return 0;
}

static int vc6_plane_mode_set(struct drm_plane *plane,
			      struct drm_plane_state *state)
{
	struct drm_device *drm = plane->dev;
	struct vc4_dev *vc4 = to_vc4_dev(drm);
	struct vc4_plane_state *vc4_state = to_vc4_plane_state(state);
	struct drm_framebuffer *fb = state->fb;
	const struct hvs_format *format = vc4_get_hvs_format(fb->format->format);
	u64 base_format_mod = fourcc_mod_broadcom_mod(fb->modifier);
	int num_planes = fb->format->num_planes;
	u32 h_subsample = fb->format->hsub;
	u32 v_subsample = fb->format->vsub;
	bool mix_plane_alpha;
	bool covers_screen;
	u32 scl0, scl1, pitch[2];
	u32 tiling, src_x, src_y;
	u32 width, height;
	u32 hvs_format = format->hvs;
	u32 offsets[3] = { 0 };
	unsigned int rotation;
	int ret, i;

	if (vc4_state->dlist_initialized)
		return 0;

	ret = vc4_plane_setup_clipping_and_scaling(state);
	if (ret)
		return ret;

	if (state->fb->format->format == DRM_FORMAT_YUV444 ||
	    state->fb->format->format == DRM_FORMAT_YVU444) {
		/* Similar to YUV422 requiring the chroma scaler to always be
		 * enabled that is handled in vc4_plane_setup_clipping_and_scaling,
		 * GEN6 requires the scaler for the luma channel to be enabled
		 * for YUV444.
		 */
		if (vc4_state->x_scaling[0] == VC4_SCALING_NONE) {
			vc4_state->x_scaling[0] = VC4_SCALING_PPF;
			vc4_state->is_unity = false;
			vc4_state->is_yuv444_unity = true;
		}

		if (vc4_state->y_scaling[0] == VC4_SCALING_NONE) {
			vc4_state->y_scaling[0] = VC4_SCALING_PPF;
			vc4_state->is_unity = false;
		} else {
			/* Ensure that resizing vertically but not horizontally
			 * doesn't switch the scaling filter.
			 */
			vc4_state->is_yuv444_unity = false;
		}

	}

	if (!vc4_state->src_w[0] || !vc4_state->src_h[0] ||
	    !vc4_state->crtc_w || !vc4_state->crtc_h) {
		/* 0 source size probably means the plane is offscreen.
		 * 0 destination size is a redundant plane.
		 */
		vc4_state->dlist_initialized = 1;
		return 0;
	}

	/* Fetch every pixel the source rectangle touches, including partial ones */
	width = vc4_src_span(vc4_state->src_x, vc4_state->src_w[0]);
	height = vc4_src_span(vc4_state->src_y, vc4_state->src_h[0]);

	ret = vc4_plane_set_vdownsample(state, FIELD_MAX(SCALER6_PTR2_PITCH_MASK),
					FIELD_MAX(SCALER6_PTR2_TILE_LSKIP_MASK) + 1);
	if (ret)
		return ret;

	/* SCL1 is used for Cb/Cr scaling of planar formats.  For RGB
	 * and 4:4:4, scl1 should be set to scl0 so both channels of
	 * the scaler do the same thing.  For YUV, the Y plane needs
	 * to be put in channel 1 and Cb/Cr in channel 0, so we swap
	 * the scl fields here.
	 */
	if (num_planes == 1) {
		scl0 = vc4_get_scl_field(state, 0);
		scl1 = scl0;
	} else {
		scl0 = vc4_get_scl_field(state, 1);
		scl1 = vc4_get_scl_field(state, 0);
	}

	rotation = drm_rotation_simplify(state->rotation,
					 DRM_MODE_ROTATE_0 |
					 DRM_MODE_REFLECT_X |
					 DRM_MODE_REFLECT_Y);

	/* We must point to the last line when Y reflection is enabled. */
	src_y = vc4_state->src_y >> 16;
	if (rotation & DRM_MODE_REFLECT_Y)
		src_y += height - 1;

	src_x = vc4_state->src_x >> 16;

	switch (base_format_mod) {
	case DRM_FORMAT_MOD_LINEAR:
		tiling = SCALER6_CTL0_ADDR_MODE_LINEAR;

		/* Adjust the base pointer to the first pixel to be scanned
		 * out.
		 */
		for (i = 0; i < num_planes; i++) {
			offsets[i] += src_y / (i ? v_subsample : 1) * fb->pitches[i];
			offsets[i] += src_x / (i ? h_subsample : 1) * fb->format->cpp[i];
		}

		break;

	case DRM_FORMAT_MOD_BROADCOM_SAND128:
	case DRM_FORMAT_MOD_BROADCOM_SAND256: {
		uint32_t param = fourcc_mod_broadcom_param(fb->modifier);
		unsigned int tile_width = 0;
		u32 components_per_word;
		u32 starting_offset;
		u32 fetch_count;

		if (param > SCALER_TILE_HEIGHT_MASK) {
			DRM_DEBUG_KMS("SAND height too large (%d)\n",
				      param);
			return -EINVAL;
		}

		if (fb->format->format == DRM_FORMAT_P030) {
			hvs_format = HVS_PIXEL_FORMAT_YCBCR_10BIT;
			tiling = SCALER6_CTL0_ADDR_MODE_128B;
			tile_width = 128;
		} else {
			hvs_format = HVS_PIXEL_FORMAT_YCBCR_YUV420_2PLANE;

			switch (base_format_mod) {
			case DRM_FORMAT_MOD_BROADCOM_SAND128:
				tiling = SCALER6_CTL0_ADDR_MODE_128B;
				tile_width = 128;
				break;
			case DRM_FORMAT_MOD_BROADCOM_SAND256:
				tiling = SCALER6_CTL0_ADDR_MODE_256B;
				tile_width = 256;
				break;
			default:
				return -EINVAL;
			}
		}

		components_per_word = fb->format->format == DRM_FORMAT_P030 ? 24 : 32;
		starting_offset = src_x % components_per_word;
		fetch_count = (width + starting_offset + components_per_word - 1) /
			components_per_word;

		/* Adjust the base pointer to the first pixel to be scanned
		 * out.
		 *
		 * For P030, y_ptr [31:4] is the 128bit word for the start pixel
		 * y_ptr [3:0] is the pixel (0-11) contained within that 128bit
		 * word that should be taken as the first pixel.
		 * Ditto uv_ptr [31:4] vs [3:0], however [3:0] contains the
		 * element within the 128bit word, eg for pixel 3 the value
		 * should be 6.
		 */
		for (i = 0; i < num_planes; i++) {
			u32 tile, x_off, pix_per_tile;

			switch (param) {
			case 0:
				pitch[i] = fb->pitches[i];
				break;
			default:
				pitch[i] = VC4_SET_FIELD(param, SCALER_TILE_HEIGHT);
				break;
			}

			if (fb->format->format == DRM_FORMAT_P030) {
				/*
				 * Spec says: bits [31:5] of the given address
				 * should point to the 256-bit word containing
				 * the desired starting pixel, and bits[4:0]
				 * should be between 0 and 23, indicating which
				 * of the 24-pixels in that 256-bit word is the
				 * first pixel to be used
				 */
				u32 remaining_pixels = src_x % 96;
				u32 aligned = remaining_pixels / 24;
				u32 last_bits = remaining_pixels % 24;

				x_off = aligned * 32 + last_bits;
				pix_per_tile = 96;
			} else {
				pix_per_tile = tile_width / fb->format->cpp[0];
				x_off = (src_x % pix_per_tile) /
					(i ? h_subsample : 1) *
					fb->format->cpp[i];
			}

			tile = src_x / pix_per_tile;

			offsets[i] += pitch[i] * tile * tile_width;
			offsets[i] += src_y / (i ? v_subsample : 1) * tile_width;
			offsets[i] += x_off & ~(i ? 1 : 0);

			/*
			 * Finished using the pitch as a pitch, so pack it as the
			 * register value.
			 */
			pitch[i] = VC4_SET_FIELD(pitch[i], SCALER6_PTR2_TILE_HEIGHT) |
				   VC4_SET_FIELD(fetch_count - 1,
						 SCALER6_PTR2_TILE_FETCH_COUNT) |
				   VC4_SET_FIELD(vc4_state->vdownsample - 1,
						 SCALER6_PTR2_TILE_LSKIP);
		}

		break;
	}

	default:
		DRM_DEBUG_KMS("Unsupported FB tiling flag 0x%16llx",
			      (long long)fb->modifier);
		return -EINVAL;
	}

	/* for YUV444 hardware wants double the width, otherwise it doesn't
	 * fetch full width of chroma
	 */
	if (format->drm == DRM_FORMAT_YUV444 || format->drm == DRM_FORMAT_YVU444)
		width <<= 1;

	/* Don't waste cycles mixing with plane alpha if the set alpha
	 * is opaque or there is no per-pixel alpha information.
	 * In any case we use the alpha property value as the fixed alpha.
	 */
	mix_plane_alpha = state->alpha != DRM_BLEND_ALPHA_OPAQUE &&
			  fb->format->has_alpha &&
			  state->pixel_blend_mode != DRM_MODE_BLEND_PIXEL_NONE;

	/* Control Word 0: Scaling Configuration & Element Validity*/
	vc4_dlist_write(vc4_state,
			SCALER6_CTL0_VALID |
			VC4_SET_FIELD(tiling, SCALER6_CTL0_ADDR_MODE) |
			vc4_hvs6_get_alpha_mask_mode(state) |
			(vc4_state->is_unity ? SCALER6_CTL0_UNITY : 0) |
			VC4_SET_FIELD(format->pixel_order_hvs5, SCALER6_CTL0_ORDERRGBA) |
			VC4_SET_FIELD(scl1, SCALER6_CTL0_SCL1_MODE) |
			VC4_SET_FIELD(scl0, SCALER6_CTL0_SCL0_MODE) |
			VC4_SET_FIELD(hvs_format, SCALER6_CTL0_PIXEL_FORMAT));

	/* Position Word 0: Image Position */
	vc4_state->pos0_offset = vc4_state->dlist_count;
	vc4_dlist_write(vc4_state,
			VC4_SET_FIELD(vc4_state->crtc_y, SCALER6_POS0_START_Y) |
			(rotation & DRM_MODE_REFLECT_X ? SCALER6_POS0_HFLIP : 0) |
			VC4_SET_FIELD(vc4_state->crtc_x, SCALER6_POS0_START_X));

	/* Control Word 2: Alpha Value & CSC */
	vc4_dlist_write(vc4_state,
			vc6_plane_get_csc_mode(vc4_state) |
			vc4_hvs5_get_alpha_blend_mode(state) |
			(mix_plane_alpha ? SCALER6_CTL2_ALPHA_MIX : 0) |
			VC4_SET_FIELD(state->alpha >> 4, SCALER5_CTL2_ALPHA));

	/* Position Word 1: Scaled Image Dimensions */
	if (!vc4_state->is_unity)
		vc4_dlist_write(vc4_state,
				VC4_SET_FIELD(vc4_state->crtc_h - 1,
					      SCALER6_POS1_SCL_LINES) |
				VC4_SET_FIELD(vc4_state->crtc_w - 1,
					      SCALER6_POS1_SCL_WIDTH));

	/* Position Word 2: Source Image Size */
	vc4_state->pos2_offset = vc4_state->dlist_count;
	vc4_dlist_write(vc4_state,
			VC4_SET_FIELD((height / vc4_state->vdownsample) - 1,
				      SCALER6_POS2_SRC_LINES) |
			VC4_SET_FIELD(width - 1,
				      SCALER6_POS2_SRC_WIDTH));

	/* Position Word 3: Context */
	vc4_dlist_write(vc4_state, 0xc0c0c0c0);

	/*
	 * TODO: This only covers Raster Scan Order planes
	 */
	for (i = 0; i < num_planes; i++) {
		int idx = vc6_get_plane_idx(format, i);
		struct drm_gem_dma_object *bo =
			drm_fb_dma_get_gem_obj(fb, idx);
		dma_addr_t paddr = bo->dma_addr + fb->offsets[idx] + offsets[idx];

		/* Pointer Word 0 */
		vc4_state->ptr0_offset[i] = vc4_state->dlist_count;
		if (!i)
			vc4_state->ptr0_src_offset = offsets[idx];
		vc4_dlist_write(vc4_state,
				(rotation & DRM_MODE_REFLECT_Y ? SCALER6_PTR0_VFLIP : 0) |
				/*
				 * The UPM buffer will be allocated in
				 * vc6_plane_allocate_upm().
				 */
				VC4_SET_FIELD(upper_32_bits(paddr) & 0xff,
					      SCALER6_PTR0_UPPER_ADDR));

		/* Pointer Word 1 */
		vc4_dlist_write(vc4_state, lower_32_bits(paddr));

		/* Pointer Word 2 */
		if (base_format_mod != DRM_FORMAT_MOD_BROADCOM_SAND128 &&
		    base_format_mod != DRM_FORMAT_MOD_BROADCOM_SAND256) {
			vc4_dlist_write(vc4_state,
					VC4_SET_FIELD((fb->pitches[i] * vc4_state->vdownsample),
						      SCALER6_PTR2_PITCH));
		} else {
			vc4_dlist_write(vc4_state, pitch[i]);
		}
	}

	/*
	 * Palette Word 0
	 * TODO: We're not using the palette mode
	 */

	/*
	 * Trans Word 0
	 * TODO: It's only relevant if we set the trans_rgb bit in the
	 * control word 0, and we don't at the moment.
	 */

	vc4_state->lbm_offset = 0;

	if (!vc4_state->is_unity || fb->format->is_yuv) {
		/*
		 * Reserve a slot for the LBM Base Address. The real value will
		 * be set when calling vc4_plane_allocate_lbm().
		 */
		if (vc4_state->y_scaling[0] != VC4_SCALING_NONE ||
		    vc4_state->y_scaling[1] != VC4_SCALING_NONE) {
			vc4_state->lbm_offset = vc4_state->dlist_count;
			vc4_dlist_counter_increment(vc4_state);
		}

		if (vc4_state->x_scaling[0] != VC4_SCALING_NONE ||
		    vc4_state->x_scaling[1] != VC4_SCALING_NONE ||
		    vc4_state->y_scaling[0] != VC4_SCALING_NONE ||
		    vc4_state->y_scaling[1] != VC4_SCALING_NONE) {
			if (num_planes > 1)
				/*
				 * Emit Cb/Cr as channel 0 and Y as channel
				 * 1. This matches how we set up scl0/scl1
				 * above.
				 */
				vc4_write_scaling_parameters(state, 1);

			vc4_write_scaling_parameters(state, 0);
		}

		/*
		 * If any PPF setup was done, then all the kernel
		 * pointers get uploaded.
		 */
		if (vc4_state->x_scaling[0] == VC4_SCALING_PPF ||
		    vc4_state->y_scaling[0] == VC4_SCALING_PPF ||
		    vc4_state->x_scaling[1] == VC4_SCALING_PPF ||
		    vc4_state->y_scaling[1] == VC4_SCALING_PPF) {
			struct drm_mm_node *filter;

			switch (state->scaling_filter) {
			case DRM_SCALING_FILTER_DEFAULT:
			default:
				filter = &vc4->hvs->mitchell_netravali_filter;
				break;
			case DRM_SCALING_FILTER_NEAREST_NEIGHBOR:
				filter = &vc4->hvs->nearest_neighbour_filter;
				break;
			}
			if (vc4_state->is_yuv444_unity)
				filter = &vc4->hvs->nearest_neighbour_filter;

			u32 kernel = VC4_SET_FIELD(filter->start,
						   SCALER_PPF_KERNEL_OFFSET);

			/* HPPF plane 0 */
			vc4_dlist_write(vc4_state, kernel);
			/* VPPF plane 0 */
			vc4_dlist_write(vc4_state, kernel);
			/* HPPF plane 1 */
			vc4_dlist_write(vc4_state, kernel);
			/* VPPF plane 1 */
			vc4_dlist_write(vc4_state, kernel);
		}
	}

	vc4_dlist_write(vc4_state, SCALER6_CTL0_END);

	vc4_state->dlist[0] |=
		VC4_SET_FIELD(vc4_state->dlist_count, SCALER6_CTL0_NEXT);

	/* crtc_* are already clipped coordinates. */
	covers_screen = vc4_state->crtc_x == 0 && vc4_state->crtc_y == 0 &&
			vc4_state->crtc_w == state->crtc->mode.hdisplay &&
			vc4_state->crtc_h == state->crtc->mode.vdisplay;

	/*
	 * Background fill might be necessary when the plane has per-pixel
	 * alpha content or a non-opaque plane alpha and could blend from the
	 * background or does not cover the entire screen.
	 */
	vc4_state->needs_bg_fill = fb->format->has_alpha || !covers_screen ||
				   state->alpha != DRM_BLEND_ALPHA_OPAQUE;

	/*
	 * Flag the dlist as initialized to avoid checking it twice in case
	 * the async update check already called vc4_plane_mode_set() and
	 * decided to fallback to sync update because async update was not
	 * possible.
	 */
	vc4_state->dlist_initialized = 1;

	vc4_plane_calc_load(state);

	drm_dbg_driver(drm, "[PLANE:%d:%s] Computed DLIST size: %u\n",
		       plane->base.id, plane->name, vc4_state->dlist_count);

	return 0;
}

/* ------------------------------------------------------------------------
 * Entry point 1: the dlist of a plane
 *
 * Assembles a plane state from the inputs, calls vc6_plane_mode_set and returns
 * the dlist words it built. `CrefPlaneInput` in src/lib.rs is the same struct.
 * ---------------------------------------------------------------------- */
struct cref_plane_input {
	u32 fourcc;
	u64 modifier;
	u32 pitches[DRM_FORMAT_MAX_PLANES];
	u32 offsets[DRM_FORMAT_MAX_PLANES];
	u64 paddrs[DRM_FORMAT_MAX_PLANES];
	u32 fb_width, fb_height;
	/* The clipped rectangles: source in 16.16, destination in pixels. */
	u32 src_x, src_y, src_w, src_h;
	int crtc_x, crtc_y;
	u32 crtc_w, crtc_h;
	u32 mode_hdisplay, mode_vdisplay;
	u16 alpha;
	u16 pixel_blend_mode;
	u32 rotation;
	int scaling_filter;
	int color_encoding;
	int color_range;
	u32 chroma_siting_h, chroma_siting_v;
	/* `hvs->mitchell_netravali_filter.start`: the offset in dlist RAM of the
	 * default PPF kernel (vc4_hvs.c:2778-2780). */
	u32 filter_kernel_offset;
	/* `hvs->nearest_neighbour_filter.start`: the second kernel
	 * (vc4_hvs.c:2783-2785), used with `scaling_filter ==
	 * DRM_SCALING_FILTER_NEAREST_NEIGHBOR` or `is_yuv444_unity`
	 * (vc4_plane.c:2375-2392). Pass a value other than
	 * `filter_kernel_offset` to see which one was chosen. */
	u32 nearest_kernel_offset;
	int gen; /* VC4_GEN_6_C or VC4_GEN_6_D */
	/* drm_format_info fields. Upstream reads them from the table of the DRM
	 * core; the caller passes them, so both builders get the same values. */
	u8 num_planes, hsub, vsub;
	u8 is_yuv, has_alpha;
	/* drm_format_info::cpp[] (drm_fourcc.c:279 for NV12 = {1,2,0}, :356 for
	 * P030 = char_per_block {4,8,0}). The SAND arm for formats other than
	 * P030 divides by cpp[0] (vc4_plane.c:2204), so it must not be 0. */
	u8 cpp[DRM_FORMAT_MAX_PLANES];
	/* The two UPM fields of each memory plane that vc6_plane_allocate_upm
	 * gets from its drm_mm and ida (vc4_plane.c:1250-1256). The allocator is
	 * device state, so the caller passes the same values to both builders. */
	u32 upm_base_words[DRM_FORMAT_MAX_PLANES];
	u32 upm_handle_field[DRM_FORMAT_MAX_PLANES];
	/* The request before the clip, `drm_plane_state.src_w` (16.16) and
	 * `.crtc_w` (drm_plane.h:121, :107). vc4_lbm_channel_size reads `crtc_w`
	 * (vc4_plane.c:900-905) where every other function reads the clipped
	 * rectangle above. Upstream reads `src_w` nowhere; it is here so that a
	 * test can show that. For a plane that is not clipped, pass `src_w` and
	 * `crtc_w` again. */
	u32 unclipped_src_w, unclipped_crtc_w;
};

struct cref_plane_output {
	u32 dlist_count;
	u32 pos0_offset, pos2_offset, lbm_offset;
	u32 ptr0_offset[DRM_FORMAT_MAX_PLANES];
	int is_unity, is_yuv, needs_bg_fill;
	int warn_count;
	int rc;
	/* vc4_lbm_size (vc4_plane.c:937-951), in LBM units. */
	u32 lbm_size;
	/* vc6_upm_size (vc4_plane.c:953-980) per memory plane, in bytes. */
	u32 upm_size[DRM_FORMAT_MAX_PLANES];
	/* vc4_state->upm_buffer_lines as vc6_plane_allocate_upm sets it. */
	u32 upm_buffer_lines;
	/* The size vc4_plane_allocate_lbm asks lbm_mm for (vc4_plane.c:1096-1107). */
	u32 lbm_alloc_size;
	/* vc4_state->ptr0_src_offset, which vc4_plane_async_set_fb adds to the
	 * new framebuffer's address (7.4.0 vc4_plane.c:2305-2306, :2540-2541). */
	u32 ptr0_src_offset;
	/* vc4_state->x_scaling[] | y_scaling[] as `enum vc4_scaling_mode`. */
	u8 x_scaling[2], y_scaling[2];
};

/* CrefPlaneInput and CrefPlaneOutput in src/lib.rs assert the same sizes, so
 * that a field added on one side only fails the build. */
_Static_assert(sizeof(struct cref_plane_input) == 224,
	       "cref_plane_input layout drifted from CrefPlaneInput");
_Static_assert(sizeof(struct cref_plane_output) == 88,
	       "cref_plane_output layout drifted from CrefPlaneOutput");

int cref_vc6_plane_dlist(const struct cref_plane_input *in, u32 *words,
			 u32 max_words, struct cref_plane_output *out)
{
	static _Thread_local struct drm_format_info fmt;
	static _Thread_local struct drm_framebuffer fb;
	static _Thread_local struct vc4_plane_state vs;
	static _Thread_local struct drm_plane pl;
	static _Thread_local struct drm_crtc crtc;
	static _Thread_local struct drm_device dev;
	static _Thread_local struct drm_atomic_state ast;
	static _Thread_local struct vc4_hvs hvs;
	const struct hvs_format *hf;
	unsigned int i;
	int rc;

	if (!in || !words || !out)
		return -EINVAL;

	memset(&vs, 0, sizeof(vs));
	memset(&fb, 0, sizeof(fb));
	memset(&fmt, 0, sizeof(fmt));
	memset(out, 0, sizeof(*out));
	/* vc4_plane_calc_load reads the CRTC state, and this entry point has no
	 * timings for it. Zero it, or the mode of an earlier
	 * cref_vc4_plane_calc_load call would stay. With vrefresh 0 both loads
	 * are 0; no dlist word depends on them. */
	memset(&cref_crtc_state, 0, sizeof(cref_crtc_state));
	cref_warn_count = 0;

	hf = vc4_get_hvs_format(in->fourcc);
	if (!hf)
		return -EINVAL;

	fmt.format = in->fourcc;
	fmt.num_planes = in->num_planes;
	fmt.hsub = in->hsub;
	fmt.vsub = in->vsub;
	fmt.is_yuv = !!in->is_yuv;
	fmt.has_alpha = !!in->has_alpha;
	for (i = 0; i < DRM_FORMAT_MAX_PLANES; i++)
		fmt.cpp[i] = in->cpp[i];

	fb.format = &fmt;
	fb.modifier = in->modifier;
	fb.width = in->fb_width;
	fb.height = in->fb_height;
	for (i = 0; i < DRM_FORMAT_MAX_PLANES; i++) {
		fb.pitches[i] = in->pitches[i];
		fb.offsets[i] = in->offsets[i];
		cref_gem_objs[i].dma_addr = in->paddrs[i];
	}

	hvs.mitchell_netravali_filter.start = in->filter_kernel_offset;
	hvs.nearest_neighbour_filter.start = in->nearest_kernel_offset;
	cref_vc4_dev.gen = in->gen;
	cref_vc4_dev.hvs = &hvs;
	dev.dev = 0;
	ast.dev = &dev;
	pl.dev = &dev;
	pl.base.id = 0;
	pl.name = "cref";
	crtc.dev = &dev;
	crtc.mode.hdisplay = in->mode_hdisplay;
	crtc.mode.vdisplay = in->mode_vdisplay;

	vs.base.fb = &fb;
	vs.base.plane = &pl;
	vs.base.crtc = &crtc;
	vs.base.state = &ast;
	vs.base.alpha = in->alpha;
	vs.base.pixel_blend_mode = in->pixel_blend_mode;
	vs.base.rotation = in->rotation;
	vs.base.scaling_filter = in->scaling_filter;
	vs.base.color_encoding = (enum drm_color_encoding)in->color_encoding;
	vs.base.color_range = (enum drm_color_range)in->color_range;
	vs.base.chroma_siting_h = in->chroma_siting_h;
	vs.base.chroma_siting_v = in->chroma_siting_v;

	/* The request before the clip; only vc4_lbm_channel_size reads `crtc_w`
	 * (vc4_plane.c:900-905). */
	vs.base.src_w = in->unclipped_src_w;
	vs.base.crtc_w = in->unclipped_crtc_w;

	/* The clipped state, see the file header. */
	vs.src_x = in->src_x;
	vs.src_y = in->src_y;
	vs.src_w[0] = in->src_w;
	vs.src_h[0] = in->src_h;
	vs.crtc_x = in->crtc_x;
	vs.crtc_y = in->crtc_y;
	vs.crtc_w = in->crtc_w;
	vs.crtc_h = in->crtc_h;

	vs.dlist_size = max_words;
	vs.dlist = words;
	vs.dlist_count = 0;
	vs.dlist_initialized = 0;

	rc = vc6_plane_mode_set(&pl, &vs.base);

	/*
	 * vc4_plane_atomic_check (vc4_plane.c:2476-2488) allocates the LBM and
	 * the UPM next, unless the plane has a zero size. Done here: the sizes,
	 * and the OR into the PTR0 words (:1250-1256). The result of the ida and
	 * drm_mm comes from the caller in `upm_base_words` and
	 * `upm_handle_field`.
	 */
	if (!rc && vs.src_w[0] && vs.src_h[0] && vs.crtc_w && vs.crtc_h) {
		out->lbm_size = vc4_lbm_size(&vs.base);
		out->lbm_alloc_size = vc4_plane_lbm_alloc_size(&vs.base);

		/* vc4_plane.c:1195 */
		vs.upm_buffer_lines = SCALER6_PTR0_UPM_BUFF_SIZE_2_LINES;
		for (i = 0; i < fmt.num_planes; i++) {
			out->upm_size[i] = (u32)vc6_upm_size(&vs.base, i);
			/* vc4_plane.c:1250-1256 */
			vs.dlist[vs.ptr0_offset[i]] |=
				VC4_SET_FIELD(in->upm_base_words[i],
					      SCALER6_PTR0_UPM_BASE) |
				VC4_SET_FIELD(in->upm_handle_field[i],
					      SCALER6_PTR0_UPM_HANDLE) |
				VC4_SET_FIELD(vs.upm_buffer_lines,
					      SCALER6_PTR0_UPM_BUFF_SIZE);
		}
	}
	out->upm_buffer_lines = vs.upm_buffer_lines;

	out->rc = rc;
	out->dlist_count = vs.dlist_count;
	out->pos0_offset = vs.pos0_offset;
	out->pos2_offset = vs.pos2_offset;
	out->lbm_offset = vs.lbm_offset;
	for (i = 0; i < DRM_FORMAT_MAX_PLANES; i++)
		out->ptr0_offset[i] = vs.ptr0_offset[i];
	out->ptr0_src_offset = vs.ptr0_src_offset;
	for (i = 0; i < 2; i++) {
		out->x_scaling[i] = vs.x_scaling[i];
		out->y_scaling[i] = vs.y_scaling[i];
	}
	out->is_unity = vs.is_unity;
	out->is_yuv = vs.is_yuv;
	out->needs_bg_fill = vs.needs_bg_fill;
	out->warn_count = cref_warn_count;
	return rc;
}

/* ------------------------------------------------------------------------
 * Entry point 2: vc4_plane_calc_load alone
 *
 * Entry point 1 calls it with a zeroed mode, so both loads are 0 there. This
 * one passes a mode; it is the reference for `pigra_hvs::load`.
 * ---------------------------------------------------------------------- */
struct cref_load_input {
	/* vc4_state->src_w[]/src_h[], 16.16 (vc4_drv.h:479) */
	u32 src_w[2];
	u32 src_h[2];
	/* vc4_state->crtc_w/crtc_h (vc4_drv.h:475) */
	u32 crtc_w, crtc_h;
	/* crtc_state->adjusted_mode, the five fields drm_mode_vrefresh reads */
	u32 mode_clock_khz;
	u32 mode_htotal, mode_vtotal;
	u32 mode_flags, mode_vscan;
	/* fb->format->num_planes and ->cpp[] */
	u8 num_planes;
	u8 cpp[DRM_FORMAT_MAX_PLANES];
	/* vc4_state->x_scaling[]/y_scaling[] as enum vc4_scaling_mode ordinals */
	u8 x_scaling[2];
	u8 y_scaling[2];
};

struct cref_load_output {
	u64 hvs_load;
	u64 membus_load;
	/* drm_mode_vrefresh of the mode: tells a wrong refresh rate from a wrong
	 * load. */
	u32 vrefresh;
};

_Static_assert(sizeof(struct cref_load_input) == 56,
	       "cref_load_input layout drifted from CrefLoadInput");
_Static_assert(sizeof(struct cref_load_output) == 24,
	       "cref_load_output layout drifted from CrefLoadOutput");

int cref_vc4_plane_calc_load(const struct cref_load_input *in,
			     struct cref_load_output *out)
{
	static _Thread_local struct drm_format_info fmt;
	static _Thread_local struct drm_framebuffer fb;
	static _Thread_local struct vc4_plane_state vs;
	static _Thread_local struct drm_crtc crtc;
	unsigned int i;

	if (!in || !out)
		return -EINVAL;
	/* Upstream does not reach calc_load with a zero destination: the
	 * *_plane_mode_set functions return before it (vc4_plane.c:2068 for VC6,
	 * :1491 for VC4 and VC5), so its division by crtc_h is safe. The Rust
	 * side returns ZeroDimension for the same input. */
	if (!in->crtc_w || !in->crtc_h)
		return -EINVAL;

	memset(&vs, 0, sizeof(vs));
	memset(&fb, 0, sizeof(fb));
	memset(&fmt, 0, sizeof(fmt));
	memset(&cref_crtc_state, 0, sizeof(cref_crtc_state));
	memset(out, 0, sizeof(*out));

	fmt.num_planes = in->num_planes;
	for (i = 0; i < DRM_FORMAT_MAX_PLANES; i++)
		fmt.cpp[i] = in->cpp[i];
	fb.format = &fmt;

	vs.base.fb = &fb;
	vs.base.crtc = &crtc;
	vs.base.state = 0;
	for (i = 0; i < 2; i++) {
		vs.src_w[i] = in->src_w[i];
		vs.src_h[i] = in->src_h[i];
		vs.x_scaling[i] = (enum vc4_scaling_mode)in->x_scaling[i];
		vs.y_scaling[i] = (enum vc4_scaling_mode)in->y_scaling[i];
	}
	vs.crtc_w = (int)in->crtc_w;
	vs.crtc_h = (int)in->crtc_h;

	cref_crtc_state.adjusted_mode.clock = (int)in->mode_clock_khz;
	cref_crtc_state.adjusted_mode.htotal = (int)in->mode_htotal;
	cref_crtc_state.adjusted_mode.vtotal = (int)in->mode_vtotal;
	cref_crtc_state.adjusted_mode.vscan = (int)in->mode_vscan;
	cref_crtc_state.adjusted_mode.flags = in->mode_flags;

	vc4_plane_calc_load(&vs.base);

	out->hvs_load = vs.hvs_load;
	out->membus_load = vs.membus_load;
	out->vrefresh = (u32)drm_mode_vrefresh(&cref_crtc_state.adjusted_mode);
	return 0;
}

/* ------------------------------------------------------------------------
 * Entry point 3: the PPF filter kernels
 *
 * vc4_hvs.c:501-559: the macros that pack the coefficients and the two tables
 * that vc4_hvs_bind uploads (:2778-2785). The entry point is the copy loop of
 * vc4_hvs_write_linear_kernel (:568-569) into a buffer of the caller instead of
 * `hvs->dlist + space->start`. The drm_mm node is device state and left out.
 * ---------------------------------------------------------------------- */
/* The filter kernel is composed of dwords each containing 3 9-bit
 * signed integers packed next to each other.
 */
#define VC4_INT_TO_COEFF(coeff) (coeff & 0x1ff)
#define VC4_PPF_FILTER_WORD(c0, c1, c2)				\
	((((c0) & 0x1ff) << 0) |				\
	 (((c1) & 0x1ff) << 9) |				\
	 (((c2) & 0x1ff) << 18))

/* The PPF is a 4-tap filter with 64 phases, of which only 8 key phases
 * (at 0, 1/8, ..., 7/8 of a source pixel) are stored; the hardware
 * linearly interpolates the rest.  The 32 coefficients are indexed
 * tap * 8 + phase, taps ordered +2, +1, 0, -1 from the sample point.
 *
 * The whole filter kernel is arranged as the coefficients 0-16 going
 * up, then a pad, then 17-31 going down and reversed within the
 * dwords.
 */
#define VC4_KERNEL(c0, c1, c2, c3, c4, c5, c6, c7, c8, c9, c10, c11,	\
		   c12, c13, c14, c15, c16, c17, c18, c19, c20, c21,	\
		   c22, c23, c24, c25, c26, c27, c28, c29, c30, c31)	\
	{VC4_PPF_FILTER_WORD(c0, c1, c2),				\
	 VC4_PPF_FILTER_WORD(c3, c4, c5),				\
	 VC4_PPF_FILTER_WORD(c6, c7, c8),				\
	 VC4_PPF_FILTER_WORD(c9, c10, c11),				\
	 VC4_PPF_FILTER_WORD(c12, c13, c14),				\
	 VC4_PPF_FILTER_WORD(c15, c16, 0),				\
	 VC4_PPF_FILTER_WORD(c19, c18, c17),				\
	 VC4_PPF_FILTER_WORD(c22, c21, c20),				\
	 VC4_PPF_FILTER_WORD(c25, c24, c23),				\
	 VC4_PPF_FILTER_WORD(c28, c27, c26),				\
	 VC4_PPF_FILTER_WORD(c31, c30, c29)}

/* A linear phase kernel is symmetrical at the boundary between 15 and
 * 16, so only the first half need be given.
 */
#define VC4_LINEAR_PHASE_KERNEL(c0, c1, c2, c3, c4, c5, c6, c7, c8,	\
				c9, c10, c11, c12, c13, c14, c15)	\
	VC4_KERNEL(c0, c1, c2, c3, c4, c5, c6, c7, c8, c9, c10, c11,	\
		   c12, c13, c14, c15, c15, c14, c13, c12, c11, c10,	\
		   c9, c8, c7, c6, c5, c4, c3, c2, c1, c0)

#define VC4_KERNEL_DWORDS 11

/* Recommended B=1/3, C=1/3 filter choice from Mitchell/Netravali.
 * http://www.cs.utexas.edu/~fussell/courses/cs384g/lectures/mitchell/Mitchell.pdf
 *
 * Tabulated at the key phases the hardware actually uses, so it is not
 * linear phase: a symmetric table would have to put the key phases at
 * (p + 1/2) / 8, half a key phase late.
 */
static const u32 mitchell_netravali_1_3_1_3_kernel[] =
	VC4_KERNEL(0, -1, -4, -7, -9, -9, -6, 1,
		   14, 36, 66, 101, 137, 171, 200, 220,
		   228, 220, 200, 171, 137, 101, 66, 36,
		   14, 1, -6, -9, -9, -7, -4, -1);
static const u32 nearest_neighbour_kernel[] =
	VC4_LINEAR_PHASE_KERNEL(0, 0, 0, 0, 0, 0, 0, 0,
				1, 1, 1, 1, 255, 255, 255, 255);

/* Selects the table. */
#define CREF_KERNEL_MITCHELL_NETRAVALI 0
#define CREF_KERNEL_NEAREST_NEIGHBOUR 1

_Static_assert(sizeof(mitchell_netravali_1_3_1_3_kernel) == VC4_KERNEL_DWORDS * sizeof(u32),
	       "VC4_KERNEL packs 11 words");
_Static_assert(sizeof(nearest_neighbour_kernel) == VC4_KERNEL_DWORDS * sizeof(u32),
	       "VC4_LINEAR_PHASE_KERNEL packs 11 words");

/* Fills dst_kernel[0..VC4_KERNEL_DWORDS] with the words upstream writes.
 * Returns their number, or -EINVAL for an unknown table or a NULL buffer. */
int cref_vc4_hvs_upload_linear_kernel(u32 *dst_kernel, int which)
{
	const u32 *kernel;
	int i;

	if (!dst_kernel)
		return -EINVAL;
	if (which == CREF_KERNEL_MITCHELL_NETRAVALI)
		kernel = mitchell_netravali_1_3_1_3_kernel;
	else if (which == CREF_KERNEL_NEAREST_NEIGHBOUR)
		kernel = nearest_neighbour_kernel;
	else
		return -EINVAL;

	/* vc4_hvs.c:568-569 */
	for (i = 0; i < VC4_KERNEL_DWORDS; i++)
		dst_kernel[i] = kernel[i];

	return VC4_KERNEL_DWORDS;
}

/* ------------------------------------------------------------------------
 * Entry points 4 to 7: the format and modifier tables
 *
 * The formats and modifiers a plane advertises and the pairs the driver
 * accepts, for crates/pigra-hvs/tests/format_matrix_cref.rs. The Rust driver
 * lists the same formats and modifiers. Copied:
 *   - vc4_format_mod_supported, vc4_plane.c:2755-2831;
 *   - from vc4_plane_init, modifiers[] (:2852-2859) and the generation filter
 *     over hvs_formats[] (:2861-2869);
 *   - the rows of drm_fourcc.c formats[] (:177) for the 45 formats of
 *     hvs_formats[], each with its line: the drm_format_info that
 *     vc6_plane_mode_set gets as fb->format.
 * hvs_formats[] is the table above.
 * ---------------------------------------------------------------------- */
/* include/uapi/drm/drm_fourcc.h: names that only the tables below use. */
#define DRM_FORMAT_RGBX1010102	fourcc_code('R', 'X', '3', '0') /* drm_fourcc.h:187 */
#define DRM_FORMAT_BGRX1010102	fourcc_code('B', 'X', '3', '0') /* :188 */
#define DRM_FORMAT_RGBA1010102	fourcc_code('R', 'A', '3', '0') /* :192 */
#define DRM_FORMAT_BGRA1010102	fourcc_code('B', 'A', '3', '0') /* :193 */
#define DRM_FORMAT_RESERVED	      ((1ULL << 56) - 1)	/* :493 */
#define DRM_FORMAT_MOD_INVALID	fourcc_mod_code(NONE, DRM_FORMAT_RESERVED) /* :544 */
#define DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED fourcc_mod_code(BROADCOM, 1) /* :1119 */
#define DRM_FORMAT_MOD_BROADCOM_SAND64_COL_HEIGHT(v) \
	fourcc_mod_broadcom_code(3, v)				/* :1151-1152 */
#define DRM_FORMAT_MOD_BROADCOM_SAND128_COL_HEIGHT(v) \
	fourcc_mod_broadcom_code(4, v)				/* :1153-1154 */
#define DRM_FORMAT_MOD_BROADCOM_SAND256_COL_HEIGHT(v) \
	fourcc_mod_broadcom_code(5, v)				/* :1155-1156 */

static bool vc4_format_mod_supported(struct drm_plane *plane,
				     uint32_t format,
				     uint64_t modifier)
{
	struct vc4_dev *vc4 = to_vc4_dev(plane->dev);

	/* vc6_plane_mode_set() only handles linear, SAND128 and SAND256 */
	if (vc4->gen >= VC4_GEN_6_C &&
	    (modifier == DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED ||
	     fourcc_mod_broadcom_mod(modifier) == DRM_FORMAT_MOD_BROADCOM_SAND64))
		return false;

	/* Support T_TILING for RGB formats only. */
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_RGB565:
	case DRM_FORMAT_BGR565:
	case DRM_FORMAT_ARGB1555:
	case DRM_FORMAT_XRGB1555:
		switch (fourcc_mod_broadcom_mod(modifier)) {
		case DRM_FORMAT_MOD_LINEAR:
		case DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED:
			return true;
		default:
			return false;
		}
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_NV21:
		switch (fourcc_mod_broadcom_mod(modifier)) {
		case DRM_FORMAT_MOD_LINEAR:
		case DRM_FORMAT_MOD_BROADCOM_SAND64:
		case DRM_FORMAT_MOD_BROADCOM_SAND128:
		case DRM_FORMAT_MOD_BROADCOM_SAND256:
			return true;
		default:
			return false;
		}
	case DRM_FORMAT_P030:
		switch (fourcc_mod_broadcom_mod(modifier)) {
		case DRM_FORMAT_MOD_BROADCOM_SAND128:
			return true;
		default:
			return false;
		}
	case DRM_FORMAT_RGBX1010102:
	case DRM_FORMAT_BGRX1010102:
	case DRM_FORMAT_RGBA1010102:
	case DRM_FORMAT_BGRA1010102:
	case DRM_FORMAT_XRGB4444:
	case DRM_FORMAT_ARGB4444:
	case DRM_FORMAT_XBGR4444:
	case DRM_FORMAT_ABGR4444:
	case DRM_FORMAT_RGBX4444:
	case DRM_FORMAT_RGBA4444:
	case DRM_FORMAT_BGRX4444:
	case DRM_FORMAT_BGRA4444:
	case DRM_FORMAT_RGB332:
	case DRM_FORMAT_BGR233:
	case DRM_FORMAT_YUV422:
	case DRM_FORMAT_YVU422:
	case DRM_FORMAT_YUV420:
	case DRM_FORMAT_YVU420:
	case DRM_FORMAT_NV16:
	case DRM_FORMAT_NV61:
	case DRM_FORMAT_P010:
	case DRM_FORMAT_P012:
	case DRM_FORMAT_P016:
	case DRM_FORMAT_S010:
	case DRM_FORMAT_S012:
	case DRM_FORMAT_S016:
	default:
		return (modifier == DRM_FORMAT_MOD_LINEAR);
	}
}

/* Entry point 4: vc4_format_mod_supported(plane, format, modifier) on a `gen`
 * device. Not reentrant: it sets `cref_vc4_dev`. */
int cref_vc4_format_mod_supported(int gen, u32 format, u64 modifier)
{
	struct drm_plane plane = { 0 };

	cref_vc4_dev.gen = gen;
	return vc4_format_mod_supported(&plane, format, modifier);
}

/* Entry point 5: modifiers[] of vc4_plane_init without the INVALID terminator,
 * in its order, into out[0..max]. Returns the count, or -EINVAL when it does
 * not fit. */
int cref_vc4_plane_modifiers(u64 *out, unsigned int max)
{
	static const uint64_t modifiers[] = {
		DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED,
		DRM_FORMAT_MOD_BROADCOM_SAND128_COL_HEIGHT(0),
		DRM_FORMAT_MOD_BROADCOM_SAND64_COL_HEIGHT(0),
		DRM_FORMAT_MOD_BROADCOM_SAND256_COL_HEIGHT(0),
		DRM_FORMAT_MOD_LINEAR,
		DRM_FORMAT_MOD_INVALID
	};
	unsigned int n = ARRAY_SIZE(modifiers) - 1;
	unsigned int i;

	if (!out || n > max)
		return -EINVAL;
	for (i = 0; i < n; i++)
		out[i] = modifiers[i];
	return (int)n;
}

/* Entry point 6: the formats vc4_plane_init registers on a `gen` device, in
 * its order, into formats[0..max]. Returns the count, or -EINVAL when `max` is
 * less than ARRAY_SIZE(hvs_formats). The loop is upstream's. */
int cref_vc4_plane_init_formats(int gen, u32 *formats, unsigned int max)
{
	struct vc4_dev *vc4 = &cref_vc4_dev;
	int num_formats = 0;
	unsigned i;

	if (!formats || max < ARRAY_SIZE(hvs_formats))
		return -EINVAL;
	vc4->gen = gen;
	for (i = 0; i < ARRAY_SIZE(hvs_formats); i++) {
		if (hvs_formats[i].hvs5_only && vc4->gen < VC4_GEN_5)
			continue;
		if (hvs_formats[i].hvs6_only && vc4->gen < VC4_GEN_6_C)
			continue;

		formats[num_formats] = hvs_formats[i].drm;
		num_formats++;
	}
	return num_formats;
}

/* One hvs_formats[] row for the caller. */
struct cref_hvs_format {
	u32 drm, hvs, pixel_order, pixel_order_hvs5;
	u8 hvs5_only, hvs6_only, hvs6_swap_chroma_pointers;
};
_Static_assert(sizeof(struct cref_hvs_format) == 20, "cref_hvs_format layout drifted from CrefHvsFormat");

/* Entry point 7a: the hvs_formats[] row of `drm_format` (vc4_get_hvs_format),
 * or -EINVAL when there is none. */
int cref_vc4_hvs_format(u32 drm_format, struct cref_hvs_format *out)
{
	const struct hvs_format *f = vc4_get_hvs_format(drm_format);

	if (!f || !out)
		return -EINVAL;
	out->drm = f->drm;
	out->hvs = f->hvs;
	out->pixel_order = f->pixel_order;
	out->pixel_order_hvs5 = f->pixel_order_hvs5;
	out->hvs5_only = f->hvs5_only;
	out->hvs6_only = f->hvs6_only;
	out->hvs6_swap_chroma_pointers = f->hvs6_swap_chroma_pointers;
	return 0;
}

/* struct drm_format_info (include/drm/drm_fourcc.h:61), the fields the rows
 * below set, with `cpp` and `char_per_block` in a union as there. */
struct cref_fourcc_info {
	u32 format;
	u8 depth;
	u8 num_planes;
	union {
		u8 cpp[DRM_FORMAT_MAX_PLANES];
		u8 char_per_block[DRM_FORMAT_MAX_PLANES];
	};
	u8 block_w[DRM_FORMAT_MAX_PLANES];
	u8 block_h[DRM_FORMAT_MAX_PLANES];
	u8 hsub;
	u8 vsub;
	bool has_alpha;
	bool is_yuv;
};

static const struct cref_fourcc_info cref_fourcc_infos[] = {
		/* drm_fourcc.c:201 */
		{ .format = DRM_FORMAT_RGB332,		.depth = 8,  .num_planes = 1, .cpp = { 1, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:202 */
		{ .format = DRM_FORMAT_BGR233,		.depth = 8,  .num_planes = 1, .cpp = { 1, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:203 */
		{ .format = DRM_FORMAT_XRGB4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:204 */
		{ .format = DRM_FORMAT_XBGR4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:205 */
		{ .format = DRM_FORMAT_RGBX4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:206 */
		{ .format = DRM_FORMAT_BGRX4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:207 */
		{ .format = DRM_FORMAT_ARGB4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:208 */
		{ .format = DRM_FORMAT_ABGR4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:209 */
		{ .format = DRM_FORMAT_RGBA4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:210 */
		{ .format = DRM_FORMAT_BGRA4444,	.depth = 0,  .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:211 */
		{ .format = DRM_FORMAT_XRGB1555,	.depth = 15, .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:215 */
		{ .format = DRM_FORMAT_ARGB1555,	.depth = 15, .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:219 */
		{ .format = DRM_FORMAT_RGB565,		.depth = 16, .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:220 */
		{ .format = DRM_FORMAT_BGR565,		.depth = 16, .num_planes = 1, .cpp = { 2, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:225 */
		{ .format = DRM_FORMAT_RGB888,		.depth = 24, .num_planes = 1, .cpp = { 3, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:226 */
		{ .format = DRM_FORMAT_BGR888,		.depth = 24, .num_planes = 1, .cpp = { 3, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:227 */
		{ .format = DRM_FORMAT_XRGB8888,	.depth = 24, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:228 */
		{ .format = DRM_FORMAT_XBGR8888,	.depth = 24, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:229 */
		{ .format = DRM_FORMAT_RGBX8888,	.depth = 24, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:230 */
		{ .format = DRM_FORMAT_BGRX8888,	.depth = 24, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:233 */
		{ .format = DRM_FORMAT_XRGB2101010,	.depth = 30, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:234 */
		{ .format = DRM_FORMAT_XBGR2101010,	.depth = 30, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1 },
		/* drm_fourcc.c:237 */
		{ .format = DRM_FORMAT_ARGB2101010,	.depth = 30, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:238 */
		{ .format = DRM_FORMAT_ABGR2101010,	.depth = 30, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:249 */
		{ .format = DRM_FORMAT_ARGB8888,	.depth = 32, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:250 */
		{ .format = DRM_FORMAT_ABGR8888,	.depth = 32, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:251 */
		{ .format = DRM_FORMAT_RGBA8888,	.depth = 32, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:252 */
		{ .format = DRM_FORMAT_BGRA8888,	.depth = 32, .num_planes = 1, .cpp = { 4, 0, 0 }, .hsub = 1, .vsub = 1, .has_alpha = true },
		/* drm_fourcc.c:272 */
		{ .format = DRM_FORMAT_YUV420,		.depth = 0,  .num_planes = 3, .cpp = { 1, 1, 1 }, .hsub = 2, .vsub = 2, .is_yuv = true },
		/* drm_fourcc.c:273 */
		{ .format = DRM_FORMAT_YVU420,		.depth = 0,  .num_planes = 3, .cpp = { 1, 1, 1 }, .hsub = 2, .vsub = 2, .is_yuv = true },
		/* drm_fourcc.c:274 */
		{ .format = DRM_FORMAT_YUV422,		.depth = 0,  .num_planes = 3, .cpp = { 1, 1, 1 }, .hsub = 2, .vsub = 1, .is_yuv = true },
		/* drm_fourcc.c:275 */
		{ .format = DRM_FORMAT_YVU422,		.depth = 0,  .num_planes = 3, .cpp = { 1, 1, 1 }, .hsub = 2, .vsub = 1, .is_yuv = true },
		/* drm_fourcc.c:276 */
		{ .format = DRM_FORMAT_YUV444,		.depth = 0,  .num_planes = 3, .cpp = { 1, 1, 1 }, .hsub = 1, .vsub = 1, .is_yuv = true },
		/* drm_fourcc.c:277 */
		{ .format = DRM_FORMAT_YVU444,		.depth = 0,  .num_planes = 3, .cpp = { 1, 1, 1 }, .hsub = 1, .vsub = 1, .is_yuv = true },
		/* drm_fourcc.c:279 */
		{ .format = DRM_FORMAT_NV12,		.depth = 0,  .num_planes = 2, .cpp = { 1, 2, 0 }, .hsub = 2, .vsub = 2, .is_yuv = true },
		/* drm_fourcc.c:280 */
		{ .format = DRM_FORMAT_NV21,		.depth = 0,  .num_planes = 2, .cpp = { 1, 2, 0 }, .hsub = 2, .vsub = 2, .is_yuv = true },
		/* drm_fourcc.c:281 */
		{ .format = DRM_FORMAT_NV16,		.depth = 0,  .num_planes = 2, .cpp = { 1, 2, 0 }, .hsub = 2, .vsub = 1, .is_yuv = true },
		/* drm_fourcc.c:282 */
		{ .format = DRM_FORMAT_NV61,		.depth = 0,  .num_planes = 2, .cpp = { 1, 2, 0 }, .hsub = 2, .vsub = 1, .is_yuv = true },
		/* drm_fourcc.c:314 */
		{ .format = DRM_FORMAT_P010,            .depth = 0,  .num_planes = 2,
		  .char_per_block = { 2, 4, 0 }, .block_w = { 1, 1, 0 }, .block_h = { 1, 1, 0 },
		  .hsub = 2, .vsub = 2, .is_yuv = true},
		/* drm_fourcc.c:317 */
		{ .format = DRM_FORMAT_P012,		.depth = 0,  .num_planes = 2,
		  .char_per_block = { 2, 4, 0 }, .block_w = { 1, 1, 0 }, .block_h = { 1, 1, 0 },
		   .hsub = 2, .vsub = 2, .is_yuv = true},
		/* drm_fourcc.c:320 */
		{ .format = DRM_FORMAT_P016,		.depth = 0,  .num_planes = 2,
		  .char_per_block = { 2, 4, 0 }, .block_w = { 1, 1, 0 }, .block_h = { 1, 1, 0 },
		  .hsub = 2, .vsub = 2, .is_yuv = true},
		/* drm_fourcc.c:356 */
		{ .format = DRM_FORMAT_P030,            .depth = 0,  .num_planes = 2,
		  .char_per_block = { 4, 8, 0 }, .block_w = { 3, 3, 0 }, .block_h = { 1, 1, 0 },
		  .hsub = 2, .vsub = 2, .is_yuv = true},
		/* drm_fourcc.c:362 */
		{ .format = DRM_FORMAT_S010,            .depth = 0,  .num_planes = 3,
		  .char_per_block = { 2, 2, 2 }, .block_w = { 1, 1, 1 }, .block_h = { 1, 1, 1 },
		  .hsub = 2, .vsub = 2, .is_yuv = true},
		/* drm_fourcc.c:371 */
		{ .format = DRM_FORMAT_S012,            .depth = 0,  .num_planes = 3,
		  .char_per_block = { 2, 2, 2 }, .block_w = { 1, 1, 1 }, .block_h = { 1, 1, 1 },
		  .hsub = 2, .vsub = 2, .is_yuv = true},
		/* drm_fourcc.c:380 */
		{ .format = DRM_FORMAT_S016,            .depth = 0,  .num_planes = 3,
		  .char_per_block = { 2, 2, 2 }, .block_w = { 1, 1, 1 }, .block_h = { 1, 1, 1 },
		  .hsub = 2, .vsub = 2, .is_yuv = true},
};

/* What vc6_plane_mode_set reads of fb->format, for the caller. */
struct cref_format_info {
	u32 format;
	u8 num_planes, hsub, vsub, is_yuv, has_alpha;
	u8 cpp[DRM_FORMAT_MAX_PLANES];
};
_Static_assert(sizeof(struct cref_format_info) == 16, "cref_format_info layout drifted from CrefFormatInfo");

/* Entry point 7b: the drm_format_info of `format`, as drm_format_info() finds
 * it in formats[], or -EINVAL when the row is not one of the 45 above. */
int cref_drm_format_info(u32 format, struct cref_format_info *out)
{
	unsigned int i, p;

	if (!out)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(cref_fourcc_infos); i++) {
		const struct cref_fourcc_info *f = &cref_fourcc_infos[i];

		if (f->format != format)
			continue;
		out->format = f->format;
		out->num_planes = f->num_planes;
		out->hsub = f->hsub;
		out->vsub = f->vsub;
		out->is_yuv = f->is_yuv;
		out->has_alpha = f->has_alpha;
		for (p = 0; p < DRM_FORMAT_MAX_PLANES; p++)
			out->cpp[p] = f->cpp[p];
		return 0;
	}
	return -EINVAL;
}
