// SPDX-License-Identifier: GPL-2.0
/*
 * SK Hynix Hi-1339 13MP CMOS image sensor driver
 *
 * Register settings (MCU firmware, analog init and the two mode tables) are
 * taken from the GPL-2.0 MediaTek hi1339mipiraw_Sensor.c imgsensor driver,
 * 24 MHz MCLK, four CSI-2 lanes, RAW10. The MCU firmware block was checked
 * against the TXD Hi-1339 module data shipped on the Lenovo TB320FC.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define HI1339_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define HI1339_DATA_LANES		4

#define HI1339_REG_CHIP_ID		CCI_REG16(0x0716)
#define HI1339_CHIP_ID			0x1339

#define HI1339_REG_MODE_SELECT		CCI_REG16(0x0b00)
#define HI1339_MODE_STREAMING		0x0100
#define HI1339_MODE_STANDBY		0x0000

#define HI1339_REG_EXPOSURE_HI		CCI_REG16(0x020c)
#define HI1339_REG_EXPOSURE		CCI_REG16(0x020a)
#define HI1339_EXPOSURE_MIN		4
#define HI1339_EXPOSURE_STEP		1
#define HI1339_EXPOSURE_MARGIN		4

/* Analogue gain code: gain = (code + 16) / 16, 1x..16x. */
#define HI1339_REG_AGAIN		CCI_REG16(0x0212)
#define HI1339_AGAIN_MIN		0
#define HI1339_AGAIN_MAX		240
#define HI1339_AGAIN_STEP		1
#define HI1339_AGAIN_DEFAULT		0

#define HI1339_REG_FLL			CCI_REG16(0x020e)
#define HI1339_FLL_MAX			0xffff

/* Bayer order of the default (non-flipped) readout. */
#define HI1339_MBUS_CODE		MEDIA_BUS_FMT_SGBRG10_1X10

#define to_hi1339(_sd)			container_of(_sd, struct hi1339, sd)

enum {
	HI1339_LINK_FREQ_720MHZ_INDEX,
	HI1339_LINK_FREQ_312MHZ_INDEX,
};

static const s64 hi1339_link_freq_menu[] = {
	[HI1339_LINK_FREQ_720MHZ_INDEX] = 720 * HZ_PER_MHZ,
	[HI1339_LINK_FREQ_312MHZ_INDEX] = 312 * HZ_PER_MHZ,
};

struct hi1339_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct hi1339_mode {
	u32 width;
	u32 height;
	/* Line length in pixel-rate units, so that fps = pixel_rate / (hts * vts). */
	u32 hts;
	u32 vts;
	u32 exposure;
	unsigned int link_freq_index;
	const struct hi1339_reg_list reg_list;
};

static const char * const hi1339_supply_names[] = {
	"dovdd",	/* Digital I/O (1.8V) */
	"avdd",		/* Analog (2.8V) */
	"dvdd",		/* Digital core (1.1V on the TB320FC) */
};

#define HI1339_NUM_SUPPLIES	ARRAY_SIZE(hi1339_supply_names)

struct hi1339 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[HI1339_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct hi1339_mode *mode;
};

/* MCU firmware upload and analog initialisation, written once per power-up. */
static const struct cci_reg_sequence hi1339_init_regs[] = {
	{ CCI_REG16(0x0790), 0x0100 },
	{ CCI_REG16(0x2000), 0x0000 },
	{ CCI_REG16(0x2002), 0x0058 },
	{ CCI_REG16(0x2006), 0x40b2 },
	{ CCI_REG16(0x2008), 0xb074 },
	{ CCI_REG16(0x200a), 0x84bc },
	{ CCI_REG16(0x200c), 0x40b2 },
	{ CCI_REG16(0x200e), 0xb0ae },
	{ CCI_REG16(0x2010), 0x84ba },
	{ CCI_REG16(0x2012), 0x40b2 },
	{ CCI_REG16(0x2014), 0xb0fe },
	{ CCI_REG16(0x2016), 0x84ca },
	{ CCI_REG16(0x2018), 0x40b2 },
	{ CCI_REG16(0x201a), 0xb108 },
	{ CCI_REG16(0x201c), 0x8476 },
	{ CCI_REG16(0x201e), 0x40b2 },
	{ CCI_REG16(0x2020), 0xb126 },
	{ CCI_REG16(0x2022), 0x843a },
	{ CCI_REG16(0x2024), 0x40b2 },
	{ CCI_REG16(0x2026), 0xb12c },
	{ CCI_REG16(0x2028), 0x8450 },
	{ CCI_REG16(0x202a), 0x40b2 },
	{ CCI_REG16(0x202c), 0xb166 },
	{ CCI_REG16(0x202e), 0x848c },
	{ CCI_REG16(0x2030), 0x40b2 },
	{ CCI_REG16(0x2032), 0xb1d6 },
	{ CCI_REG16(0x2034), 0x8464 },
	{ CCI_REG16(0x2036), 0x40b2 },
	{ CCI_REG16(0x2038), 0xb1e0 },
	{ CCI_REG16(0x203a), 0x847c },
	{ CCI_REG16(0x203c), 0x40b2 },
	{ CCI_REG16(0x203e), 0xb37a },
	{ CCI_REG16(0x2040), 0x8490 },
	{ CCI_REG16(0x2042), 0x40b2 },
	{ CCI_REG16(0x2044), 0xb7e8 },
	{ CCI_REG16(0x2046), 0x8488 },
	{ CCI_REG16(0x2048), 0x40b2 },
	{ CCI_REG16(0x204a), 0xb8b8 },
	{ CCI_REG16(0x204c), 0x8478 },
	{ CCI_REG16(0x204e), 0x40b2 },
	{ CCI_REG16(0x2050), 0xb97e },
	{ CCI_REG16(0x2052), 0x8460 },
	{ CCI_REG16(0x2054), 0x40b2 },
	{ CCI_REG16(0x2056), 0xb9ca },
	{ CCI_REG16(0x2058), 0x8446 },
	{ CCI_REG16(0x205a), 0x40b2 },
	{ CCI_REG16(0x205c), 0xba1e },
	{ CCI_REG16(0x205e), 0x8452 },
	{ CCI_REG16(0x2060), 0x40b2 },
	{ CCI_REG16(0x2062), 0xba28 },
	{ CCI_REG16(0x2064), 0x848a },
	{ CCI_REG16(0x2066), 0x40b2 },
	{ CCI_REG16(0x2068), 0xba56 },
	{ CCI_REG16(0x206a), 0x8486 },
	{ CCI_REG16(0x206c), 0x40b2 },
	{ CCI_REG16(0x206e), 0xbb3a },
	{ CCI_REG16(0x2070), 0x8436 },
	{ CCI_REG16(0x2072), 0x4130 },
	{ CCI_REG16(0x2074), 0x120b },
	{ CCI_REG16(0x2076), 0x120a },
	{ CCI_REG16(0x2078), 0x1209 },
	{ CCI_REG16(0x207a), 0x40b2 },
	{ CCI_REG16(0x207c), 0x0700 },
	{ CCI_REG16(0x207e), 0x8636 },
	{ CCI_REG16(0x2080), 0x4309 },
	{ CCI_REG16(0x2082), 0x403b },
	{ CCI_REG16(0x2084), 0x84c2 },
	{ CCI_REG16(0x2086), 0x12ab },
	{ CCI_REG16(0x2088), 0x4f4a },
	{ CCI_REG16(0x208a), 0x12ab },
	{ CCI_REG16(0x208c), 0x4f4e },
	{ CCI_REG16(0x208e), 0x108e },
	{ CCI_REG16(0x2090), 0xda0e },
	{ CCI_REG16(0x2092), 0x930e },
	{ CCI_REG16(0x2094), 0x2404 },
	{ CCI_REG16(0x2096), 0x490f },
	{ CCI_REG16(0x2098), 0x5f0f },
	{ CCI_REG16(0x209a), 0x4e8f },
	{ CCI_REG16(0x209c), 0x0940 },
	{ CCI_REG16(0x209e), 0x5319 },
	{ CCI_REG16(0x20a0), 0x9039 },
	{ CCI_REG16(0x20a2), 0x001c },
	{ CCI_REG16(0x20a4), 0x2bee },
	{ CCI_REG16(0x20a6), 0x4139 },
	{ CCI_REG16(0x20a8), 0x413a },
	{ CCI_REG16(0x20aa), 0x413b },
	{ CCI_REG16(0x20ac), 0x4130 },
	{ CCI_REG16(0x20ae), 0x120b },
	{ CCI_REG16(0x20b0), 0x120a },
	{ CCI_REG16(0x20b2), 0x1209 },
	{ CCI_REG16(0x20b4), 0xb3d2 },
	{ CCI_REG16(0x20b6), 0x0363 },
	{ CCI_REG16(0x20b8), 0x241e },
	{ CCI_REG16(0x20ba), 0x0905 },
	{ CCI_REG16(0x20bc), 0x0851 },
	{ CCI_REG16(0x20be), 0x40b2 },
	{ CCI_REG16(0x20c0), 0x0700 },
	{ CCI_REG16(0x20c2), 0x8636 },
	{ CCI_REG16(0x20c4), 0x4309 },
	{ CCI_REG16(0x20c6), 0x490f },
	{ CCI_REG16(0x20c8), 0x5f0f },
	{ CCI_REG16(0x20ca), 0x4f1f },
	{ CCI_REG16(0x20cc), 0x0940 },
	{ CCI_REG16(0x20ce), 0x4f0e },
	{ CCI_REG16(0x20d0), 0xf37e },
	{ CCI_REG16(0x20d2), 0xf03f },
	{ CCI_REG16(0x20d4), 0xff00 },
	{ CCI_REG16(0x20d6), 0x108f },
	{ CCI_REG16(0x20d8), 0x4f4a },
	{ CCI_REG16(0x20da), 0x934a },
	{ CCI_REG16(0x20dc), 0x3402 },
	{ CCI_REG16(0x20de), 0x430e },
	{ CCI_REG16(0x20e0), 0x430a },
	{ CCI_REG16(0x20e2), 0x403b },
	{ CCI_REG16(0x20e4), 0x84c6 },
	{ CCI_REG16(0x20e6), 0x4e4f },
	{ CCI_REG16(0x20e8), 0x12ab },
	{ CCI_REG16(0x20ea), 0x4a4f },
	{ CCI_REG16(0x20ec), 0x12ab },
	{ CCI_REG16(0x20ee), 0x5319 },
	{ CCI_REG16(0x20f0), 0x9039 },
	{ CCI_REG16(0x20f2), 0x001c },
	{ CCI_REG16(0x20f4), 0x2be8 },
	{ CCI_REG16(0x20f6), 0x4139 },
	{ CCI_REG16(0x20f8), 0x413a },
	{ CCI_REG16(0x20fa), 0x413b },
	{ CCI_REG16(0x20fc), 0x4130 },
	{ CCI_REG16(0x20fe), 0x12b0 },
	{ CCI_REG16(0x2100), 0xb0ae },
	{ CCI_REG16(0x2102), 0x1292 },
	{ CCI_REG16(0x2104), 0xd09a },
	{ CCI_REG16(0x2106), 0x4130 },
	{ CCI_REG16(0x2108), 0x120b },
	{ CCI_REG16(0x210a), 0x421b },
	{ CCI_REG16(0x210c), 0x0384 },
	{ CCI_REG16(0x210e), 0x1292 },
	{ CCI_REG16(0x2110), 0xd046 },
	{ CCI_REG16(0x2112), 0x8b82 },
	{ CCI_REG16(0x2114), 0x7a04 },
	{ CCI_REG16(0x2116), 0x8b82 },
	{ CCI_REG16(0x2118), 0x7a06 },
	{ CCI_REG16(0x211a), 0x8b82 },
	{ CCI_REG16(0x211c), 0x7a08 },
	{ CCI_REG16(0x211e), 0x8b82 },
	{ CCI_REG16(0x2120), 0x7a0a },
	{ CCI_REG16(0x2122), 0x413b },
	{ CCI_REG16(0x2124), 0x4130 },
	{ CCI_REG16(0x2126), 0x1292 },
	{ CCI_REG16(0x2128), 0xd00a },
	{ CCI_REG16(0x212a), 0x4130 },
	{ CCI_REG16(0x212c), 0x120b },
	{ CCI_REG16(0x212e), 0x120a },
	{ CCI_REG16(0x2130), 0x430a },
	{ CCI_REG16(0x2132), 0x403b },
	{ CCI_REG16(0x2134), 0x8230 },
	{ CCI_REG16(0x2136), 0xb3d2 },
	{ CCI_REG16(0x2138), 0x0267 },
	{ CCI_REG16(0x213a), 0x2401 },
	{ CCI_REG16(0x213c), 0x431a },
	{ CCI_REG16(0x213e), 0x1292 },
	{ CCI_REG16(0x2140), 0xd020 },
	{ CCI_REG16(0x2142), 0x931a },
	{ CCI_REG16(0x2144), 0x2403 },
	{ CCI_REG16(0x2146), 0xb2f2 },
	{ CCI_REG16(0x2148), 0x0381 },
	{ CCI_REG16(0x214a), 0x240a },
	{ CCI_REG16(0x214c), 0x430f },
	{ CCI_REG16(0x214e), 0xe39b },
	{ CCI_REG16(0x2150), 0x0000 },
	{ CCI_REG16(0x2152), 0x532b },
	{ CCI_REG16(0x2154), 0x531f },
	{ CCI_REG16(0x2156), 0x903f },
	{ CCI_REG16(0x2158), 0x0100 },
	{ CCI_REG16(0x215a), 0x2bf9 },
	{ CCI_REG16(0x215c), 0xc2f2 },
	{ CCI_REG16(0x215e), 0x0381 },
	{ CCI_REG16(0x2160), 0x413a },
	{ CCI_REG16(0x2162), 0x413b },
	{ CCI_REG16(0x2164), 0x4130 },
	{ CCI_REG16(0x2166), 0x120b },
	{ CCI_REG16(0x2168), 0x120a },
	{ CCI_REG16(0x216a), 0x1209 },
	{ CCI_REG16(0x216c), 0x403b },
	{ CCI_REG16(0x216e), 0x84d0 },
	{ CCI_REG16(0x2170), 0x4219 },
	{ CCI_REG16(0x2172), 0x0a00 },
	{ CCI_REG16(0x2174), 0xb2f2 },
	{ CCI_REG16(0x2176), 0x0361 },
	{ CCI_REG16(0x2178), 0x241a },
	{ CCI_REG16(0x217a), 0x430a },
	{ CCI_REG16(0x217c), 0x4a0f },
	{ CCI_REG16(0x217e), 0x5f0f },
	{ CCI_REG16(0x2180), 0x4f1e },
	{ CCI_REG16(0x2182), 0x06bc },
	{ CCI_REG16(0x2184), 0x930e },
	{ CCI_REG16(0x2186), 0x3410 },
	{ CCI_REG16(0x2188), 0xf03e },
	{ CCI_REG16(0x218a), 0x7fff },
	{ CCI_REG16(0x218c), 0xe33e },
	{ CCI_REG16(0x218e), 0x531e },
	{ CCI_REG16(0x2190), 0x490f },
	{ CCI_REG16(0x2192), 0x1292 },
	{ CCI_REG16(0x2194), 0x8480 },
	{ CCI_REG16(0x2196), 0x4e8b },
	{ CCI_REG16(0x2198), 0x0004 },
	{ CCI_REG16(0x219a), 0x4f8b },
	{ CCI_REG16(0x219c), 0x0006 },
	{ CCI_REG16(0x219e), 0x523b },
	{ CCI_REG16(0x21a0), 0x531a },
	{ CCI_REG16(0x21a2), 0x922a },
	{ CCI_REG16(0x21a4), 0x2beb },
	{ CCI_REG16(0x21a6), 0x3c13 },
	{ CCI_REG16(0x21a8), 0xf03e },
	{ CCI_REG16(0x21aa), 0x7fff },
	{ CCI_REG16(0x21ac), 0x3ff1 },
	{ CCI_REG16(0x21ae), 0x438b },
	{ CCI_REG16(0x21b0), 0x0004 },
	{ CCI_REG16(0x21b2), 0x438b },
	{ CCI_REG16(0x21b4), 0x0006 },
	{ CCI_REG16(0x21b6), 0x438b },
	{ CCI_REG16(0x21b8), 0x000c },
	{ CCI_REG16(0x21ba), 0x438b },
	{ CCI_REG16(0x21bc), 0x000e },
	{ CCI_REG16(0x21be), 0x438b },
	{ CCI_REG16(0x21c0), 0x0014 },
	{ CCI_REG16(0x21c2), 0x438b },
	{ CCI_REG16(0x21c4), 0x0016 },
	{ CCI_REG16(0x21c6), 0x438b },
	{ CCI_REG16(0x21c8), 0x001c },
	{ CCI_REG16(0x21ca), 0x438b },
	{ CCI_REG16(0x21cc), 0x001e },
	{ CCI_REG16(0x21ce), 0x4139 },
	{ CCI_REG16(0x21d0), 0x413a },
	{ CCI_REG16(0x21d2), 0x413b },
	{ CCI_REG16(0x21d4), 0x4130 },
	{ CCI_REG16(0x21d6), 0x1292 },
	{ CCI_REG16(0x21d8), 0xd034 },
	{ CCI_REG16(0x21da), 0xd3d2 },
	{ CCI_REG16(0x21dc), 0x7501 },
	{ CCI_REG16(0x21de), 0x4130 },
	{ CCI_REG16(0x21e0), 0x120b },
	{ CCI_REG16(0x21e2), 0x120a },
	{ CCI_REG16(0x21e4), 0x1209 },
	{ CCI_REG16(0x21e6), 0x1208 },
	{ CCI_REG16(0x21e8), 0x1207 },
	{ CCI_REG16(0x21ea), 0x1206 },
	{ CCI_REG16(0x21ec), 0x8231 },
	{ CCI_REG16(0x21ee), 0x93e2 },
	{ CCI_REG16(0x21f0), 0x0241 },
	{ CCI_REG16(0x21f2), 0x24b5 },
	{ CCI_REG16(0x21f4), 0x4036 },
	{ CCI_REG16(0x21f6), 0x0292 },
	{ CCI_REG16(0x21f8), 0x462f },
	{ CCI_REG16(0x21fa), 0x4fc2 },
	{ CCI_REG16(0x21fc), 0x0a01 },
	{ CCI_REG16(0x21fe), 0xb2e2 },
	{ CCI_REG16(0x2200), 0x0361 },
	{ CCI_REG16(0x2202), 0x2405 },
	{ CCI_REG16(0x2204), 0x462f },
	{ CCI_REG16(0x2206), 0x1292 },
	{ CCI_REG16(0x2208), 0x8474 },
	{ CCI_REG16(0x220a), 0x4f82 },
	{ CCI_REG16(0x220c), 0x0a1c },
	{ CCI_REG16(0x220e), 0x4307 },
	{ CCI_REG16(0x2210), 0x470f },
	{ CCI_REG16(0x2212), 0x5f0f },
	{ CCI_REG16(0x2214), 0x4f0e },
	{ CCI_REG16(0x2216), 0x510e },
	{ CCI_REG16(0x2218), 0x560f },
	{ CCI_REG16(0x221a), 0x4f9e },
	{ CCI_REG16(0x221c), 0x0002 },
	{ CCI_REG16(0x221e), 0x0000 },
	{ CCI_REG16(0x2220), 0x5317 },
	{ CCI_REG16(0x2222), 0x9227 },
	{ CCI_REG16(0x2224), 0x2bf5 },
	{ CCI_REG16(0x2226), 0x93c2 },
	{ CCI_REG16(0x2228), 0x0360 },
	{ CCI_REG16(0x222a), 0x3430 },
	{ CCI_REG16(0x222c), 0x4628 },
	{ CCI_REG16(0x222e), 0xc312 },
	{ CCI_REG16(0x2230), 0x1008 },
	{ CCI_REG16(0x2232), 0x1108 },
	{ CCI_REG16(0x2234), 0x1108 },
	{ CCI_REG16(0x2236), 0x9038 },
	{ CCI_REG16(0x2238), 0x0020 },
	{ CCI_REG16(0x223a), 0x2802 },
	{ CCI_REG16(0x223c), 0x4038 },
	{ CCI_REG16(0x223e), 0x001f },
	{ CCI_REG16(0x2240), 0x4307 },
	{ CCI_REG16(0x2242), 0x470e },
	{ CCI_REG16(0x2244), 0x5e0e },
	{ CCI_REG16(0x2246), 0x4e09 },
	{ CCI_REG16(0x2248), 0x5609 },
	{ CCI_REG16(0x224a), 0x491a },
	{ CCI_REG16(0x224c), 0x0002 },
	{ CCI_REG16(0x224e), 0x430b },
	{ CCI_REG16(0x2250), 0x4e0f },
	{ CCI_REG16(0x2252), 0x5f0f },
	{ CCI_REG16(0x2254), 0x5f0f },
	{ CCI_REG16(0x2256), 0x5f0f },
	{ CCI_REG16(0x2258), 0x5f0f },
	{ CCI_REG16(0x225a), 0x580f },
	{ CCI_REG16(0x225c), 0x5f0f },
	{ CCI_REG16(0x225e), 0x4f1e },
	{ CCI_REG16(0x2260), 0xbe78 },
	{ CCI_REG16(0x2262), 0x430f },
	{ CCI_REG16(0x2264), 0x4e0c },
	{ CCI_REG16(0x2266), 0x4f0d },
	{ CCI_REG16(0x2268), 0x1202 },
	{ CCI_REG16(0x226a), 0xc232 },
	{ CCI_REG16(0x226c), 0x12b0 },
	{ CCI_REG16(0x226e), 0xffc0 },
	{ CCI_REG16(0x2270), 0x4132 },
	{ CCI_REG16(0x2272), 0x108e },
	{ CCI_REG16(0x2274), 0x108f },
	{ CCI_REG16(0x2276), 0xef4e },
	{ CCI_REG16(0x2278), 0xef0e },
	{ CCI_REG16(0x227a), 0xf37f },
	{ CCI_REG16(0x227c), 0xc312 },
	{ CCI_REG16(0x227e), 0x100f },
	{ CCI_REG16(0x2280), 0x100e },
	{ CCI_REG16(0x2282), 0x4e89 },
	{ CCI_REG16(0x2284), 0x0002 },
	{ CCI_REG16(0x2286), 0x5317 },
	{ CCI_REG16(0x2288), 0x9227 },
	{ CCI_REG16(0x228a), 0x2bdb },
	{ CCI_REG16(0x228c), 0x461a },
	{ CCI_REG16(0x228e), 0x0002 },
	{ CCI_REG16(0x2290), 0x430b },
	{ CCI_REG16(0x2292), 0x403c },
	{ CCI_REG16(0x2294), 0x4029 },
	{ CCI_REG16(0x2296), 0x430d },
	{ CCI_REG16(0x2298), 0x1202 },
	{ CCI_REG16(0x229a), 0xc232 },
	{ CCI_REG16(0x229c), 0x12b0 },
	{ CCI_REG16(0x229e), 0xffc0 },
	{ CCI_REG16(0x22a0), 0x4132 },
	{ CCI_REG16(0x22a2), 0x108e },
	{ CCI_REG16(0x22a4), 0x108f },
	{ CCI_REG16(0x22a6), 0xef4e },
	{ CCI_REG16(0x22a8), 0xef0e },
	{ CCI_REG16(0x22aa), 0xf37f },
	{ CCI_REG16(0x22ac), 0xc312 },
	{ CCI_REG16(0x22ae), 0x100f },
	{ CCI_REG16(0x22b0), 0x100e },
	{ CCI_REG16(0x22b2), 0x110f },
	{ CCI_REG16(0x22b4), 0x100e },
	{ CCI_REG16(0x22b6), 0x110f },
	{ CCI_REG16(0x22b8), 0x100e },
	{ CCI_REG16(0x22ba), 0x110f },
	{ CCI_REG16(0x22bc), 0x100e },
	{ CCI_REG16(0x22be), 0x110f },
	{ CCI_REG16(0x22c0), 0x100e },
	{ CCI_REG16(0x22c2), 0x110f },
	{ CCI_REG16(0x22c4), 0x100e },
	{ CCI_REG16(0x22c6), 0x4e86 },
	{ CCI_REG16(0x22c8), 0x0002 },
	{ CCI_REG16(0x22ca), 0x460f },
	{ CCI_REG16(0x22cc), 0x532f },
	{ CCI_REG16(0x22ce), 0x422d },
	{ CCI_REG16(0x22d0), 0x4f0e },
	{ CCI_REG16(0x22d2), 0x403f },
	{ CCI_REG16(0x22d4), 0x0e08 },
	{ CCI_REG16(0x22d6), 0x1292 },
	{ CCI_REG16(0x22d8), 0x843e },
	{ CCI_REG16(0x22da), 0x93c2 },
	{ CCI_REG16(0x22dc), 0x0360 },
	{ CCI_REG16(0x22de), 0x340b },
	{ CCI_REG16(0x22e0), 0x4307 },
	{ CCI_REG16(0x22e2), 0x470f },
	{ CCI_REG16(0x22e4), 0x5f0f },
	{ CCI_REG16(0x22e6), 0x4f0e },
	{ CCI_REG16(0x22e8), 0x560e },
	{ CCI_REG16(0x22ea), 0x510f },
	{ CCI_REG16(0x22ec), 0x4fae },
	{ CCI_REG16(0x22ee), 0x0002 },
	{ CCI_REG16(0x22f0), 0x5317 },
	{ CCI_REG16(0x22f2), 0x9227 },
	{ CCI_REG16(0x22f4), 0x2bf6 },
	{ CCI_REG16(0x22f6), 0x403d },
	{ CCI_REG16(0x22f8), 0x0005 },
	{ CCI_REG16(0x22fa), 0x403e },
	{ CCI_REG16(0x22fc), 0x0292 },
	{ CCI_REG16(0x22fe), 0x403f },
	{ CCI_REG16(0x2300), 0x8534 },
	{ CCI_REG16(0x2302), 0x1292 },
	{ CCI_REG16(0x2304), 0x843e },
	{ CCI_REG16(0x2306), 0x421f },
	{ CCI_REG16(0x2308), 0x060e },
	{ CCI_REG16(0x230a), 0x9f82 },
	{ CCI_REG16(0x230c), 0x856e },
	{ CCI_REG16(0x230e), 0x2824 },
	{ CCI_REG16(0x2310), 0x9382 },
	{ CCI_REG16(0x2312), 0x060e },
	{ CCI_REG16(0x2314), 0x2421 },
	{ CCI_REG16(0x2316), 0x90b6 },
	{ CCI_REG16(0x2318), 0x0010 },
	{ CCI_REG16(0x231a), 0x0000 },
	{ CCI_REG16(0x231c), 0x2c0b },
	{ CCI_REG16(0x231e), 0x93c2 },
	{ CCI_REG16(0x2320), 0x853e },
	{ CCI_REG16(0x2322), 0x2008 },
	{ CCI_REG16(0x2324), 0x403f },
	{ CCI_REG16(0x2326), 0x0685 },
	{ CCI_REG16(0x2328), 0xd0ff },
	{ CCI_REG16(0x232a), 0x0007 },
	{ CCI_REG16(0x232c), 0x0000 },
	{ CCI_REG16(0x232e), 0xf0ff },
	{ CCI_REG16(0x2330), 0xfff8 },
	{ CCI_REG16(0x2332), 0x0000 },
	{ CCI_REG16(0x2334), 0x4392 },
	{ CCI_REG16(0x2336), 0x856e },
	{ CCI_REG16(0x2338), 0x403f },
	{ CCI_REG16(0x233a), 0x0685 },
	{ CCI_REG16(0x233c), 0xd2ef },
	{ CCI_REG16(0x233e), 0x0000 },
	{ CCI_REG16(0x2340), 0xc2ef },
	{ CCI_REG16(0x2342), 0x0000 },
	{ CCI_REG16(0x2344), 0xb0f2 },
	{ CCI_REG16(0x2346), 0x0040 },
	{ CCI_REG16(0x2348), 0x0b05 },
	{ CCI_REG16(0x234a), 0x2403 },
	{ CCI_REG16(0x234c), 0xd3d2 },
	{ CCI_REG16(0x234e), 0x0420 },
	{ CCI_REG16(0x2350), 0x3c0c },
	{ CCI_REG16(0x2352), 0xc3d2 },
	{ CCI_REG16(0x2354), 0x0420 },
	{ CCI_REG16(0x2356), 0x3c09 },
	{ CCI_REG16(0x2358), 0x5392 },
	{ CCI_REG16(0x235a), 0x856e },
	{ CCI_REG16(0x235c), 0x3fed },
	{ CCI_REG16(0x235e), 0x93c2 },
	{ CCI_REG16(0x2360), 0x853e },
	{ CCI_REG16(0x2362), 0x2348 },
	{ CCI_REG16(0x2364), 0x4036 },
	{ CCI_REG16(0x2366), 0x8534 },
	{ CCI_REG16(0x2368), 0x3f47 },
	{ CCI_REG16(0x236a), 0x5231 },
	{ CCI_REG16(0x236c), 0x4136 },
	{ CCI_REG16(0x236e), 0x4137 },
	{ CCI_REG16(0x2370), 0x4138 },
	{ CCI_REG16(0x2372), 0x4139 },
	{ CCI_REG16(0x2374), 0x413a },
	{ CCI_REG16(0x2376), 0x413b },
	{ CCI_REG16(0x2378), 0x4130 },
	{ CCI_REG16(0x237a), 0x120b },
	{ CCI_REG16(0x237c), 0x120a },
	{ CCI_REG16(0x237e), 0x1209 },
	{ CCI_REG16(0x2380), 0x1208 },
	{ CCI_REG16(0x2382), 0x1207 },
	{ CCI_REG16(0x2384), 0x1206 },
	{ CCI_REG16(0x2386), 0x1205 },
	{ CCI_REG16(0x2388), 0x1204 },
	{ CCI_REG16(0x238a), 0x8031 },
	{ CCI_REG16(0x238c), 0x0036 },
	{ CCI_REG16(0x238e), 0x4381 },
	{ CCI_REG16(0x2390), 0x002c },
	{ CCI_REG16(0x2392), 0x4381 },
	{ CCI_REG16(0x2394), 0x002e },
	{ CCI_REG16(0x2396), 0x421f },
	{ CCI_REG16(0x2398), 0x0386 },
	{ CCI_REG16(0x239a), 0xf03f },
	{ CCI_REG16(0x239c), 0x07ff },
	{ CCI_REG16(0x239e), 0x4f81 },
	{ CCI_REG16(0x23a0), 0x0022 },
	{ CCI_REG16(0x23a2), 0x4291 },
	{ CCI_REG16(0x23a4), 0x0388 },
	{ CCI_REG16(0x23a6), 0x0024 },
	{ CCI_REG16(0x23a8), 0x421f },
	{ CCI_REG16(0x23aa), 0x038a },
	{ CCI_REG16(0x23ac), 0xf03f },
	{ CCI_REG16(0x23ae), 0x07ff },
	{ CCI_REG16(0x23b0), 0x4f81 },
	{ CCI_REG16(0x23b2), 0x0026 },
	{ CCI_REG16(0x23b4), 0x4291 },
	{ CCI_REG16(0x23b6), 0x038c },
	{ CCI_REG16(0x23b8), 0x0028 },
	{ CCI_REG16(0x23ba), 0x93e2 },
	{ CCI_REG16(0x23bc), 0x0241 },
	{ CCI_REG16(0x23be), 0x2002 },
	{ CCI_REG16(0x23c0), 0x4030 },
	{ CCI_REG16(0x23c2), 0xb7be },
	{ CCI_REG16(0x23c4), 0x40b1 },
	{ CCI_REG16(0x23c6), 0x0292 },
	{ CCI_REG16(0x23c8), 0x002a },
	{ CCI_REG16(0x23ca), 0x1292 },
	{ CCI_REG16(0x23cc), 0xd060 },
	{ CCI_REG16(0x23ce), 0x421e },
	{ CCI_REG16(0x23d0), 0x0698 },
	{ CCI_REG16(0x23d2), 0x421f },
	{ CCI_REG16(0x23d4), 0x069a },
	{ CCI_REG16(0x23d6), 0x5e0e },
	{ CCI_REG16(0x23d8), 0x6f0f },
	{ CCI_REG16(0x23da), 0x421a },
	{ CCI_REG16(0x23dc), 0x0694 },
	{ CCI_REG16(0x23de), 0x421b },
	{ CCI_REG16(0x23e0), 0x0696 },
	{ CCI_REG16(0x23e2), 0x4e0c },
	{ CCI_REG16(0x23e4), 0x4f0d },
	{ CCI_REG16(0x23e6), 0x4a0e },
	{ CCI_REG16(0x23e8), 0x4b0f },
	{ CCI_REG16(0x23ea), 0x1292 },
	{ CCI_REG16(0x23ec), 0x8458 },
	{ CCI_REG16(0x23ee), 0x4c82 },
	{ CCI_REG16(0x23f0), 0x8570 },
	{ CCI_REG16(0x23f2), 0x430b },
	{ CCI_REG16(0x23f4), 0x421f },
	{ CCI_REG16(0x23f6), 0x038e },
	{ CCI_REG16(0x23f8), 0x9f0c },
	{ CCI_REG16(0x23fa), 0x2c01 },
	{ CCI_REG16(0x23fc), 0x431b },
	{ CCI_REG16(0x23fe), 0x930b },
	{ CCI_REG16(0x2400), 0x25db },
	{ CCI_REG16(0x2402), 0xd3e2 },
	{ CCI_REG16(0x2404), 0x0380 },
	{ CCI_REG16(0x2406), 0x93c2 },
	{ CCI_REG16(0x2408), 0x853e },
	{ CCI_REG16(0x240a), 0x21e3 },
	{ CCI_REG16(0x240c), 0xb0f2 },
	{ CCI_REG16(0x240e), 0x0010 },
	{ CCI_REG16(0x2410), 0x0381 },
	{ CCI_REG16(0x2412), 0x25df },
	{ CCI_REG16(0x2414), 0x4381 },
	{ CCI_REG16(0x2416), 0x0020 },
	{ CCI_REG16(0x2418), 0x4118 },
	{ CCI_REG16(0x241a), 0x0020 },
	{ CCI_REG16(0x241c), 0x5808 },
	{ CCI_REG16(0x241e), 0x480b },
	{ CCI_REG16(0x2420), 0x510b },
	{ CCI_REG16(0x2422), 0x411f },
	{ CCI_REG16(0x2424), 0x002a },
	{ CCI_REG16(0x2426), 0x580f },
	{ CCI_REG16(0x2428), 0x4f9b },
	{ CCI_REG16(0x242a), 0x0002 },
	{ CCI_REG16(0x242c), 0x0018 },
	{ CCI_REG16(0x242e), 0x480a },
	{ CCI_REG16(0x2430), 0x5a0a },
	{ CCI_REG16(0x2432), 0x4a1e },
	{ CCI_REG16(0x2434), 0x0650 },
	{ CCI_REG16(0x2436), 0x4a1f },
	{ CCI_REG16(0x2438), 0x0652 },
	{ CCI_REG16(0x243a), 0x4e81 },
	{ CCI_REG16(0x243c), 0x002e },
	{ CCI_REG16(0x243e), 0x4381 },
	{ CCI_REG16(0x2440), 0x002c },
	{ CCI_REG16(0x2442), 0x4a1e },
	{ CCI_REG16(0x2444), 0x064e },
	{ CCI_REG16(0x2446), 0x4a1f },
	{ CCI_REG16(0x2448), 0x0650 },
	{ CCI_REG16(0x244a), 0xd11e },
	{ CCI_REG16(0x244c), 0x002c },
	{ CCI_REG16(0x244e), 0xd11f },
	{ CCI_REG16(0x2450), 0x002e },
	{ CCI_REG16(0x2452), 0x4e0c },
	{ CCI_REG16(0x2454), 0x4f0d },
	{ CCI_REG16(0x2456), 0x108c },
	{ CCI_REG16(0x2458), 0x108d },
	{ CCI_REG16(0x245a), 0xed4c },
	{ CCI_REG16(0x245c), 0xed0c },
	{ CCI_REG16(0x245e), 0xf37d },
	{ CCI_REG16(0x2460), 0xc312 },
	{ CCI_REG16(0x2462), 0x100d },
	{ CCI_REG16(0x2464), 0x100c },
	{ CCI_REG16(0x2466), 0x110d },
	{ CCI_REG16(0x2468), 0x100c },
	{ CCI_REG16(0x246a), 0x110d },
	{ CCI_REG16(0x246c), 0x100c },
	{ CCI_REG16(0x246e), 0x110d },
	{ CCI_REG16(0x2470), 0x100c },
	{ CCI_REG16(0x2472), 0x110d },
	{ CCI_REG16(0x2474), 0x100c },
	{ CCI_REG16(0x2476), 0x110d },
	{ CCI_REG16(0x2478), 0x100c },
	{ CCI_REG16(0x247a), 0x110d },
	{ CCI_REG16(0x247c), 0x100c },
	{ CCI_REG16(0x247e), 0x4c8b },
	{ CCI_REG16(0x2480), 0x0000 },
	{ CCI_REG16(0x2482), 0x4a0b },
	{ CCI_REG16(0x2484), 0x510b },
	{ CCI_REG16(0x2486), 0xc312 },
	{ CCI_REG16(0x2488), 0x100f },
	{ CCI_REG16(0x248a), 0x100e },
	{ CCI_REG16(0x248c), 0x110f },
	{ CCI_REG16(0x248e), 0x100e },
	{ CCI_REG16(0x2490), 0x110f },
	{ CCI_REG16(0x2492), 0x100e },
	{ CCI_REG16(0x2494), 0x110f },
	{ CCI_REG16(0x2496), 0x100e },
	{ CCI_REG16(0x2498), 0x530e },
	{ CCI_REG16(0x249a), 0x603f },
	{ CCI_REG16(0x249c), 0xfffe },
	{ CCI_REG16(0x249e), 0x4e8b },
	{ CCI_REG16(0x24a0), 0x0008 },
	{ CCI_REG16(0x24a2), 0x4f8b },
	{ CCI_REG16(0x24a4), 0x000a },
	{ CCI_REG16(0x24a6), 0x4a0e },
	{ CCI_REG16(0x24a8), 0x5e0e },
	{ CCI_REG16(0x24aa), 0x5a0e },
	{ CCI_REG16(0x24ac), 0x4e0f },
	{ CCI_REG16(0x24ae), 0x503f },
	{ CCI_REG16(0x24b0), 0xbf78 },
	{ CCI_REG16(0x24b2), 0x9f1c },
	{ CCI_REG16(0x24b4), 0x000a },
	{ CCI_REG16(0x24b6), 0x2913 },
	{ CCI_REG16(0x24b8), 0x4304 },
	{ CCI_REG16(0x24ba), 0x4309 },
	{ CCI_REG16(0x24bc), 0x4305 },
	{ CCI_REG16(0x24be), 0x4e1e },
	{ CCI_REG16(0x24c0), 0xbfda },
	{ CCI_REG16(0x24c2), 0x903e },
	{ CCI_REG16(0x24c4), 0x8001 },
	{ CCI_REG16(0x24c6), 0x2801 },
	{ CCI_REG16(0x24c8), 0x4315 },
	{ CCI_REG16(0x24ca), 0x4e06 },
	{ CCI_REG16(0x24cc), 0xf036 },
	{ CCI_REG16(0x24ce), 0x7fff },
	{ CCI_REG16(0x24d0), 0x490c },
	{ CCI_REG16(0x24d2), 0x430d },
	{ CCI_REG16(0x24d4), 0x4807 },
	{ CCI_REG16(0x24d6), 0x5707 },
	{ CCI_REG16(0x24d8), 0x470f },
	{ CCI_REG16(0x24da), 0x510f },
	{ CCI_REG16(0x24dc), 0x4f1e },
	{ CCI_REG16(0x24de), 0x0008 },
	{ CCI_REG16(0x24e0), 0x4f1f },
	{ CCI_REG16(0x24e2), 0x000a },
	{ CCI_REG16(0x24e4), 0xc312 },
	{ CCI_REG16(0x24e6), 0x100f },
	{ CCI_REG16(0x24e8), 0x100e },
	{ CCI_REG16(0x24ea), 0x110f },
	{ CCI_REG16(0x24ec), 0x100e },
	{ CCI_REG16(0x24ee), 0x110f },
	{ CCI_REG16(0x24f0), 0x100e },
	{ CCI_REG16(0x24f2), 0x110f },
	{ CCI_REG16(0x24f4), 0x100e },
	{ CCI_REG16(0x24f6), 0x110f },
	{ CCI_REG16(0x24f8), 0x100e },
	{ CCI_REG16(0x24fa), 0x110f },
	{ CCI_REG16(0x24fc), 0x100e },
	{ CCI_REG16(0x24fe), 0x4c0a },
	{ CCI_REG16(0x2500), 0x4d0b },
	{ CCI_REG16(0x2502), 0x4e0c },
	{ CCI_REG16(0x2504), 0x4f0d },
	{ CCI_REG16(0x2506), 0x1202 },
	{ CCI_REG16(0x2508), 0xc232 },
	{ CCI_REG16(0x250a), 0x12b0 },
	{ CCI_REG16(0x250c), 0xffc0 },
	{ CCI_REG16(0x250e), 0x4132 },
	{ CCI_REG16(0x2510), 0x4e0c },
	{ CCI_REG16(0x2512), 0x4f0d },
	{ CCI_REG16(0x2514), 0x930d },
	{ CCI_REG16(0x2516), 0x38df },
	{ CCI_REG16(0x2518), 0x4e0c },
	{ CCI_REG16(0x251a), 0x4f0d },
	{ CCI_REG16(0x251c), 0x110d },
	{ CCI_REG16(0x251e), 0x100c },
	{ CCI_REG16(0x2520), 0x110d },
	{ CCI_REG16(0x2522), 0x100c },
	{ CCI_REG16(0x2524), 0x110d },
	{ CCI_REG16(0x2526), 0x100c },
	{ CCI_REG16(0x2528), 0x110d },
	{ CCI_REG16(0x252a), 0x100c },
	{ CCI_REG16(0x252c), 0x110d },
	{ CCI_REG16(0x252e), 0x100c },
	{ CCI_REG16(0x2530), 0x9304 },
	{ CCI_REG16(0x2532), 0x2404 },
	{ CCI_REG16(0x2534), 0xe33c },
	{ CCI_REG16(0x2536), 0xe33d },
	{ CCI_REG16(0x2538), 0x531c },
	{ CCI_REG16(0x253a), 0x630d },
	{ CCI_REG16(0x253c), 0x9305 },
	{ CCI_REG16(0x253e), 0x24c6 },
	{ CCI_REG16(0x2540), 0x460e },
	{ CCI_REG16(0x2542), 0x430f },
	{ CCI_REG16(0x2544), 0x8e0c },
	{ CCI_REG16(0x2546), 0x7f0d },
	{ CCI_REG16(0x2548), 0x4c87 },
	{ CCI_REG16(0x254a), 0x864c },
	{ CCI_REG16(0x254c), 0x4d87 },
	{ CCI_REG16(0x254e), 0x864e },
	{ CCI_REG16(0x2550), 0x480f },
	{ CCI_REG16(0x2552), 0x510f },
	{ CCI_REG16(0x2554), 0x90bf },
	{ CCI_REG16(0x2556), 0x0201 },
	{ CCI_REG16(0x2558), 0x0018 },
	{ CCI_REG16(0x255a), 0x2806 },
	{ CCI_REG16(0x255c), 0x480f },
	{ CCI_REG16(0x255e), 0x5f0f },
	{ CCI_REG16(0x2560), 0x438f },
	{ CCI_REG16(0x2562), 0x864c },
	{ CCI_REG16(0x2564), 0x438f },
	{ CCI_REG16(0x2566), 0x864e },
	{ CCI_REG16(0x2568), 0x5391 },
	{ CCI_REG16(0x256a), 0x0020 },
	{ CCI_REG16(0x256c), 0x92a1 },
	{ CCI_REG16(0x256e), 0x0020 },
	{ CCI_REG16(0x2570), 0x2b53 },
	{ CCI_REG16(0x2572), 0x4381 },
	{ CCI_REG16(0x2574), 0x0030 },
	{ CCI_REG16(0x2576), 0x4381 },
	{ CCI_REG16(0x2578), 0x0032 },
	{ CCI_REG16(0x257a), 0x4381 },
	{ CCI_REG16(0x257c), 0x0034 },
	{ CCI_REG16(0x257e), 0x4118 },
	{ CCI_REG16(0x2580), 0x0002 },
	{ CCI_REG16(0x2582), 0x4309 },
	{ CCI_REG16(0x2584), 0x411e },
	{ CCI_REG16(0x2586), 0x0004 },
	{ CCI_REG16(0x2588), 0x430f },
	{ CCI_REG16(0x258a), 0x5e08 },
	{ CCI_REG16(0x258c), 0x6f09 },
	{ CCI_REG16(0x258e), 0xe849 },
	{ CCI_REG16(0x2590), 0xe809 },
	{ CCI_REG16(0x2592), 0x1089 },
	{ CCI_REG16(0x2594), 0xf378 },
	{ CCI_REG16(0x2596), 0x1088 },
	{ CCI_REG16(0x2598), 0x5808 },
	{ CCI_REG16(0x259a), 0x6909 },
	{ CCI_REG16(0x259c), 0x4216 },
	{ CCI_REG16(0x259e), 0x8570 },
	{ CCI_REG16(0x25a0), 0x4307 },
	{ CCI_REG16(0x25a2), 0xe647 },
	{ CCI_REG16(0x25a4), 0xe607 },
	{ CCI_REG16(0x25a6), 0x1087 },
	{ CCI_REG16(0x25a8), 0xf376 },
	{ CCI_REG16(0x25aa), 0x1086 },
	{ CCI_REG16(0x25ac), 0x5606 },
	{ CCI_REG16(0x25ae), 0x6707 },
	{ CCI_REG16(0x25b0), 0x5606 },
	{ CCI_REG16(0x25b2), 0x6707 },
	{ CCI_REG16(0x25b4), 0x411e },
	{ CCI_REG16(0x25b6), 0x0022 },
	{ CCI_REG16(0x25b8), 0x430f },
	{ CCI_REG16(0x25ba), 0x4e0a },
	{ CCI_REG16(0x25bc), 0x4f0b },
	{ CCI_REG16(0x25be), 0x480c },
	{ CCI_REG16(0x25c0), 0x490d },
	{ CCI_REG16(0x25c2), 0x1202 },
	{ CCI_REG16(0x25c4), 0xc232 },
	{ CCI_REG16(0x25c6), 0x12b0 },
	{ CCI_REG16(0x25c8), 0xffc0 },
	{ CCI_REG16(0x25ca), 0x4132 },
	{ CCI_REG16(0x25cc), 0x4e04 },
	{ CCI_REG16(0x25ce), 0x4f05 },
	{ CCI_REG16(0x25d0), 0x1084 },
	{ CCI_REG16(0x25d2), 0x1085 },
	{ CCI_REG16(0x25d4), 0xe544 },
	{ CCI_REG16(0x25d6), 0xe504 },
	{ CCI_REG16(0x25d8), 0xf375 },
	{ CCI_REG16(0x25da), 0xc312 },
	{ CCI_REG16(0x25dc), 0x1005 },
	{ CCI_REG16(0x25de), 0x1004 },
	{ CCI_REG16(0x25e0), 0x1105 },
	{ CCI_REG16(0x25e2), 0x1004 },
	{ CCI_REG16(0x25e4), 0x411e },
	{ CCI_REG16(0x25e6), 0x0026 },
	{ CCI_REG16(0x25e8), 0x430f },
	{ CCI_REG16(0x25ea), 0x4e0a },
	{ CCI_REG16(0x25ec), 0x4f0b },
	{ CCI_REG16(0x25ee), 0x1202 },
	{ CCI_REG16(0x25f0), 0xc232 },
	{ CCI_REG16(0x25f2), 0x12b0 },
	{ CCI_REG16(0x25f4), 0xffc0 },
	{ CCI_REG16(0x25f6), 0x4132 },
	{ CCI_REG16(0x25f8), 0x4e0a },
	{ CCI_REG16(0x25fa), 0x4f0b },
	{ CCI_REG16(0x25fc), 0x108a },
	{ CCI_REG16(0x25fe), 0x108b },
	{ CCI_REG16(0x2600), 0xeb4a },
	{ CCI_REG16(0x2602), 0xeb0a },
	{ CCI_REG16(0x2604), 0xf37b },
	{ CCI_REG16(0x2606), 0xc312 },
	{ CCI_REG16(0x2608), 0x100b },
	{ CCI_REG16(0x260a), 0x100a },
	{ CCI_REG16(0x260c), 0x110b },
	{ CCI_REG16(0x260e), 0x100a },
	{ CCI_REG16(0x2610), 0x411e },
	{ CCI_REG16(0x2612), 0x0024 },
	{ CCI_REG16(0x2614), 0x430f },
	{ CCI_REG16(0x2616), 0x5e04 },
	{ CCI_REG16(0x2618), 0x6f05 },
	{ CCI_REG16(0x261a), 0x411e },
	{ CCI_REG16(0x261c), 0x0028 },
	{ CCI_REG16(0x261e), 0x430f },
	{ CCI_REG16(0x2620), 0x5e0a },
	{ CCI_REG16(0x2622), 0x6f0b },
	{ CCI_REG16(0x2624), 0x421e },
	{ CCI_REG16(0x2626), 0x0392 },
	{ CCI_REG16(0x2628), 0x108c },
	{ CCI_REG16(0x262a), 0x108d },
	{ CCI_REG16(0x262c), 0xed4c },
	{ CCI_REG16(0x262e), 0xed0c },
	{ CCI_REG16(0x2630), 0xf37d },
	{ CCI_REG16(0x2632), 0xc312 },
	{ CCI_REG16(0x2634), 0x100d },
	{ CCI_REG16(0x2636), 0x100c },
	{ CCI_REG16(0x2638), 0xc312 },
	{ CCI_REG16(0x263a), 0x100d },
	{ CCI_REG16(0x263c), 0x100c },
	{ CCI_REG16(0x263e), 0x803c },
	{ CCI_REG16(0x2640), 0x0384 },
	{ CCI_REG16(0x2642), 0x730d },
	{ CCI_REG16(0x2644), 0x281f },
	{ CCI_REG16(0x2646), 0x460c },
	{ CCI_REG16(0x2648), 0x470d },
	{ CCI_REG16(0x264a), 0x108c },
	{ CCI_REG16(0x264c), 0x108d },
	{ CCI_REG16(0x264e), 0xed4c },
	{ CCI_REG16(0x2650), 0xed0c },
	{ CCI_REG16(0x2652), 0xf37d },
	{ CCI_REG16(0x2654), 0xc312 },
	{ CCI_REG16(0x2656), 0x100d },
	{ CCI_REG16(0x2658), 0x100c },
	{ CCI_REG16(0x265a), 0x430f },
	{ CCI_REG16(0x265c), 0xc312 },
	{ CCI_REG16(0x265e), 0x100d },
	{ CCI_REG16(0x2660), 0x100c },
	{ CCI_REG16(0x2662), 0x8e0c },
	{ CCI_REG16(0x2664), 0x7f0d },
	{ CCI_REG16(0x2666), 0x280e },
	{ CCI_REG16(0x2668), 0x4391 },
	{ CCI_REG16(0x266a), 0x0030 },
	{ CCI_REG16(0x266c), 0x90b1 },
	{ CCI_REG16(0x266e), 0x0190 },
	{ CCI_REG16(0x2670), 0x0006 },
	{ CCI_REG16(0x2672), 0x2802 },
	{ CCI_REG16(0x2674), 0x4391 },
	{ CCI_REG16(0x2676), 0x0032 },
	{ CCI_REG16(0x2678), 0x90b1 },
	{ CCI_REG16(0x267a), 0x0190 },
	{ CCI_REG16(0x267c), 0x0000 },
	{ CCI_REG16(0x267e), 0x2802 },
	{ CCI_REG16(0x2680), 0x4391 },
	{ CCI_REG16(0x2682), 0x0034 },
	{ CCI_REG16(0x2684), 0x460e },
	{ CCI_REG16(0x2686), 0x470f },
	{ CCI_REG16(0x2688), 0x840e },
	{ CCI_REG16(0x268a), 0x750f },
	{ CCI_REG16(0x268c), 0x2805 },
	{ CCI_REG16(0x268e), 0x4a0e },
	{ CCI_REG16(0x2690), 0x4b0f },
	{ CCI_REG16(0x2692), 0x860e },
	{ CCI_REG16(0x2694), 0x770f },
	{ CCI_REG16(0x2696), 0x2c9d },
	{ CCI_REG16(0x2698), 0x9381 },
	{ CCI_REG16(0x269a), 0x0034 },
	{ CCI_REG16(0x269c), 0x2004 },
	{ CCI_REG16(0x269e), 0x4382 },
	{ CCI_REG16(0x26a0), 0x864c },
	{ CCI_REG16(0x26a2), 0x4382 },
	{ CCI_REG16(0x26a4), 0x864e },
	{ CCI_REG16(0x26a6), 0x9381 },
	{ CCI_REG16(0x26a8), 0x0030 },
	{ CCI_REG16(0x26aa), 0x2008 },
	{ CCI_REG16(0x26ac), 0x4382 },
	{ CCI_REG16(0x26ae), 0x8650 },
	{ CCI_REG16(0x26b0), 0x4382 },
	{ CCI_REG16(0x26b2), 0x8652 },
	{ CCI_REG16(0x26b4), 0x4382 },
	{ CCI_REG16(0x26b6), 0x8654 },
	{ CCI_REG16(0x26b8), 0x4382 },
	{ CCI_REG16(0x26ba), 0x8656 },
	{ CCI_REG16(0x26bc), 0x9381 },
	{ CCI_REG16(0x26be), 0x0032 },
	{ CCI_REG16(0x26c0), 0x2088 },
	{ CCI_REG16(0x26c2), 0x4382 },
	{ CCI_REG16(0x26c4), 0x8658 },
	{ CCI_REG16(0x26c6), 0x4382 },
	{ CCI_REG16(0x26c8), 0x865a },
	{ CCI_REG16(0x26ca), 0x3c83 },
	{ CCI_REG16(0x26cc), 0x460e },
	{ CCI_REG16(0x26ce), 0x430f },
	{ CCI_REG16(0x26d0), 0x5e0c },
	{ CCI_REG16(0x26d2), 0x6f0d },
	{ CCI_REG16(0x26d4), 0x3f39 },
	{ CCI_REG16(0x26d6), 0x503e },
	{ CCI_REG16(0x26d8), 0x001f },
	{ CCI_REG16(0x26da), 0x630f },
	{ CCI_REG16(0x26dc), 0x3f1d },
	{ CCI_REG16(0x26de), 0x9f1c },
	{ CCI_REG16(0x26e0), 0x0008 },
	{ CCI_REG16(0x26e2), 0x2812 },
	{ CCI_REG16(0x26e4), 0x4304 },
	{ CCI_REG16(0x26e6), 0x4a0f },
	{ CCI_REG16(0x26e8), 0x580f },
	{ CCI_REG16(0x26ea), 0x580f },
	{ CCI_REG16(0x26ec), 0x580f },
	{ CCI_REG16(0x26ee), 0x4f1b },
	{ CCI_REG16(0x26f0), 0xbfb0 },
	{ CCI_REG16(0x26f2), 0x903b },
	{ CCI_REG16(0x26f4), 0x1001 },
	{ CCI_REG16(0x26f6), 0x2801 },
	{ CCI_REG16(0x26f8), 0x4314 },
	{ CCI_REG16(0x26fa), 0x4b09 },
	{ CCI_REG16(0x26fc), 0xf039 },
	{ CCI_REG16(0x26fe), 0x0fff },
	{ CCI_REG16(0x2700), 0x4305 },
	{ CCI_REG16(0x2702), 0x4e1e },
	{ CCI_REG16(0x2704), 0xbfd8 },
	{ CCI_REG16(0x2706), 0x3edd },
	{ CCI_REG16(0x2708), 0x9f1c },
	{ CCI_REG16(0x270a), 0x0006 },
	{ CCI_REG16(0x270c), 0x2812 },
	{ CCI_REG16(0x270e), 0x4304 },
	{ CCI_REG16(0x2710), 0x4a0f },
	{ CCI_REG16(0x2712), 0x580f },
	{ CCI_REG16(0x2714), 0x580f },
	{ CCI_REG16(0x2716), 0x580f },
	{ CCI_REG16(0x2718), 0x4f1b },
	{ CCI_REG16(0x271a), 0xbfae },
	{ CCI_REG16(0x271c), 0x903b },
	{ CCI_REG16(0x271e), 0x1001 },
	{ CCI_REG16(0x2720), 0x2801 },
	{ CCI_REG16(0x2722), 0x4314 },
	{ CCI_REG16(0x2724), 0x4b09 },
	{ CCI_REG16(0x2726), 0xf039 },
	{ CCI_REG16(0x2728), 0x0fff },
	{ CCI_REG16(0x272a), 0x4305 },
	{ CCI_REG16(0x272c), 0x4e1e },
	{ CCI_REG16(0x272e), 0xbfd6 },
	{ CCI_REG16(0x2730), 0x3ec8 },
	{ CCI_REG16(0x2732), 0x9f1c },
	{ CCI_REG16(0x2734), 0x0004 },
	{ CCI_REG16(0x2736), 0x2812 },
	{ CCI_REG16(0x2738), 0x4304 },
	{ CCI_REG16(0x273a), 0x4a0f },
	{ CCI_REG16(0x273c), 0x580f },
	{ CCI_REG16(0x273e), 0x580f },
	{ CCI_REG16(0x2740), 0x580f },
	{ CCI_REG16(0x2742), 0x4f1b },
	{ CCI_REG16(0x2744), 0xbfac },
	{ CCI_REG16(0x2746), 0x903b },
	{ CCI_REG16(0x2748), 0x1001 },
	{ CCI_REG16(0x274a), 0x2801 },
	{ CCI_REG16(0x274c), 0x4314 },
	{ CCI_REG16(0x274e), 0x4b09 },
	{ CCI_REG16(0x2750), 0xf039 },
	{ CCI_REG16(0x2752), 0x0fff },
	{ CCI_REG16(0x2754), 0x4305 },
	{ CCI_REG16(0x2756), 0x4e1e },
	{ CCI_REG16(0x2758), 0xbfd4 },
	{ CCI_REG16(0x275a), 0x3eb3 },
	{ CCI_REG16(0x275c), 0x9f1c },
	{ CCI_REG16(0x275e), 0x0002 },
	{ CCI_REG16(0x2760), 0x2812 },
	{ CCI_REG16(0x2762), 0x4304 },
	{ CCI_REG16(0x2764), 0x4a0f },
	{ CCI_REG16(0x2766), 0x580f },
	{ CCI_REG16(0x2768), 0x580f },
	{ CCI_REG16(0x276a), 0x580f },
	{ CCI_REG16(0x276c), 0x4f1b },
	{ CCI_REG16(0x276e), 0xbfaa },
	{ CCI_REG16(0x2770), 0x903b },
	{ CCI_REG16(0x2772), 0x1001 },
	{ CCI_REG16(0x2774), 0x2801 },
	{ CCI_REG16(0x2776), 0x4314 },
	{ CCI_REG16(0x2778), 0x4b09 },
	{ CCI_REG16(0x277a), 0xf039 },
	{ CCI_REG16(0x277c), 0x0fff },
	{ CCI_REG16(0x277e), 0x4305 },
	{ CCI_REG16(0x2780), 0x4e1e },
	{ CCI_REG16(0x2782), 0xbfd2 },
	{ CCI_REG16(0x2784), 0x3e9e },
	{ CCI_REG16(0x2786), 0x9f2c },
	{ CCI_REG16(0x2788), 0x2812 },
	{ CCI_REG16(0x278a), 0x4304 },
	{ CCI_REG16(0x278c), 0x4a0f },
	{ CCI_REG16(0x278e), 0x580f },
	{ CCI_REG16(0x2790), 0x580f },
	{ CCI_REG16(0x2792), 0x580f },
	{ CCI_REG16(0x2794), 0x4f1b },
	{ CCI_REG16(0x2796), 0xbfa8 },
	{ CCI_REG16(0x2798), 0x903b },
	{ CCI_REG16(0x279a), 0x1001 },
	{ CCI_REG16(0x279c), 0x2801 },
	{ CCI_REG16(0x279e), 0x4314 },
	{ CCI_REG16(0x27a0), 0x4b09 },
	{ CCI_REG16(0x27a2), 0xf039 },
	{ CCI_REG16(0x27a4), 0x0fff },
	{ CCI_REG16(0x27a6), 0x4305 },
	{ CCI_REG16(0x27a8), 0x4e1e },
	{ CCI_REG16(0x27aa), 0xbfd0 },
	{ CCI_REG16(0x27ac), 0x3e8a },
	{ CCI_REG16(0x27ae), 0x438a },
	{ CCI_REG16(0x27b0), 0x864c },
	{ CCI_REG16(0x27b2), 0x438a },
	{ CCI_REG16(0x27b4), 0x864e },
	{ CCI_REG16(0x27b6), 0x3e8c },
	{ CCI_REG16(0x27b8), 0xc3e2 },
	{ CCI_REG16(0x27ba), 0x0380 },
	{ CCI_REG16(0x27bc), 0x3e24 },
	{ CCI_REG16(0x27be), 0x93c2 },
	{ CCI_REG16(0x27c0), 0x853e },
	{ CCI_REG16(0x27c2), 0x2402 },
	{ CCI_REG16(0x27c4), 0x4030 },
	{ CCI_REG16(0x27c6), 0xb3c4 },
	{ CCI_REG16(0x27c8), 0x40b1 },
	{ CCI_REG16(0x27ca), 0x8534 },
	{ CCI_REG16(0x27cc), 0x002a },
	{ CCI_REG16(0x27ce), 0x4030 },
	{ CCI_REG16(0x27d0), 0xb3ca },
	{ CCI_REG16(0x27d2), 0x5031 },
	{ CCI_REG16(0x27d4), 0x0036 },
	{ CCI_REG16(0x27d6), 0x4134 },
	{ CCI_REG16(0x27d8), 0x4135 },
	{ CCI_REG16(0x27da), 0x4136 },
	{ CCI_REG16(0x27dc), 0x4137 },
	{ CCI_REG16(0x27de), 0x4138 },
	{ CCI_REG16(0x27e0), 0x4139 },
	{ CCI_REG16(0x27e2), 0x413a },
	{ CCI_REG16(0x27e4), 0x413b },
	{ CCI_REG16(0x27e6), 0x4130 },
	{ CCI_REG16(0x27e8), 0x120b },
	{ CCI_REG16(0x27ea), 0x120a },
	{ CCI_REG16(0x27ec), 0x1209 },
	{ CCI_REG16(0x27ee), 0x1208 },
	{ CCI_REG16(0x27f0), 0x1207 },
	{ CCI_REG16(0x27f2), 0x1206 },
	{ CCI_REG16(0x27f4), 0x1205 },
	{ CCI_REG16(0x27f6), 0x8031 },
	{ CCI_REG16(0x27f8), 0x0010 },
	{ CCI_REG16(0x27fa), 0x4035 },
	{ CCI_REG16(0x27fc), 0x84d0 },
	{ CCI_REG16(0x27fe), 0x4036 },
	{ CCI_REG16(0x2800), 0x84f0 },
	{ CCI_REG16(0x2802), 0x4291 },
	{ CCI_REG16(0x2804), 0x864c },
	{ CCI_REG16(0x2806), 0x0000 },
	{ CCI_REG16(0x2808), 0x4291 },
	{ CCI_REG16(0x280a), 0x864e },
	{ CCI_REG16(0x280c), 0x0002 },
	{ CCI_REG16(0x280e), 0x4291 },
	{ CCI_REG16(0x2810), 0x8650 },
	{ CCI_REG16(0x2812), 0x0004 },
	{ CCI_REG16(0x2814), 0x4291 },
	{ CCI_REG16(0x2816), 0x8652 },
	{ CCI_REG16(0x2818), 0x0006 },
	{ CCI_REG16(0x281a), 0x4291 },
	{ CCI_REG16(0x281c), 0x8654 },
	{ CCI_REG16(0x281e), 0x0008 },
	{ CCI_REG16(0x2820), 0x4291 },
	{ CCI_REG16(0x2822), 0x8656 },
	{ CCI_REG16(0x2824), 0x000a },
	{ CCI_REG16(0x2826), 0x4291 },
	{ CCI_REG16(0x2828), 0x8658 },
	{ CCI_REG16(0x282a), 0x000c },
	{ CCI_REG16(0x282c), 0x4291 },
	{ CCI_REG16(0x282e), 0x865a },
	{ CCI_REG16(0x2830), 0x000e },
	{ CCI_REG16(0x2832), 0x4307 },
	{ CCI_REG16(0x2834), 0x470b },
	{ CCI_REG16(0x2836), 0x5b0b },
	{ CCI_REG16(0x2838), 0x5b0b },
	{ CCI_REG16(0x283a), 0x4b1e },
	{ CCI_REG16(0x283c), 0x0650 },
	{ CCI_REG16(0x283e), 0x4b1f },
	{ CCI_REG16(0x2840), 0x0652 },
	{ CCI_REG16(0x2842), 0x4e09 },
	{ CCI_REG16(0x2844), 0x4308 },
	{ CCI_REG16(0x2846), 0x4b1e },
	{ CCI_REG16(0x2848), 0x064e },
	{ CCI_REG16(0x284a), 0x4b1f },
	{ CCI_REG16(0x284c), 0x0650 },
	{ CCI_REG16(0x284e), 0xd80e },
	{ CCI_REG16(0x2850), 0xd90f },
	{ CCI_REG16(0x2852), 0x470a },
	{ CCI_REG16(0x2854), 0x5a0a },
	{ CCI_REG16(0x2856), 0x4a1d },
	{ CCI_REG16(0x2858), 0x0646 },
	{ CCI_REG16(0x285a), 0x1206 },
	{ CCI_REG16(0x285c), 0x450c },
	{ CCI_REG16(0x285e), 0x1292 },
	{ CCI_REG16(0x2860), 0x8484 },
	{ CCI_REG16(0x2862), 0x4e8b },
	{ CCI_REG16(0x2864), 0x061a },
	{ CCI_REG16(0x2866), 0x4f8b },
	{ CCI_REG16(0x2868), 0x061c },
	{ CCI_REG16(0x286a), 0x5321 },
	{ CCI_REG16(0x286c), 0x93c2 },
	{ CCI_REG16(0x286e), 0x853e },
	{ CCI_REG16(0x2870), 0x200b },
	{ CCI_REG16(0x2872), 0xb0f2 },
	{ CCI_REG16(0x2874), 0x0010 },
	{ CCI_REG16(0x2876), 0x0381 },
	{ CCI_REG16(0x2878), 0x2407 },
	{ CCI_REG16(0x287a), 0x4b0f },
	{ CCI_REG16(0x287c), 0x510f },
	{ CCI_REG16(0x287e), 0x5fab },
	{ CCI_REG16(0x2880), 0x061a },
	{ CCI_REG16(0x2882), 0x6f9b },
	{ CCI_REG16(0x2884), 0x0002 },
	{ CCI_REG16(0x2886), 0x061c },
	{ CCI_REG16(0x2888), 0xb0f2 },
	{ CCI_REG16(0x288a), 0x0010 },
	{ CCI_REG16(0x288c), 0x0603 },
	{ CCI_REG16(0x288e), 0x2005 },
	{ CCI_REG16(0x2890), 0x4a0d },
	{ CCI_REG16(0x2892), 0x5d0d },
	{ CCI_REG16(0x2894), 0xf0bd },
	{ CCI_REG16(0x2896), 0xf800 },
	{ CCI_REG16(0x2898), 0x061a },
	{ CCI_REG16(0x289a), 0x5317 },
	{ CCI_REG16(0x289c), 0x5235 },
	{ CCI_REG16(0x289e), 0x5226 },
	{ CCI_REG16(0x28a0), 0x9227 },
	{ CCI_REG16(0x28a2), 0x2bc8 },
	{ CCI_REG16(0x28a4), 0x5031 },
	{ CCI_REG16(0x28a6), 0x0010 },
	{ CCI_REG16(0x28a8), 0x4135 },
	{ CCI_REG16(0x28aa), 0x4136 },
	{ CCI_REG16(0x28ac), 0x4137 },
	{ CCI_REG16(0x28ae), 0x4138 },
	{ CCI_REG16(0x28b0), 0x4139 },
	{ CCI_REG16(0x28b2), 0x413a },
	{ CCI_REG16(0x28b4), 0x413b },
	{ CCI_REG16(0x28b6), 0x4130 },
	{ CCI_REG16(0x28b8), 0x120b },
	{ CCI_REG16(0x28ba), 0x430b },
	{ CCI_REG16(0x28bc), 0x425f },
	{ CCI_REG16(0x28be), 0x0204 },
	{ CCI_REG16(0x28c0), 0xf07f },
	{ CCI_REG16(0x28c2), 0x0003 },
	{ CCI_REG16(0x28c4), 0x936f },
	{ CCI_REG16(0x28c6), 0x2801 },
	{ CCI_REG16(0x28c8), 0x431b },
	{ CCI_REG16(0x28ca), 0x1292 },
	{ CCI_REG16(0x28cc), 0xd048 },
	{ CCI_REG16(0x28ce), 0xb0f2 },
	{ CCI_REG16(0x28d0), 0x0040 },
	{ CCI_REG16(0x28d2), 0x0381 },
	{ CCI_REG16(0x28d4), 0x2450 },
	{ CCI_REG16(0x28d6), 0x421e },
	{ CCI_REG16(0x28d8), 0x0206 },
	{ CCI_REG16(0x28da), 0xc312 },
	{ CCI_REG16(0x28dc), 0x100e },
	{ CCI_REG16(0x28de), 0x40f2 },
	{ CCI_REG16(0x28e0), 0x0005 },
	{ CCI_REG16(0x28e2), 0x0321 },
	{ CCI_REG16(0x28e4), 0x43c2 },
	{ CCI_REG16(0x28e6), 0x0320 },
	{ CCI_REG16(0x28e8), 0x40f2 },
	{ CCI_REG16(0x28ea), 0x0015 },
	{ CCI_REG16(0x28ec), 0x0323 },
	{ CCI_REG16(0x28ee), 0x40f2 },
	{ CCI_REG16(0x28f0), 0x0016 },
	{ CCI_REG16(0x28f2), 0x0325 },
	{ CCI_REG16(0x28f4), 0x40b2 },
	{ CCI_REG16(0x28f6), 0x0011 },
	{ CCI_REG16(0x28f8), 0x0326 },
	{ CCI_REG16(0x28fa), 0x4e0f },
	{ CCI_REG16(0x28fc), 0x503f },
	{ CCI_REG16(0x28fe), 0x0011 },
	{ CCI_REG16(0x2900), 0x4f82 },
	{ CCI_REG16(0x2902), 0x032a },
	{ CCI_REG16(0x2904), 0x40b2 },
	{ CCI_REG16(0x2906), 0x0011 },
	{ CCI_REG16(0x2908), 0x0346 },
	{ CCI_REG16(0x290a), 0x4f82 },
	{ CCI_REG16(0x290c), 0x034a },
	{ CCI_REG16(0x290e), 0x90b2 },
	{ CCI_REG16(0x2910), 0x0018 },
	{ CCI_REG16(0x2912), 0x0a00 },
	{ CCI_REG16(0x2914), 0x2c1e },
	{ CCI_REG16(0x2916), 0x930b },
	{ CCI_REG16(0x2918), 0x240e },
	{ CCI_REG16(0x291a), 0x40b2 },
	{ CCI_REG16(0x291c), 0x0019 },
	{ CCI_REG16(0x291e), 0x0328 },
	{ CCI_REG16(0x2920), 0x523f },
	{ CCI_REG16(0x2922), 0x4f82 },
	{ CCI_REG16(0x2924), 0x032c },
	{ CCI_REG16(0x2926), 0x40b2 },
	{ CCI_REG16(0x2928), 0x001a },
	{ CCI_REG16(0x292a), 0x0348 },
	{ CCI_REG16(0x292c), 0x503e },
	{ CCI_REG16(0x292e), 0x001a },
	{ CCI_REG16(0x2930), 0x4e82 },
	{ CCI_REG16(0x2932), 0x034c },
	{ CCI_REG16(0x2934), 0x3c22 },
	{ CCI_REG16(0x2936), 0x40b2 },
	{ CCI_REG16(0x2938), 0x0021 },
	{ CCI_REG16(0x293a), 0x0328 },
	{ CCI_REG16(0x293c), 0x4e0f },
	{ CCI_REG16(0x293e), 0x503f },
	{ CCI_REG16(0x2940), 0x0021 },
	{ CCI_REG16(0x2942), 0x4f82 },
	{ CCI_REG16(0x2944), 0x032c },
	{ CCI_REG16(0x2946), 0x40b2 },
	{ CCI_REG16(0x2948), 0x0022 },
	{ CCI_REG16(0x294a), 0x0348 },
	{ CCI_REG16(0x294c), 0x503e },
	{ CCI_REG16(0x294e), 0x0022 },
	{ CCI_REG16(0x2950), 0x3fef },
	{ CCI_REG16(0x2952), 0x90b2 },
	{ CCI_REG16(0x2954), 0x0030 },
	{ CCI_REG16(0x2956), 0x0a00 },
	{ CCI_REG16(0x2958), 0x2bee },
	{ CCI_REG16(0x295a), 0x40b2 },
	{ CCI_REG16(0x295c), 0x003f },
	{ CCI_REG16(0x295e), 0x0328 },
	{ CCI_REG16(0x2960), 0x4e0f },
	{ CCI_REG16(0x2962), 0x503f },
	{ CCI_REG16(0x2964), 0x003f },
	{ CCI_REG16(0x2966), 0x4f82 },
	{ CCI_REG16(0x2968), 0x032c },
	{ CCI_REG16(0x296a), 0x40b2 },
	{ CCI_REG16(0x296c), 0x0040 },
	{ CCI_REG16(0x296e), 0x0348 },
	{ CCI_REG16(0x2970), 0x503e },
	{ CCI_REG16(0x2972), 0x0040 },
	{ CCI_REG16(0x2974), 0x3fdd },
	{ CCI_REG16(0x2976), 0x43c2 },
	{ CCI_REG16(0x2978), 0x0321 },
	{ CCI_REG16(0x297a), 0x413b },
	{ CCI_REG16(0x297c), 0x4130 },
	{ CCI_REG16(0x297e), 0x42d2 },
	{ CCI_REG16(0x2980), 0x0b02 },
	{ CCI_REG16(0x2982), 0x8664 },
	{ CCI_REG16(0x2984), 0x403e },
	{ CCI_REG16(0x2986), 0x1200 },
	{ CCI_REG16(0x2988), 0x4e6f },
	{ CCI_REG16(0x298a), 0xc312 },
	{ CCI_REG16(0x298c), 0x104f },
	{ CCI_REG16(0x298e), 0x114f },
	{ CCI_REG16(0x2990), 0x4f0d },
	{ CCI_REG16(0x2992), 0xf31d },
	{ CCI_REG16(0x2994), 0x4d82 },
	{ CCI_REG16(0x2996), 0x865c },
	{ CCI_REG16(0x2998), 0x4e6f },
	{ CCI_REG16(0x299a), 0xc312 },
	{ CCI_REG16(0x299c), 0x104f },
	{ CCI_REG16(0x299e), 0x114f },
	{ CCI_REG16(0x29a0), 0x114f },
	{ CCI_REG16(0x29a2), 0x4f0d },
	{ CCI_REG16(0x29a4), 0xf31d },
	{ CCI_REG16(0x29a6), 0x4d82 },
	{ CCI_REG16(0x29a8), 0x865e },
	{ CCI_REG16(0x29aa), 0x4e6f },
	{ CCI_REG16(0x29ac), 0xc312 },
	{ CCI_REG16(0x29ae), 0x104f },
	{ CCI_REG16(0x29b0), 0x4f0d },
	{ CCI_REG16(0x29b2), 0xf31d },
	{ CCI_REG16(0x29b4), 0x4d82 },
	{ CCI_REG16(0x29b6), 0x8660 },
	{ CCI_REG16(0x29b8), 0x4e6f },
	{ CCI_REG16(0x29ba), 0xf35f },
	{ CCI_REG16(0x29bc), 0x4f0e },
	{ CCI_REG16(0x29be), 0xf31e },
	{ CCI_REG16(0x29c0), 0x4e82 },
	{ CCI_REG16(0x29c2), 0x8662 },
	{ CCI_REG16(0x29c4), 0x1292 },
	{ CCI_REG16(0x29c6), 0xd030 },
	{ CCI_REG16(0x29c8), 0x4130 },
	{ CCI_REG16(0x29ca), 0x93c2 },
	{ CCI_REG16(0x29cc), 0x0263 },
	{ CCI_REG16(0x29ce), 0x2403 },
	{ CCI_REG16(0x29d0), 0x42d2 },
	{ CCI_REG16(0x29d2), 0x8664 },
	{ CCI_REG16(0x29d4), 0x0b02 },
	{ CCI_REG16(0x29d6), 0x9392 },
	{ CCI_REG16(0x29d8), 0x865c },
	{ CCI_REG16(0x29da), 0x241b },
	{ CCI_REG16(0x29dc), 0xc2e2 },
	{ CCI_REG16(0x29de), 0x1200 },
	{ CCI_REG16(0x29e0), 0x9392 },
	{ CCI_REG16(0x29e2), 0x865e },
	{ CCI_REG16(0x29e4), 0x2413 },
	{ CCI_REG16(0x29e6), 0xc2f2 },
	{ CCI_REG16(0x29e8), 0x1200 },
	{ CCI_REG16(0x29ea), 0x9392 },
	{ CCI_REG16(0x29ec), 0x8660 },
	{ CCI_REG16(0x29ee), 0x240b },
	{ CCI_REG16(0x29f0), 0xc3e2 },
	{ CCI_REG16(0x29f2), 0x1200 },
	{ CCI_REG16(0x29f4), 0x9392 },
	{ CCI_REG16(0x29f6), 0x8662 },
	{ CCI_REG16(0x29f8), 0x2403 },
	{ CCI_REG16(0x29fa), 0xc3d2 },
	{ CCI_REG16(0x29fc), 0x1200 },
	{ CCI_REG16(0x29fe), 0x3c0c },
	{ CCI_REG16(0x2a00), 0xd3d2 },
	{ CCI_REG16(0x2a02), 0x1200 },
	{ CCI_REG16(0x2a04), 0x3c09 },
	{ CCI_REG16(0x2a06), 0xd3e2 },
	{ CCI_REG16(0x2a08), 0x1200 },
	{ CCI_REG16(0x2a0a), 0x3ff4 },
	{ CCI_REG16(0x2a0c), 0xd2f2 },
	{ CCI_REG16(0x2a0e), 0x1200 },
	{ CCI_REG16(0x2a10), 0x3fec },
	{ CCI_REG16(0x2a12), 0xd2e2 },
	{ CCI_REG16(0x2a14), 0x1200 },
	{ CCI_REG16(0x2a16), 0x3fe4 },
	{ CCI_REG16(0x2a18), 0x1292 },
	{ CCI_REG16(0x2a1a), 0xd016 },
	{ CCI_REG16(0x2a1c), 0x4130 },
	{ CCI_REG16(0x2a1e), 0x1292 },
	{ CCI_REG16(0x2a20), 0xd022 },
	{ CCI_REG16(0x2a22), 0x43c2 },
	{ CCI_REG16(0x2a24), 0x0b02 },
	{ CCI_REG16(0x2a26), 0x4130 },
	{ CCI_REG16(0x2a28), 0x430f },
	{ CCI_REG16(0x2a2a), 0xd3d2 },
	{ CCI_REG16(0x2a2c), 0x7a12 },
	{ CCI_REG16(0x2a2e), 0x0b00 },
	{ CCI_REG16(0x2a30), 0x7304 },
	{ CCI_REG16(0x2a32), 0x0000 },
	{ CCI_REG16(0x2a34), 0x0800 },
	{ CCI_REG16(0x2a36), 0x7a10 },
	{ CCI_REG16(0x2a38), 0xd3d2 },
	{ CCI_REG16(0x2a3a), 0x7b00 },
	{ CCI_REG16(0x2a3c), 0x0800 },
	{ CCI_REG16(0x2a3e), 0x7b00 },
	{ CCI_REG16(0x2a40), 0x903f },
	{ CCI_REG16(0x2a42), 0x0005 },
	{ CCI_REG16(0x2a44), 0x2003 },
	{ CCI_REG16(0x2a46), 0x42d2 },
	{ CCI_REG16(0x2a48), 0x8664 },
	{ CCI_REG16(0x2a4a), 0x0b02 },
	{ CCI_REG16(0x2a4c), 0x531f },
	{ CCI_REG16(0x2a4e), 0x9382 },
	{ CCI_REG16(0x2a50), 0x7112 },
	{ CCI_REG16(0x2a52), 0x27ed },
	{ CCI_REG16(0x2a54), 0x4130 },
	{ CCI_REG16(0x2a56), 0x120b },
	{ CCI_REG16(0x2a58), 0x120a },
	{ CCI_REG16(0x2a5a), 0x1292 },
	{ CCI_REG16(0x2a5c), 0xd056 },
	{ CCI_REG16(0x2a5e), 0x421c },
	{ CCI_REG16(0x2a60), 0x865e },
	{ CCI_REG16(0x2a62), 0x4c0e },
	{ CCI_REG16(0x2a64), 0x5e0e },
	{ CCI_REG16(0x2a66), 0x5e0e },
	{ CCI_REG16(0x2a68), 0x5e0e },
	{ CCI_REG16(0x2a6a), 0x421d },
	{ CCI_REG16(0x2a6c), 0x865c },
	{ CCI_REG16(0x2a6e), 0x4d0f },
	{ CCI_REG16(0x2a70), 0x5f0f },
	{ CCI_REG16(0x2a72), 0x5f0f },
	{ CCI_REG16(0x2a74), 0xdf0e },
	{ CCI_REG16(0x2a76), 0x421b },
	{ CCI_REG16(0x2a78), 0x8660 },
	{ CCI_REG16(0x2a7a), 0x4b0f },
	{ CCI_REG16(0x2a7c), 0x5f0f },
	{ CCI_REG16(0x2a7e), 0xdf0e },
	{ CCI_REG16(0x2a80), 0x421a },
	{ CCI_REG16(0x2a82), 0x8662 },
	{ CCI_REG16(0x2a84), 0xda0e },
	{ CCI_REG16(0x2a86), 0x93c2 },
	{ CCI_REG16(0x2a88), 0x0381 },
	{ CCI_REG16(0x2a8a), 0x3454 },
	{ CCI_REG16(0x2a8c), 0xb3e2 },
	{ CCI_REG16(0x2a8e), 0x0380 },
	{ CCI_REG16(0x2a90), 0x240c },
	{ CCI_REG16(0x2a92), 0x903e },
	{ CCI_REG16(0x2a94), 0x0009 },
	{ CCI_REG16(0x2a96), 0x2445 },
	{ CCI_REG16(0x2a98), 0x903e },
	{ CCI_REG16(0x2a9a), 0x0005 },
	{ CCI_REG16(0x2a9c), 0x2439 },
	{ CCI_REG16(0x2a9e), 0x903e },
	{ CCI_REG16(0x2aa0), 0x000a },
	{ CCI_REG16(0x2aa2), 0x242b },
	{ CCI_REG16(0x2aa4), 0x903e },
	{ CCI_REG16(0x2aa6), 0x000b },
	{ CCI_REG16(0x2aa8), 0x241d },
	{ CCI_REG16(0x2aaa), 0x931d },
	{ CCI_REG16(0x2aac), 0x2418 },
	{ CCI_REG16(0x2aae), 0xc2e2 },
	{ CCI_REG16(0x2ab0), 0x1200 },
	{ CCI_REG16(0x2ab2), 0x931c },
	{ CCI_REG16(0x2ab4), 0x2411 },
	{ CCI_REG16(0x2ab6), 0xc2f2 },
	{ CCI_REG16(0x2ab8), 0x1200 },
	{ CCI_REG16(0x2aba), 0x931b },
	{ CCI_REG16(0x2abc), 0x240a },
	{ CCI_REG16(0x2abe), 0xc3e2 },
	{ CCI_REG16(0x2ac0), 0x1200 },
	{ CCI_REG16(0x2ac2), 0x931a },
	{ CCI_REG16(0x2ac4), 0x2403 },
	{ CCI_REG16(0x2ac6), 0xc3d2 },
	{ CCI_REG16(0x2ac8), 0x1200 },
	{ CCI_REG16(0x2aca), 0x3c34 },
	{ CCI_REG16(0x2acc), 0xd3d2 },
	{ CCI_REG16(0x2ace), 0x1200 },
	{ CCI_REG16(0x2ad0), 0x3c31 },
	{ CCI_REG16(0x2ad2), 0xd3e2 },
	{ CCI_REG16(0x2ad4), 0x1200 },
	{ CCI_REG16(0x2ad6), 0x3ff5 },
	{ CCI_REG16(0x2ad8), 0xd2f2 },
	{ CCI_REG16(0x2ada), 0x1200 },
	{ CCI_REG16(0x2adc), 0x3fee },
	{ CCI_REG16(0x2ade), 0xd2e2 },
	{ CCI_REG16(0x2ae0), 0x1200 },
	{ CCI_REG16(0x2ae2), 0x3fe7 },
	{ CCI_REG16(0x2ae4), 0x403f },
	{ CCI_REG16(0x2ae6), 0x1200 },
	{ CCI_REG16(0x2ae8), 0xc2ff },
	{ CCI_REG16(0x2aea), 0x0000 },
	{ CCI_REG16(0x2aec), 0xc2ef },
	{ CCI_REG16(0x2aee), 0x0000 },
	{ CCI_REG16(0x2af0), 0xd3ef },
	{ CCI_REG16(0x2af2), 0x0000 },
	{ CCI_REG16(0x2af4), 0xd3df },
	{ CCI_REG16(0x2af6), 0x0000 },
	{ CCI_REG16(0x2af8), 0x3c1d },
	{ CCI_REG16(0x2afa), 0x403f },
	{ CCI_REG16(0x2afc), 0x1200 },
	{ CCI_REG16(0x2afe), 0xd2ff },
	{ CCI_REG16(0x2b00), 0x0000 },
	{ CCI_REG16(0x2b02), 0xc2ef },
	{ CCI_REG16(0x2b04), 0x0000 },
	{ CCI_REG16(0x2b06), 0xd3ef },
	{ CCI_REG16(0x2b08), 0x0000 },
	{ CCI_REG16(0x2b0a), 0xc3df },
	{ CCI_REG16(0x2b0c), 0x0000 },
	{ CCI_REG16(0x2b0e), 0x3c12 },
	{ CCI_REG16(0x2b10), 0x403f },
	{ CCI_REG16(0x2b12), 0x1200 },
	{ CCI_REG16(0x2b14), 0xd2ff },
	{ CCI_REG16(0x2b16), 0x0000 },
	{ CCI_REG16(0x2b18), 0xc2ef },
	{ CCI_REG16(0x2b1a), 0x0000 },
	{ CCI_REG16(0x2b1c), 0xc3ef },
	{ CCI_REG16(0x2b1e), 0x0000 },
	{ CCI_REG16(0x2b20), 0x3ff4 },
	{ CCI_REG16(0x2b22), 0x403f },
	{ CCI_REG16(0x2b24), 0x1200 },
	{ CCI_REG16(0x2b26), 0xc2ff },
	{ CCI_REG16(0x2b28), 0x0000 },
	{ CCI_REG16(0x2b2a), 0xc2ef },
	{ CCI_REG16(0x2b2c), 0x0000 },
	{ CCI_REG16(0x2b2e), 0xc3ef },
	{ CCI_REG16(0x2b30), 0x0000 },
	{ CCI_REG16(0x2b32), 0x3fe0 },
	{ CCI_REG16(0x2b34), 0x413a },
	{ CCI_REG16(0x2b36), 0x413b },
	{ CCI_REG16(0x2b38), 0x4130 },
	{ CCI_REG16(0x2b3a), 0x4292 },
	{ CCI_REG16(0x2b3c), 0x0c34 },
	{ CCI_REG16(0x2b3e), 0x0202 },
	{ CCI_REG16(0x2b40), 0x1292 },
	{ CCI_REG16(0x2b42), 0xd006 },
	{ CCI_REG16(0x2b44), 0x93c2 },
	{ CCI_REG16(0x2b46), 0x861a },
	{ CCI_REG16(0x2b48), 0x2403 },
	{ CCI_REG16(0x2b4a), 0x407f },
	{ CCI_REG16(0x2b4c), 0x0003 },
	{ CCI_REG16(0x2b4e), 0x3c01 },
	{ CCI_REG16(0x2b50), 0x434f },
	{ CCI_REG16(0x2b52), 0x4fc2 },
	{ CCI_REG16(0x2b54), 0x023d },
	{ CCI_REG16(0x2b56), 0x425f },
	{ CCI_REG16(0x2b58), 0x861a },
	{ CCI_REG16(0x2b5a), 0x503f },
	{ CCI_REG16(0x2b5c), 0x0c7e },
	{ CCI_REG16(0x2b5e), 0x4f82 },
	{ CCI_REG16(0x2b60), 0x752a },
	{ CCI_REG16(0x2b62), 0x4130 },
	{ CCI_REG16(0x2b64), 0x7400 },
	{ CCI_REG16(0x2b66), 0x8050 },
	{ CCI_REG16(0x2b68), 0x30d8 },
	{ CCI_REG16(0x2b6a), 0x0021 },
	{ CCI_REG16(0x2b6c), 0x009d },
	{ CCI_REG16(0x2b6e), 0x005d },
	{ CCI_REG16(0x2b70), 0x21c3 },
	{ CCI_REG16(0x2b72), 0x21c0 },
	{ CCI_REG16(0x2b74), 0x0058 },
	{ CCI_REG16(0x2b76), 0x0007 },
	{ CCI_REG16(0x2b78), 0x5020 },
	{ CCI_REG16(0x2b7a), 0x5040 },
	{ CCI_REG16(0x2b7c), 0x5060 },
	{ CCI_REG16(0x2b7e), 0x0098 },
	{ CCI_REG16(0x2b80), 0x0057 },
	{ CCI_REG16(0x2b82), 0x5083 },
	{ CCI_REG16(0x2b84), 0x0912 },
	{ CCI_REG16(0x2b86), 0x15d3 },
	{ CCI_REG16(0x2b88), 0x0000 },
	{ CCI_REG16(0x2b8a), 0x702c },
	{ CCI_REG16(0x2b8c), 0x16d5 },
	{ CCI_REG16(0x2b8e), 0x20c3 },
	{ CCI_REG16(0x2b90), 0x0058 },
	{ CCI_REG16(0x2b92), 0x0001 },
	{ CCI_REG16(0x2b94), 0x20a4 },
	{ CCI_REG16(0x2b96), 0x700e },
	{ CCI_REG16(0x2b98), 0x2fa7 },
	{ CCI_REG16(0x2b9a), 0x50a0 },
	{ CCI_REG16(0x2b9c), 0x50c0 },
	{ CCI_REG16(0x2b9e), 0x1805 },
	{ CCI_REG16(0x2ba0), 0x0008 },
	{ CCI_REG16(0x2ba2), 0x0020 },
	{ CCI_REG16(0x2ba4), 0x0303 },
	{ CCI_REG16(0x2ba6), 0x00c8 },
	{ CCI_REG16(0x2ba8), 0x0045 },
	{ CCI_REG16(0x2baa), 0x0006 },
	{ CCI_REG16(0x2bac), 0x7002 },
	{ CCI_REG16(0x2bae), 0x0fdd },
	{ CCI_REG16(0x2bb0), 0x005d },
	{ CCI_REG16(0x2bb2), 0x21c3 },
	{ CCI_REG16(0x2bb4), 0x21c0 },
	{ CCI_REG16(0x2bb6), 0x21c3 },
	{ CCI_REG16(0x2bb8), 0x0058 },
	{ CCI_REG16(0x2bba), 0x2014 },
	{ CCI_REG16(0x2bbc), 0x20a4 },
	{ CCI_REG16(0x2bbe), 0x704e },
	{ CCI_REG16(0x2bc0), 0x2fa7 },
	{ CCI_REG16(0x2bc2), 0x50e0 },
	{ CCI_REG16(0x2bc4), 0x5100 },
	{ CCI_REG16(0x2bc6), 0x1345 },
	{ CCI_REG16(0x2bc8), 0x0004 },
	{ CCI_REG16(0x2bca), 0x2132 },
	{ CCI_REG16(0x2bcc), 0x7800 },
	{ CCI_REG16(0x2bce), 0x022e },
	{ CCI_REG16(0x2bd0), 0x0207 },
	{ CCI_REG16(0x2bd2), 0x2e78 },
	{ CCI_REG16(0x2bd4), 0x0002 },
	{ CCI_REG16(0x2bd6), 0x7e38 },
	{ CCI_REG16(0x2bd8), 0x0052 },
	{ CCI_REG16(0x2bda), 0x7e38 },
	{ CCI_REG16(0x2bdc), 0x065e },
	{ CCI_REG16(0x2bde), 0x5038 },
	{ CCI_REG16(0x2be0), 0x07de },
	{ CCI_REG16(0x2be2), 0x503a },
	{ CCI_REG16(0x2be4), 0x0e72 },
	{ CCI_REG16(0x2be6), 0x507a },
	{ CCI_REG16(0x2be8), 0x0f62 },
	{ CCI_REG16(0x2bea), 0x5030 },
	{ CCI_REG16(0x2bec), 0x0e62 },
	{ CCI_REG16(0x2bee), 0x0ff0 },
	{ CCI_REG16(0x2bf0), 0x0702 },
	{ CCI_REG16(0x2bf2), 0x7400 },
	{ CCI_REG16(0x2bf4), 0x2002 },
	{ CCI_REG16(0x2bf6), 0x7023 },
	{ CCI_REG16(0x2bf8), 0x0fc1 },
	{ CCI_REG16(0x2bfa), 0x705e },
	{ CCI_REG16(0x2bfc), 0x0fc0 },
	{ CCI_REG16(0x2bfe), 0x7800 },
	{ CCI_REG16(0x2c00), 0x0061 },
	{ CCI_REG16(0x2c02), 0x7400 },
	{ CCI_REG16(0x2c04), 0x2004 },
	{ CCI_REG16(0x2c06), 0x7023 },
	{ CCI_REG16(0x2c08), 0x0fc2 },
	{ CCI_REG16(0x2c0a), 0x705e },
	{ CCI_REG16(0x2c0c), 0x0fc0 },
	{ CCI_REG16(0x2c0e), 0x7800 },
	{ CCI_REG16(0x2c10), 0x7400 },
	{ CCI_REG16(0x2c12), 0x2008 },
	{ CCI_REG16(0x2c14), 0x7023 },
	{ CCI_REG16(0x2c16), 0x0fc3 },
	{ CCI_REG16(0x2c18), 0x705e },
	{ CCI_REG16(0x2c1a), 0x0fc0 },
	{ CCI_REG16(0x2c1c), 0x7800 },
	{ CCI_REG16(0x2c1e), 0x7400 },
	{ CCI_REG16(0x2c20), 0x0004 },
	{ CCI_REG16(0x2c22), 0x70df },
	{ CCI_REG16(0x2c24), 0x2f1f },
	{ CCI_REG16(0x2c26), 0x7002 },
	{ CCI_REG16(0x2c28), 0x2f01 },
	{ CCI_REG16(0x2c2a), 0x7800 },
	{ CCI_REG16(0x2c2c), 0x7400 },
	{ CCI_REG16(0x2c2e), 0x2010 },
	{ CCI_REG16(0x2c30), 0x7023 },
	{ CCI_REG16(0x2c32), 0x0fc4 },
	{ CCI_REG16(0x2c34), 0x705e },
	{ CCI_REG16(0x2c36), 0x0fc0 },
	{ CCI_REG16(0x2c38), 0x7800 },
	{ CCI_REG16(0x2c3a), 0x7400 },
	{ CCI_REG16(0x2c3c), 0x0003 },
	{ CCI_REG16(0x2c3e), 0x70df },
	{ CCI_REG16(0x2c40), 0x2f1f },
	{ CCI_REG16(0x2c42), 0x7002 },
	{ CCI_REG16(0x2c44), 0x2f01 },
	{ CCI_REG16(0x2c46), 0x7800 },
	{ CCI_REG16(0x2c48), 0x7400 },
	{ CCI_REG16(0x2c4a), 0x0002 },
	{ CCI_REG16(0x2c4c), 0x70df },
	{ CCI_REG16(0x2c4e), 0x2f1f },
	{ CCI_REG16(0x2c50), 0x7002 },
	{ CCI_REG16(0x2c52), 0x2f01 },
	{ CCI_REG16(0x2c54), 0x7800 },
	{ CCI_REG16(0x2c56), 0x7400 },
	{ CCI_REG16(0x2c58), 0x2008 },
	{ CCI_REG16(0x2c5a), 0x7023 },
	{ CCI_REG16(0x2c5c), 0x0fc3 },
	{ CCI_REG16(0x2c5e), 0x705e },
	{ CCI_REG16(0x2c60), 0x0fc0 },
	{ CCI_REG16(0x2c62), 0x7800 },
	{ CCI_REG16(0x2c64), 0x0000 },
	{ CCI_REG16(0x2c66), 0xbb64 },
	{ CCI_REG16(0x2c68), 0x0000 },
	{ CCI_REG16(0x2c6a), 0xbb64 },
	{ CCI_REG16(0x2c6c), 0xbbce },
	{ CCI_REG16(0x2c6e), 0x0002 },
	{ CCI_REG16(0x2c70), 0x0063 },
	{ CCI_REG16(0x2c72), 0xbbf2 },
	{ CCI_REG16(0x2c74), 0x0063 },
	{ CCI_REG16(0x2c76), 0xbc02 },
	{ CCI_REG16(0x2c78), 0x0063 },
	{ CCI_REG16(0x2c7a), 0xbc2c },
	{ CCI_REG16(0x2c7c), 0x0063 },
	{ CCI_REG16(0x2c7e), 0xbc3a },
	{ CCI_REG16(0x2c80), 0xbc00 },
	{ CCI_REG16(0x2c82), 0x0004 },
	{ CCI_REG16(0x2c84), 0x0063 },
	{ CCI_REG16(0x2c86), 0xbc2c },
	{ CCI_REG16(0x2c88), 0x0063 },
	{ CCI_REG16(0x2c8a), 0xbc56 },
	{ CCI_REG16(0x2c8c), 0x0063 },
	{ CCI_REG16(0x2c8e), 0xbbf2 },
	{ CCI_REG16(0x2c90), 0x0063 },
	{ CCI_REG16(0x2c92), 0xbc48 },
	{ CCI_REG16(0x2c94), 0xbc00 },
	{ CCI_REG16(0x2c96), 0x0004 },
	{ CCI_REG16(0x2c98), 0x0063 },
	{ CCI_REG16(0x2c9a), 0xbbf2 },
	{ CCI_REG16(0x2c9c), 0x0063 },
	{ CCI_REG16(0x2c9e), 0xbc48 },
	{ CCI_REG16(0x2ca0), 0x0063 },
	{ CCI_REG16(0x2ca2), 0xbc2c },
	{ CCI_REG16(0x2ca4), 0x0063 },
	{ CCI_REG16(0x2ca6), 0xbc3a },
	{ CCI_REG16(0x2ca8), 0xbc00 },
	{ CCI_REG16(0x2caa), 0x0004 },
	{ CCI_REG16(0x2cac), 0x0063 },
	{ CCI_REG16(0x2cae), 0xbc2c },
	{ CCI_REG16(0x2cb0), 0x0063 },
	{ CCI_REG16(0x2cb2), 0xbc3a },
	{ CCI_REG16(0x2cb4), 0x0063 },
	{ CCI_REG16(0x2cb6), 0xbbf2 },
	{ CCI_REG16(0x2cb8), 0x0063 },
	{ CCI_REG16(0x2cba), 0xbc48 },
	{ CCI_REG16(0x2cbc), 0xbc00 },
	{ CCI_REG16(0x2cbe), 0x0004 },
	{ CCI_REG16(0x2cc0), 0x0035 },
	{ CCI_REG16(0x2cc2), 0x0037 },
	{ CCI_REG16(0x2cc4), 0x003f },
	{ CCI_REG16(0x2cc6), 0x0157 },
	{ CCI_REG16(0x2cc8), 0x0027 },
	{ CCI_REG16(0x2cca), 0x0023 },
	{ CCI_REG16(0x2ccc), 0x004b },
	{ CCI_REG16(0x2cce), 0x01c9 },
	{ CCI_REG16(0x2cd0), 0x0091 },
	{ CCI_REG16(0x2cd2), 0x0035 },
	{ CCI_REG16(0x2cd4), 0x0034 },
	{ CCI_REG16(0x2cd6), 0xffff },
	{ CCI_REG16(0x2cd8), 0x0028 },
	{ CCI_REG16(0x2cda), 0x0050 },
	{ CCI_REG16(0x2cdc), 0x0000 },
	{ CCI_REG16(0x2cde), 0x0000 },
	{ CCI_REG16(0x2ce0), 0xbcc0 },
	{ CCI_REG16(0x2ce2), 0xbc64 },
	{ CCI_REG16(0x2ce4), 0xbcd8 },
	{ CCI_REG16(0x2ce6), 0xbc70 },
	{ CCI_REG16(0x2ce8), 0xbc84 },
	{ CCI_REG16(0x2cea), 0xbc70 },
	{ CCI_REG16(0x2cec), 0xbc84 },
	{ CCI_REG16(0x2cee), 0x0000 },
	{ CCI_REG16(0x2cf0), 0x0000 },
	{ CCI_REG16(0x2cf2), 0x0000 },
	{ CCI_REG16(0x2cf4), 0x0000 },
	{ CCI_REG16(0x2cf6), 0x0000 },
	{ CCI_REG16(0x2cf8), 0x0000 },
	{ CCI_REG16(0x2cfa), 0x0000 },
	{ CCI_REG16(0x2cfc), 0x0000 },
	{ CCI_REG16(0x2cfe), 0x0000 },
	{ CCI_REG16(0x2d00), 0x0000 },
	{ CCI_REG16(0x2d02), 0x0000 },
	{ CCI_REG16(0x2d04), 0x0000 },
	{ CCI_REG16(0x2d06), 0xbc70 },
	{ CCI_REG16(0x2d08), 0xbc84 },
	{ CCI_REG16(0x2d0a), 0xbc98 },
	{ CCI_REG16(0x2d0c), 0xbcac },
	{ CCI_REG16(0x2d0e), 0x0000 },
	{ CCI_REG16(0x2d10), 0x0000 },
	{ CCI_REG16(0x2d12), 0x0000 },
	{ CCI_REG16(0x2d14), 0x0000 },
	{ CCI_REG16(0x2d16), 0x0000 },
	{ CCI_REG16(0x2d18), 0x0000 },
	{ CCI_REG16(0x2d1a), 0x0000 },
	{ CCI_REG16(0x2d1c), 0x0000 },
	{ CCI_REG16(0x2d1e), 0x0000 },
	{ CCI_REG16(0x2d20), 0x0000 },
	{ CCI_REG16(0x2d22), 0x0000 },
	{ CCI_REG16(0x2d24), 0x0000 },
	{ CCI_REG16(0x2e38), 0x0040 },
	{ CCI_REG16(0x2e3a), 0x0042 },
	{ CCI_REG16(0x2e3c), 0x0048 },
	{ CCI_REG16(0x2e3e), 0x0050 },
	{ CCI_REG16(0x2e40), 0x0055 },
	{ CCI_REG16(0x2e42), 0x005d },
	{ CCI_REG16(0x2e44), 0x0065 },
	{ CCI_REG16(0x2e46), 0x0067 },
	{ CCI_REG16(0x2e48), 0x0068 },
	{ CCI_REG16(0x2e4a), 0x006e },
	{ CCI_REG16(0x2e4c), 0x0075 },
	{ CCI_REG16(0x2e4e), 0x007a },
	{ CCI_REG16(0x2e50), 0x0081 },
	{ CCI_REG16(0x2e52), 0x0085 },
	{ CCI_REG16(0x2e54), 0x0088 },
	{ CCI_REG16(0x2e56), 0x0091 },
	{ CCI_REG16(0x2e58), 0x0093 },
	{ CCI_REG16(0x2e5a), 0x0098 },
	{ CCI_REG16(0x2e5c), 0x009e },
	{ CCI_REG16(0x2e5e), 0x00a1 },
	{ CCI_REG16(0x2e60), 0x00a8 },
	{ CCI_REG16(0x2e62), 0x00ad },
	{ CCI_REG16(0x2e64), 0x00bb },
	{ CCI_REG16(0x2e66), 0x00c5 },
	{ CCI_REG16(0x2e68), 0x00cc },
	{ CCI_REG16(0x2e6a), 0x00d1 },
	{ CCI_REG16(0x2e6c), 0x00cf },
	{ CCI_REG16(0x2e6e), 0x00cd },
	{ CCI_REG16(0x2e70), 0x00da },
	{ CCI_REG16(0x2e72), 0x00d8 },
	{ CCI_REG16(0x2e74), 0x00e8 },
	{ CCI_REG16(0x2e76), 0x00e8 },
	{ CCI_REG16(0x2e78), 0x0200 },
	{ CCI_REG16(0x2e7a), 0x0200 },
	{ CCI_REG16(0x2e7c), 0x0200 },
	{ CCI_REG16(0x2e7e), 0x0200 },
	{ CCI_REG16(0x2e80), 0x0200 },
	{ CCI_REG16(0x2e82), 0x0200 },
	{ CCI_REG16(0x2e84), 0x0200 },
	{ CCI_REG16(0x2e86), 0x0200 },
	{ CCI_REG16(0x2e88), 0x0200 },
	{ CCI_REG16(0x2e8a), 0x0200 },
	{ CCI_REG16(0x2e8c), 0x0200 },
	{ CCI_REG16(0x2e8e), 0x0200 },
	{ CCI_REG16(0x2e90), 0x0200 },
	{ CCI_REG16(0x2e92), 0x0200 },
	{ CCI_REG16(0x2e94), 0x0200 },
	{ CCI_REG16(0x2e96), 0x0200 },
	{ CCI_REG16(0x2e98), 0x0200 },
	{ CCI_REG16(0x2e9a), 0x0200 },
	{ CCI_REG16(0x2e9c), 0x0200 },
	{ CCI_REG16(0x2e9e), 0x0200 },
	{ CCI_REG16(0x2ea0), 0x0200 },
	{ CCI_REG16(0x2ea2), 0x0200 },
	{ CCI_REG16(0x2ea4), 0x0200 },
	{ CCI_REG16(0x2ea6), 0x0200 },
	{ CCI_REG16(0x2ea8), 0x0200 },
	{ CCI_REG16(0x2eaa), 0x0200 },
	{ CCI_REG16(0x2eac), 0x0200 },
	{ CCI_REG16(0x2eae), 0x0200 },
	{ CCI_REG16(0x2eb0), 0x0200 },
	{ CCI_REG16(0x2eb2), 0x0200 },
	{ CCI_REG16(0x2eb4), 0x0200 },
	{ CCI_REG16(0x2eb6), 0x0200 },
	{ CCI_REG16(0x2eb8), 0x0200 },
	{ CCI_REG16(0x2eba), 0x0200 },
	{ CCI_REG16(0x2ebc), 0x0200 },
	{ CCI_REG16(0x2ebe), 0x0200 },
	{ CCI_REG16(0x2ec0), 0x0200 },
	{ CCI_REG16(0x2ec2), 0x0200 },
	{ CCI_REG16(0x2ec4), 0x0200 },
	{ CCI_REG16(0x2ec6), 0x0200 },
	{ CCI_REG16(0x2ec8), 0x0200 },
	{ CCI_REG16(0x2eca), 0x0200 },
	{ CCI_REG16(0x2ecc), 0x0200 },
	{ CCI_REG16(0x2ece), 0x0200 },
	{ CCI_REG16(0x2ed0), 0x0200 },
	{ CCI_REG16(0x2ed2), 0x0200 },
	{ CCI_REG16(0x2ed4), 0x0200 },
	{ CCI_REG16(0x2ed6), 0x0200 },
	{ CCI_REG16(0x2ed8), 0x0200 },
	{ CCI_REG16(0x2eda), 0x0200 },
	{ CCI_REG16(0x2edc), 0x0200 },
	{ CCI_REG16(0x2ede), 0x0200 },
	{ CCI_REG16(0x2ee0), 0x0200 },
	{ CCI_REG16(0x2ee2), 0x0200 },
	{ CCI_REG16(0x2ee4), 0x0200 },
	{ CCI_REG16(0x2ee6), 0x0200 },
	{ CCI_REG16(0x2ee8), 0x0200 },
	{ CCI_REG16(0x2eea), 0x0200 },
	{ CCI_REG16(0x2eec), 0x0200 },
	{ CCI_REG16(0x2eee), 0x0200 },
	{ CCI_REG16(0x2ef0), 0x0200 },
	{ CCI_REG16(0x2ef2), 0x0200 },
	{ CCI_REG16(0x2ef4), 0x0200 },
	{ CCI_REG16(0x2ef6), 0x0200 },
	{ CCI_REG16(0x2ef8), 0x0200 },
	{ CCI_REG16(0x2efa), 0x0200 },
	{ CCI_REG16(0x2efc), 0x0200 },
	{ CCI_REG16(0x2efe), 0x0200 },
	{ CCI_REG16(0x2f00), 0x0200 },
	{ CCI_REG16(0x2f02), 0x0200 },
	{ CCI_REG16(0x2f04), 0x0200 },
	{ CCI_REG16(0x2f06), 0x0200 },
	{ CCI_REG16(0x2f08), 0x0200 },
	{ CCI_REG16(0x2f0a), 0x0200 },
	{ CCI_REG16(0x2f0c), 0x0200 },
	{ CCI_REG16(0x2f0e), 0x0200 },
	{ CCI_REG16(0x2f10), 0x0200 },
	{ CCI_REG16(0x2f12), 0x0200 },
	{ CCI_REG16(0x2f14), 0x0200 },
	{ CCI_REG16(0x2f16), 0x0200 },
	{ CCI_REG16(0x2f18), 0x0200 },
	{ CCI_REG16(0x2f1a), 0x0200 },
	{ CCI_REG16(0x2f1c), 0x0200 },
	{ CCI_REG16(0x2f1e), 0x0200 },
	{ CCI_REG16(0x2f20), 0x0200 },
	{ CCI_REG16(0x2f22), 0x0200 },
	{ CCI_REG16(0x2f24), 0x0200 },
	{ CCI_REG16(0x2f26), 0x0200 },
	{ CCI_REG16(0x2f28), 0x0200 },
	{ CCI_REG16(0x2f2a), 0x0200 },
	{ CCI_REG16(0x2f2c), 0x0200 },
	{ CCI_REG16(0x2f2e), 0x0200 },
	{ CCI_REG16(0x2f30), 0x0200 },
	{ CCI_REG16(0x2f32), 0x0200 },
	{ CCI_REG16(0x2f34), 0x0200 },
	{ CCI_REG16(0x2f36), 0x0200 },
	{ CCI_REG16(0x2f38), 0x0200 },
	{ CCI_REG16(0x2f3a), 0x0200 },
	{ CCI_REG16(0x2f3c), 0x0200 },
	{ CCI_REG16(0x2f3e), 0x0200 },
	{ CCI_REG16(0x2f40), 0x0200 },
	{ CCI_REG16(0x2f42), 0x0200 },
	{ CCI_REG16(0x2f44), 0x0200 },
	{ CCI_REG16(0x2f46), 0x0200 },
	{ CCI_REG16(0x2f48), 0x0200 },
	{ CCI_REG16(0x2f4a), 0x0200 },
	{ CCI_REG16(0x2f4c), 0x0200 },
	{ CCI_REG16(0x2f4e), 0x0200 },
	{ CCI_REG16(0x2f50), 0x0200 },
	{ CCI_REG16(0x2f52), 0x0200 },
	{ CCI_REG16(0x2f54), 0x0200 },
	{ CCI_REG16(0x2f56), 0x0200 },
	{ CCI_REG16(0x2f58), 0x0200 },
	{ CCI_REG16(0x2f5a), 0x0200 },
	{ CCI_REG16(0x2f5c), 0x0200 },
	{ CCI_REG16(0x2f5e), 0x0200 },
	{ CCI_REG16(0x2f60), 0x0200 },
	{ CCI_REG16(0x2f62), 0x0200 },
	{ CCI_REG16(0x2f64), 0x0200 },
	{ CCI_REG16(0x2f66), 0x0200 },
	{ CCI_REG16(0x2f68), 0x0200 },
	{ CCI_REG16(0x2f6a), 0x0200 },
	{ CCI_REG16(0x2f6c), 0x0200 },
	{ CCI_REG16(0x2f6e), 0x0200 },
	{ CCI_REG16(0x2f70), 0x0200 },
	{ CCI_REG16(0x2f72), 0x0200 },
	{ CCI_REG16(0x2f74), 0x0200 },
	{ CCI_REG16(0x2f76), 0x0200 },
	{ CCI_REG16(0x363e), 0xbe38 },
	{ CCI_REG16(0x3640), 0xbd06 },
	{ CCI_REG16(0x3642), 0xbce4 },
	{ CCI_REG16(0x3644), 0xd13e },
	{ CCI_REG16(0x3646), 0xbce6 },
	{ CCI_REG16(0x3648), 0xbce2 },
	{ CCI_REG16(0x364a), 0x0000 },
	{ CCI_REG16(0x364c), 0x0000 },
	{ CCI_REG16(0x364e), 0x0000 },
	{ CCI_REG16(0x3650), 0x0000 },
	{ CCI_REG16(0x3652), 0x0000 },
	{ CCI_REG16(0x3654), 0x0000 },
	{ CCI_REG16(0x3656), 0x0000 },
	{ CCI_REG16(0x3658), 0x0000 },
	{ CCI_REG16(0x365a), 0x0000 },
	{ CCI_REG16(0x365c), 0x0000 },
	{ CCI_REG16(0x365e), 0x0000 },
	{ CCI_REG16(0x3660), 0x0000 },
	{ CCI_REG16(0x3662), 0x0000 },
	{ CCI_REG16(0x2f78), 0x0042 },
	{ CCI_REG16(0x2f7a), 0x004c },
	{ CCI_REG16(0x2f7c), 0x0078 },
	{ CCI_REG16(0x2f7e), 0x00a1 },
	{ CCI_REG16(0x2f80), 0x00a4 },
	{ CCI_REG16(0x2f82), 0x07ff },
	{ CCI_REG16(0x2f84), 0x0042 },
	{ CCI_REG16(0x2f86), 0x0048 },
	{ CCI_REG16(0x2f88), 0x00a0 },
	{ CCI_REG16(0x2f8a), 0x0106 },
	{ CCI_REG16(0x2f8c), 0x01fd },
	{ CCI_REG16(0x2f8e), 0x07ff },
	{ CCI_REG16(0x2f90), 0x0042 },
	{ CCI_REG16(0x2f92), 0x0048 },
	{ CCI_REG16(0x2f94), 0x00a0 },
	{ CCI_REG16(0x2f96), 0x0106 },
	{ CCI_REG16(0x2f98), 0x01fd },
	{ CCI_REG16(0x2f9a), 0x07ff },
	{ CCI_REG16(0x2f9c), 0x0042 },
	{ CCI_REG16(0x2f9e), 0x004c },
	{ CCI_REG16(0x2fa0), 0x005a },
	{ CCI_REG16(0x2fa2), 0x00a0 },
	{ CCI_REG16(0x2fa4), 0x00a3 },
	{ CCI_REG16(0x2fa6), 0x07ff },
	{ CCI_REG16(0x2fa8), 0x1014 },
	{ CCI_REG16(0x2faa), 0x0001 },
	{ CCI_REG16(0x2fac), 0x1007 },
	{ CCI_REG16(0x2fae), 0x0015 },
	{ CCI_REG16(0x2fb0), 0x000a },
	{ CCI_REG16(0x2fb2), 0x1013 },
	{ CCI_REG16(0x2fb4), 0x1002 },
	{ CCI_REG16(0x2fb6), 0x0009 },
	{ CCI_REG16(0x2fb8), 0x000e },
	{ CCI_REG16(0x2fba), 0x0004 },
	{ CCI_REG16(0x2fbc), 0x1013 },
	{ CCI_REG16(0x2fbe), 0x1002 },
	{ CCI_REG16(0x2fc0), 0x0009 },
	{ CCI_REG16(0x2fc2), 0x000e },
	{ CCI_REG16(0x2fc4), 0x0004 },
	{ CCI_REG16(0x2fc6), 0x1009 },
	{ CCI_REG16(0x2fc8), 0x1009 },
	{ CCI_REG16(0x2fca), 0x1001 },
	{ CCI_REG16(0x2fcc), 0x1027 },
	{ CCI_REG16(0x2fce), 0x000e },
	{ CCI_REG16(0x2fd0), 0x805a },
	{ CCI_REG16(0x2fd2), 0x8115 },
	{ CCI_REG16(0x2fd4), 0x0025 },
	{ CCI_REG16(0x2fd6), 0x8aa4 },
	{ CCI_REG16(0x2fd8), 0x8637 },
	{ CCI_REG16(0x2fda), 0x0000 },
	{ CCI_REG16(0x2fdc), 0x8035 },
	{ CCI_REG16(0x2fde), 0x8173 },
	{ CCI_REG16(0x2fe0), 0x8535 },
	{ CCI_REG16(0x2fe2), 0x8909 },
	{ CCI_REG16(0x2fe4), 0x0816 },
	{ CCI_REG16(0x2fe6), 0x0000 },
	{ CCI_REG16(0x2fe8), 0x8035 },
	{ CCI_REG16(0x2fea), 0x8173 },
	{ CCI_REG16(0x2fec), 0x8535 },
	{ CCI_REG16(0x2fee), 0x8909 },
	{ CCI_REG16(0x2ff0), 0x0816 },
	{ CCI_REG16(0x2ff2), 0x0000 },
	{ CCI_REG16(0x2ff4), 0x808f },
	{ CCI_REG16(0x2ff6), 0x803e },
	{ CCI_REG16(0x2ff8), 0x81f9 },
	{ CCI_REG16(0x2ffa), 0x0c68 },
	{ CCI_REG16(0x2ffc), 0x885a },
	{ CCI_REG16(0x2ffe), 0x0000 },
	{ CCI_REG16(0x0266), 0x0001 },
	{ CCI_REG16(0x0268), 0x00eb },
	{ CCI_REG16(0x026a), 0xffff },
	{ CCI_REG16(0x026c), 0x00ff },
	{ CCI_REG16(0x026e), 0x0000 },
	{ CCI_REG16(0x0360), 0x9e8e },
	{ CCI_REG16(0x0384), 0x0004 },
	{ CCI_REG16(0x0386), 0x0233 },
	{ CCI_REG16(0x0388), 0x7133 },
	{ CCI_REG16(0x038a), 0x02cd },
	{ CCI_REG16(0x038c), 0x4ecd },
	{ CCI_REG16(0x038e), 0x0041 },
	{ CCI_REG16(0x0390), 0x0200 },
	{ CCI_REG16(0x0392), 0x012c },
	{ CCI_REG16(0x0414), 0x0220 },
	{ CCI_REG16(0x0450), 0x0032 },
	{ CCI_REG16(0x0452), 0x0040 },
	{ CCI_REG16(0x0600), 0x1130 },
	{ CCI_REG16(0x0602), 0x3012 },
	{ CCI_REG16(0x0604), 0x8048 },
	{ CCI_REG16(0x060e), 0x0000 },
	{ CCI_REG16(0x065e), 0x07ff },
	{ CCI_REG16(0x0660), 0x0002 },
	{ CCI_REG16(0x0686), 0x0240 },
	{ CCI_REG16(0x0688), 0x00ca },
	{ CCI_REG16(0x068a), 0x0041 },
	{ CCI_REG16(0x06aa), 0x00ff },
	{ CCI_REG16(0x0f06), 0x0002 },
	{ CCI_REG16(0x0a02), 0x0084 },
	{ CCI_REG16(0x0a04), 0x0094 },
	{ CCI_REG16(0x0a06), 0x8181 },
	{ CCI_REG16(0x0a08), 0x888f },
	{ CCI_REG16(0x0a0a), 0xa664 },
	{ CCI_REG16(0x0a0c), 0xf051 },
	{ CCI_REG16(0x0a0e), 0xec00 },
	{ CCI_REG16(0x0a12), 0x0000 },
	{ CCI_REG16(0x0a16), 0xcccc },
	{ CCI_REG16(0x0a18), 0x0008 },
	{ CCI_REG16(0x0a1a), 0x7e34 },
	{ CCI_REG16(0x0a1e), 0x018f },
	{ CCI_REG16(0x0c00), 0x0021 },
	{ CCI_REG16(0x0c16), 0x0002 },
	{ CCI_REG16(0x0708), 0x6fc0 },
	{ CCI_REG16(0x070c), 0x0000 },
	{ CCI_REG16(0x0780), 0x010f },
	{ CCI_REG16(0x1218), 0x7026 },
	{ CCI_REG16(0x1034), 0x0600 },
	{ CCI_REG16(0x1036), 0x0208 },
	{ CCI_REG16(0x105a), 0x0001 },
	{ CCI_REG16(0x027e), 0x0100 },
};

/* 4208x3120 @ 30fps, 1440 Mbps per lane */
static const struct cci_reg_sequence hi1339_4208x3120_regs[] = {
	{ CCI_REG16(0x2e38), 0x0040 },
	{ CCI_REG16(0x2e3a), 0x003e },
	{ CCI_REG16(0x2e3c), 0x0042 },
	{ CCI_REG16(0x2e3e), 0x0046 },
	{ CCI_REG16(0x2e40), 0x0046 },
	{ CCI_REG16(0x2e42), 0x004a },
	{ CCI_REG16(0x2e44), 0x0054 },
	{ CCI_REG16(0x2e46), 0x0054 },
	{ CCI_REG16(0x2e48), 0x005c },
	{ CCI_REG16(0x2e4a), 0x0064 },
	{ CCI_REG16(0x2e4c), 0x0065 },
	{ CCI_REG16(0x2e4e), 0x0070 },
	{ CCI_REG16(0x2e50), 0x0079 },
	{ CCI_REG16(0x2e52), 0x007b },
	{ CCI_REG16(0x2e54), 0x007f },
	{ CCI_REG16(0x2e56), 0x0085 },
	{ CCI_REG16(0x2e58), 0x0086 },
	{ CCI_REG16(0x2e5a), 0x0091 },
	{ CCI_REG16(0x2e5c), 0x0096 },
	{ CCI_REG16(0x2e5e), 0x0097 },
	{ CCI_REG16(0x2e60), 0x00a4 },
	{ CCI_REG16(0x2e62), 0x00ad },
	{ CCI_REG16(0x2e64), 0x00af },
	{ CCI_REG16(0x2e66), 0x00c1 },
	{ CCI_REG16(0x2e68), 0x00bd },
	{ CCI_REG16(0x2e6a), 0x00c0 },
	{ CCI_REG16(0x2e6c), 0x00c5 },
	{ CCI_REG16(0x2e6e), 0x00c6 },
	{ CCI_REG16(0x2e70), 0x00bd },
	{ CCI_REG16(0x2e72), 0x00d1 },
	{ CCI_REG16(0x2e74), 0x00d5 },
	{ CCI_REG16(0x0204), 0x00c0 },
	{ CCI_REG16(0x0206), 0x02d0 },
	{ CCI_REG16(0x020a), 0x0d00 },
	{ CCI_REG16(0x020e), 0x0d04 },
	{ CCI_REG16(0x0224), 0x002e },
	{ CCI_REG16(0x022a), 0x0017 },
	{ CCI_REG16(0x022c), 0x0e1f },
	{ CCI_REG16(0x022e), 0x0c61 },
	{ CCI_REG16(0x0234), 0x1111 },
	{ CCI_REG16(0x0236), 0x1111 },
	{ CCI_REG16(0x0238), 0x1111 },
	{ CCI_REG16(0x023a), 0x1111 },
	{ CCI_REG16(0x0248), 0x0100 },
	{ CCI_REG16(0x0250), 0x0000 },
	{ CCI_REG16(0x0252), 0x0006 },
	{ CCI_REG16(0x0254), 0x0000 },
	{ CCI_REG16(0x0256), 0x0000 },
	{ CCI_REG16(0x0258), 0x0000 },
	{ CCI_REG16(0x025a), 0x0000 },
	{ CCI_REG16(0x025c), 0x0000 },
	{ CCI_REG16(0x025e), 0x0202 },
	{ CCI_REG16(0x0380), 0x00d2 },
	{ CCI_REG16(0x0662), 0x1010 },
	{ CCI_REG16(0x0664), 0x0e0e },
	{ CCI_REG16(0x06bc), 0x85f0 },
	{ CCI_REG16(0x06be), 0x8600 },
	{ CCI_REG16(0x06c0), 0x8380 },
	{ CCI_REG16(0x06c2), 0x8380 },
	{ CCI_REG16(0x0f00), 0x0000 },
	{ CCI_REG16(0x0f04), 0x0008 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b04), 0x00dc },
	{ CCI_REG16(0x0b12), 0x1070 },
	{ CCI_REG16(0x0b14), 0x0c30 },
	{ CCI_REG16(0x0a10), 0x9c60 },
	{ CCI_REG16(0x0c14), 0x0008 },
	{ CCI_REG16(0x0c18), 0x1070 },
	{ CCI_REG16(0x0c1a), 0x0c30 },
	{ CCI_REG16(0x0730), 0x0101 },
	{ CCI_REG16(0x0732), 0x0300 },
	{ CCI_REG16(0x0734), 0x0300 },
	{ CCI_REG16(0x0736), 0x0048 },
	{ CCI_REG16(0x0738), 0x0002 },
	{ CCI_REG16(0x073c), 0x0301 },
	{ CCI_REG16(0x0740), 0x0100 },
	{ CCI_REG16(0x0742), 0x0300 },
	{ CCI_REG16(0x0744), 0x0300 },
	{ CCI_REG16(0x0746), 0x00b4 },
	{ CCI_REG16(0x0748), 0x0002 },
	{ CCI_REG16(0x074a), 0x0700 },
	{ CCI_REG16(0x074c), 0x8000 },
	{ CCI_REG16(0x074e), 0x0000 },
	{ CCI_REG16(0x0750), 0x0000 },
	{ CCI_REG16(0x1200), 0xf9fd },
	{ CCI_REG16(0x1000), 0x0300 },
	{ CCI_REG16(0x1002), 0xc311 },
	{ CCI_REG16(0x1004), 0x2bb0 },
	{ CCI_REG16(0x1010), 0x0400 },
	{ CCI_REG16(0x1012), 0x0189 },
	{ CCI_REG16(0x1014), 0x0056 },
	{ CCI_REG16(0x1016), 0x0056 },
	{ CCI_REG16(0x1018), 0x0080 },
	{ CCI_REG16(0x101a), 0x0056 },
	{ CCI_REG16(0x1020), 0xc10c },
	{ CCI_REG16(0x1022), 0x0b36 },
	{ CCI_REG16(0x1024), 0x050d },
	{ CCI_REG16(0x1026), 0x1311 },
	{ CCI_REG16(0x1028), 0x1b0e },
	{ CCI_REG16(0x102a), 0x140a },
	{ CCI_REG16(0x102c), 0x2100 },
	{ CCI_REG16(0x1038), 0x1100 },
	{ CCI_REG16(0x103e), 0x0001 },
	{ CCI_REG16(0x1042), 0x0108 },
	{ CCI_REG16(0x1044), 0x0100 },
	{ CCI_REG16(0x1046), 0x0004 },
	{ CCI_REG16(0x1048), 0x0100 },
	{ CCI_REG16(0x1066), 0x0d7f },
	{ CCI_REG16(0x1600), 0xe000 },
	{ CCI_REG16(0x1608), 0x0040 },
	{ CCI_REG16(0x160a), 0x1000 },
	{ CCI_REG16(0x160e), 0x0c00 },
	{ CCI_REG16(0x1a00), 0x0140 },
	{ CCI_REG16(0x1a02), 0x2244 },
	{ CCI_REG16(0x1a04), 0x2204 },
};

/* 2104x1560 @ 30fps (2x2 binned), 624 Mbps per lane */
static const struct cci_reg_sequence hi1339_2104x1560_regs[] = {
	{ CCI_REG16(0x2e38), 0x0040 },
	{ CCI_REG16(0x2e3a), 0x003d },
	{ CCI_REG16(0x2e3c), 0x0042 },
	{ CCI_REG16(0x2e3e), 0x0046 },
	{ CCI_REG16(0x2e40), 0x004e },
	{ CCI_REG16(0x2e42), 0x0053 },
	{ CCI_REG16(0x2e44), 0x0059 },
	{ CCI_REG16(0x2e46), 0x0060 },
	{ CCI_REG16(0x2e48), 0x0066 },
	{ CCI_REG16(0x2e4a), 0x0069 },
	{ CCI_REG16(0x2e4c), 0x006d },
	{ CCI_REG16(0x2e4e), 0x0076 },
	{ CCI_REG16(0x2e50), 0x007d },
	{ CCI_REG16(0x2e52), 0x0087 },
	{ CCI_REG16(0x2e54), 0x0090 },
	{ CCI_REG16(0x2e56), 0x0097 },
	{ CCI_REG16(0x2e58), 0x009f },
	{ CCI_REG16(0x2e5a), 0x00a7 },
	{ CCI_REG16(0x2e5c), 0x00ac },
	{ CCI_REG16(0x2e5e), 0x00ad },
	{ CCI_REG16(0x2e60), 0x00b6 },
	{ CCI_REG16(0x2e62), 0x00be },
	{ CCI_REG16(0x2e64), 0x00be },
	{ CCI_REG16(0x2e66), 0x00c7 },
	{ CCI_REG16(0x2e68), 0x00d1 },
	{ CCI_REG16(0x2e6a), 0x00cf },
	{ CCI_REG16(0x2e6c), 0x00d9 },
	{ CCI_REG16(0x2e6e), 0x00e5 },
	{ CCI_REG16(0x2e70), 0x00ea },
	{ CCI_REG16(0x2e72), 0x00f4 },
	{ CCI_REG16(0x2e74), 0x00fa },
	{ CCI_REG16(0x0204), 0x02c0 },
	{ CCI_REG16(0x0206), 0x02d0 },
	{ CCI_REG16(0x020a), 0x0d01 },
	{ CCI_REG16(0x020e), 0x0d05 },
	{ CCI_REG16(0x0224), 0x002c },
	{ CCI_REG16(0x022a), 0x0015 },
	{ CCI_REG16(0x022c), 0x0e2d },
	{ CCI_REG16(0x022e), 0x0c61 },
	{ CCI_REG16(0x0234), 0x3311 },
	{ CCI_REG16(0x0236), 0x3311 },
	{ CCI_REG16(0x0238), 0x3311 },
	{ CCI_REG16(0x023a), 0x2222 },
	{ CCI_REG16(0x0248), 0x0100 },
	{ CCI_REG16(0x0250), 0x0000 },
	{ CCI_REG16(0x0252), 0x0006 },
	{ CCI_REG16(0x0254), 0x0000 },
	{ CCI_REG16(0x0256), 0x0000 },
	{ CCI_REG16(0x0258), 0x0000 },
	{ CCI_REG16(0x025a), 0x0000 },
	{ CCI_REG16(0x025c), 0x0000 },
	{ CCI_REG16(0x025e), 0x0202 },
	{ CCI_REG16(0x0380), 0x0052 },
	{ CCI_REG16(0x0662), 0x1c1c },
	{ CCI_REG16(0x0664), 0x1616 },
	{ CCI_REG16(0x06bc), 0x8c80 },
	{ CCI_REG16(0x06be), 0x8d00 },
	{ CCI_REG16(0x06c0), 0x8a80 },
	{ CCI_REG16(0x06c2), 0x8a80 },
	{ CCI_REG16(0x0f00), 0x0400 },
	{ CCI_REG16(0x0f04), 0x0004 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b04), 0x00fc },
	{ CCI_REG16(0x0b12), 0x0838 },
	{ CCI_REG16(0x0b14), 0x0618 },
	{ CCI_REG16(0x0a10), 0xa070 },
	{ CCI_REG16(0x0c14), 0x0008 },
	{ CCI_REG16(0x0c18), 0x1070 },
	{ CCI_REG16(0x0c1a), 0x0618 },
	{ CCI_REG16(0x0730), 0x0101 },
	{ CCI_REG16(0x0732), 0x0300 },
	{ CCI_REG16(0x0734), 0x0300 },
	{ CCI_REG16(0x0736), 0x0048 },
	{ CCI_REG16(0x0738), 0x0002 },
	{ CCI_REG16(0x073c), 0x0301 },
	{ CCI_REG16(0x0740), 0x0100 },
	{ CCI_REG16(0x0742), 0x0300 },
	{ CCI_REG16(0x0744), 0x0300 },
	{ CCI_REG16(0x0746), 0x009c },
	{ CCI_REG16(0x0748), 0x0002 },
	{ CCI_REG16(0x074a), 0x0700 },
	{ CCI_REG16(0x074c), 0x8100 },
	{ CCI_REG16(0x074e), 0x0000 },
	{ CCI_REG16(0x0750), 0x0000 },
	{ CCI_REG16(0x1200), 0x79c5 },
	{ CCI_REG16(0x1000), 0x0300 },
	{ CCI_REG16(0x1002), 0xc311 },
	{ CCI_REG16(0x1004), 0x2bb0 },
	{ CCI_REG16(0x1010), 0x05ab },
	{ CCI_REG16(0x1012), 0x0045 },
	{ CCI_REG16(0x1014), 0x0020 },
	{ CCI_REG16(0x1016), 0x0020 },
	{ CCI_REG16(0x1018), 0x0020 },
	{ CCI_REG16(0x101a), 0x0020 },
	{ CCI_REG16(0x1020), 0xc105 },
	{ CCI_REG16(0x1022), 0x0517 },
	{ CCI_REG16(0x1024), 0x0406 },
	{ CCI_REG16(0x1026), 0x080a },
	{ CCI_REG16(0x1028), 0x1307 },
	{ CCI_REG16(0x102a), 0x090a },
	{ CCI_REG16(0x102c), 0x0f00 },
	{ CCI_REG16(0x1038), 0x0000 },
	{ CCI_REG16(0x103e), 0x0101 },
	{ CCI_REG16(0x1042), 0x0008 },
	{ CCI_REG16(0x1044), 0x0120 },
	{ CCI_REG16(0x1046), 0x01b0 },
	{ CCI_REG16(0x1048), 0x0090 },
	{ CCI_REG16(0x1066), 0x05c4 },
	{ CCI_REG16(0x1600), 0x0400 },
	{ CCI_REG16(0x1608), 0x0020 },
	{ CCI_REG16(0x160a), 0x1200 },
	{ CCI_REG16(0x160e), 0x0d80 },
	{ CCI_REG16(0x1a00), 0x0240 },
	{ CCI_REG16(0x1a02), 0x2244 },
	{ CCI_REG16(0x1a04), 0x2204 },
};

static const struct hi1339_mode hi1339_modes[] = {
	{
		.width = 4208,
		.height = 3120,
		.hts = 5762,
		.vts = 3332,
		.exposure = 3328,
		.link_freq_index = HI1339_LINK_FREQ_720MHZ_INDEX,
		.reg_list = {
			.regs = hi1339_4208x3120_regs,
			.num_regs = ARRAY_SIZE(hi1339_4208x3120_regs),
		},
	},
	{
		.width = 2104,
		.height = 1560,
		.hts = 2496,
		.vts = 3333,
		.exposure = 3329,
		.link_freq_index = HI1339_LINK_FREQ_312MHZ_INDEX,
		.reg_list = {
			.regs = hi1339_2104x1560_regs,
			.num_regs = ARRAY_SIZE(hi1339_2104x1560_regs),
		},
	},
};

static u64 hi1339_pixel_rate(const struct hi1339_mode *mode)
{
	/* CSI-2 DDR, RAW10 */
	return div_u64(hi1339_link_freq_menu[mode->link_freq_index] * 2 *
		       HI1339_DATA_LANES, 10);
}

static int hi1339_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hi1339 *hi1339 = container_of(ctrl->handler, struct hi1339,
					     ctrl_handler);
	const struct hi1339_mode *mode = hi1339->mode;
	s64 exposure_max;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - HI1339_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(hi1339->exposure,
					 hi1339->exposure->minimum,
					 exposure_max,
					 hi1339->exposure->step,
					 min(hi1339->exposure->default_value,
					     exposure_max));
	}

	if (!pm_runtime_get_if_active(hi1339->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(hi1339->regmap, HI1339_REG_AGAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(hi1339->regmap, HI1339_REG_EXPOSURE_HI,
			  ctrl->val >> 16, &ret);
		cci_write(hi1339->regmap, HI1339_REG_EXPOSURE,
			  ctrl->val & 0xffff, &ret);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(hi1339->regmap, HI1339_REG_FLL,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_PIXEL_RATE:
	case V4L2_CID_HBLANK:
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(hi1339->dev);

	return ret;
}

static const struct v4l2_ctrl_ops hi1339_ctrl_ops = {
	.s_ctrl = hi1339_set_ctrl,
};

static int hi1339_init_controls(struct hi1339 *hi1339)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &hi1339->ctrl_handler;
	const struct hi1339_mode *mode = hi1339->mode;
	s64 hblank, vblank;
	u64 pixel_rate;
	int ret;

	ret = v4l2_fwnode_device_parse(hi1339->dev, &props);
	if (ret)
		return ret;

	ret = v4l2_ctrl_handler_init(hdl, 9);
	if (ret)
		return ret;

	hi1339->link_freq = v4l2_ctrl_new_int_menu(hdl, &hi1339_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(hi1339_link_freq_menu) - 1,
						   mode->link_freq_index,
						   hi1339_link_freq_menu);
	if (hi1339->link_freq)
		hi1339->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	pixel_rate = hi1339_pixel_rate(&hi1339_modes[0]);
	hi1339->pixel_rate = v4l2_ctrl_new_std(hdl, &hi1339_ctrl_ops,
					       V4L2_CID_PIXEL_RATE, 1,
					       pixel_rate, 1,
					       hi1339_pixel_rate(mode));

	hblank = mode->hts - mode->width;
	hi1339->hblank = v4l2_ctrl_new_std(hdl, &hi1339_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (hi1339->hblank)
		hi1339->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	hi1339->vblank = v4l2_ctrl_new_std(hdl, &hi1339_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   HI1339_FLL_MAX - mode->height, 1,
					   vblank);

	hi1339->exposure = v4l2_ctrl_new_std(hdl, &hi1339_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     HI1339_EXPOSURE_MIN,
					     mode->vts - HI1339_EXPOSURE_MARGIN,
					     HI1339_EXPOSURE_STEP,
					     mode->exposure);

	v4l2_ctrl_new_std(hdl, &hi1339_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  HI1339_AGAIN_MIN, HI1339_AGAIN_MAX,
			  HI1339_AGAIN_STEP, HI1339_AGAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		dev_err(hi1339->dev, "failed to add controls: %d\n", ret);
		goto error;
	}

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &hi1339_ctrl_ops, &props);
	if (ret)
		goto error;

	hi1339->sd.ctrl_handler = hdl;

	return 0;

error:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int hi1339_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct hi1339 *hi1339 = to_hi1339(sd);
	const struct hi1339_reg_list *reg_list = &hi1339->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(hi1339->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(hi1339->regmap, hi1339_init_regs,
				  ARRAY_SIZE(hi1339_init_regs), NULL);
	if (ret)
		goto error;

	ret = cci_multi_reg_write(hi1339->regmap, reg_list->regs,
				  reg_list->num_regs, NULL);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(hi1339->sd.ctrl_handler);
	if (ret)
		goto error;

	ret = cci_write(hi1339->regmap, HI1339_REG_MODE_SELECT,
			HI1339_MODE_STREAMING, NULL);
	if (ret)
		goto error;

	usleep_range(10 * USEC_PER_MSEC, 11 * USEC_PER_MSEC);

	return 0;

error:
	dev_err(hi1339->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(hi1339->dev);

	return ret;
}

static int hi1339_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct hi1339 *hi1339 = to_hi1339(sd);
	int ret;

	ret = cci_write(hi1339->regmap, HI1339_REG_MODE_SELECT,
			HI1339_MODE_STANDBY, NULL);
	if (ret)
		dev_err(hi1339->dev, "failed to stop streaming: %d\n", ret);

	usleep_range(10 * USEC_PER_MSEC, 11 * USEC_PER_MSEC);

	pm_runtime_mark_last_busy(hi1339->dev);
	pm_runtime_put_autosuspend(hi1339->dev);

	return ret;
}

static void hi1339_update_pad_format(const struct hi1339_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = HI1339_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int hi1339_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *client_info,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct hi1339 *hi1339 = to_hi1339(sd);
	const struct hi1339_mode *mode;
	s64 hblank, vblank;

	mode = v4l2_find_nearest_size(hi1339_modes, ARRAY_SIZE(hi1339_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	hi1339_update_pad_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	hi1339->mode = mode;

	__v4l2_ctrl_s_ctrl(hi1339->link_freq, mode->link_freq_index);
	__v4l2_ctrl_s_ctrl_int64(hi1339->pixel_rate, hi1339_pixel_rate(mode));

	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(hi1339->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(hi1339->vblank, vblank,
				 HI1339_FLL_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(hi1339->vblank, vblank);

	__v4l2_ctrl_modify_range(hi1339->exposure, HI1339_EXPOSURE_MIN,
				 mode->vts - HI1339_EXPOSURE_MARGIN,
				 HI1339_EXPOSURE_STEP, mode->exposure);
	__v4l2_ctrl_s_ctrl(hi1339->exposure, mode->exposure);

	return hi1339->sd.ctrl_handler->error;
}

static int hi1339_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = HI1339_MBUS_CODE;

	return 0;
}

static int hi1339_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(hi1339_modes) ||
	    fse->code != HI1339_MBUS_CODE)
		return -EINVAL;

	fse->min_width = hi1339_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = hi1339_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int hi1339_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *client_info,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = hi1339_modes[0].width;
		sel->r.height = hi1339_modes[0].height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int hi1339_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = hi1339_modes[0].width,
			.height = hi1339_modes[0].height,
		},
	};

	return hi1339_set_pad_format(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops hi1339_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops hi1339_pad_ops = {
	.set_fmt = hi1339_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = hi1339_get_selection,
	.enum_mbus_code = hi1339_enum_mbus_code,
	.enum_frame_size = hi1339_enum_frame_size,
	.enable_streams = hi1339_enable_streams,
	.disable_streams = hi1339_disable_streams,
};

static const struct v4l2_subdev_ops hi1339_subdev_ops = {
	.video = &hi1339_video_ops,
	.pad = &hi1339_pad_ops,
};

static const struct v4l2_subdev_internal_ops hi1339_internal_ops = {
	.init_state = hi1339_init_state,
};

static int hi1339_identify_sensor(struct hi1339 *hi1339)
{
	u64 val;
	int ret;

	ret = cci_read(hi1339->regmap, HI1339_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(hi1339->dev, ret, "failed to read chip id\n");

	if (val != HI1339_CHIP_ID)
		return dev_err_probe(hi1339->dev, -ENODEV,
				     "chip id mismatch: expected 0x%04x, got 0x%04llx\n",
				     HI1339_CHIP_ID, val);

	return 0;
}

static int hi1339_check_hwcfg(struct hi1339 *hi1339)
{
	struct fwnode_handle *fwnode = dev_fwnode(hi1339->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(hi1339->dev, -EINVAL, "missing endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != HI1339_DATA_LANES) {
		ret = dev_err_probe(hi1339->dev, -EINVAL,
				    "only 4 data lanes are supported\n");
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(hi1339->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       hi1339_link_freq_menu,
				       ARRAY_SIZE(hi1339_link_freq_menu),
				       &freq_bitmap);
	if (!ret && freq_bitmap != GENMASK(ARRAY_SIZE(hi1339_link_freq_menu) - 1, 0))
		ret = dev_err_probe(hi1339->dev, -EINVAL,
				    "link-frequencies must list 720 and 312 MHz\n");

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int hi1339_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi1339 *hi1339 = to_hi1339(sd);
	int ret;

	ret = regulator_bulk_enable(HI1339_NUM_SUPPLIES, hi1339->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(hi1339->mclk);
	if (ret)
		goto disable_regulators;

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(hi1339->reset_gpio, 0);
	/* Reset release to first I2C access */
	usleep_range(10000, 12000);

	return 0;

disable_regulators:
	regulator_bulk_disable(HI1339_NUM_SUPPLIES, hi1339->supplies);

	return ret;
}

static int hi1339_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi1339 *hi1339 = to_hi1339(sd);

	gpiod_set_value_cansleep(hi1339->reset_gpio, 1);
	clk_disable_unprepare(hi1339->mclk);
	regulator_bulk_disable(HI1339_NUM_SUPPLIES, hi1339->supplies);

	return 0;
}

static int hi1339_probe(struct i2c_client *client)
{
	struct hi1339 *hi1339;
	unsigned int i;
	int ret;

	hi1339 = devm_kzalloc(&client->dev, sizeof(*hi1339), GFP_KERNEL);
	if (!hi1339)
		return -ENOMEM;

	hi1339->dev = &client->dev;
	v4l2_i2c_subdev_init(&hi1339->sd, client, &hi1339_subdev_ops);
	hi1339->sd.internal_ops = &hi1339_internal_ops;

	hi1339->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(hi1339->regmap))
		return dev_err_probe(hi1339->dev, PTR_ERR(hi1339->regmap),
				     "failed to initialize CCI regmap\n");

	ret = hi1339_check_hwcfg(hi1339);
	if (ret)
		return ret;

	hi1339->mclk = devm_clk_get(hi1339->dev, NULL);
	if (IS_ERR(hi1339->mclk))
		return dev_err_probe(hi1339->dev, PTR_ERR(hi1339->mclk),
				     "failed to get mclk\n");
	if (clk_get_rate(hi1339->mclk) != HI1339_MCLK_FREQ)
		dev_warn(hi1339->dev, "mclk is %lu Hz, tables expect %lu Hz\n",
			 clk_get_rate(hi1339->mclk), HI1339_MCLK_FREQ);

	hi1339->reset_gpio = devm_gpiod_get_optional(hi1339->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(hi1339->reset_gpio))
		return dev_err_probe(hi1339->dev, PTR_ERR(hi1339->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < HI1339_NUM_SUPPLIES; i++)
		hi1339->supplies[i].supply = hi1339_supply_names[i];

	ret = devm_regulator_bulk_get(hi1339->dev, HI1339_NUM_SUPPLIES,
				      hi1339->supplies);
	if (ret)
		return dev_err_probe(hi1339->dev, ret, "failed to get regulators\n");

	ret = hi1339_power_on(hi1339->dev);
	if (ret)
		return ret;

	ret = hi1339_identify_sensor(hi1339);
	if (ret)
		goto err_power_off;

	hi1339->mode = &hi1339_modes[0];

	ret = hi1339_init_controls(hi1339);
	if (ret)
		goto err_power_off;

	hi1339->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	hi1339->pad.flags = MEDIA_PAD_FL_SOURCE;
	hi1339->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&hi1339->sd.entity, 1, &hi1339->pad);
	if (ret)
		goto err_ctrls;

	hi1339->sd.state_lock = hi1339->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&hi1339->sd);
	if (ret < 0)
		goto err_entity;

	pm_runtime_set_active(hi1339->dev);
	pm_runtime_enable(hi1339->dev);

	ret = v4l2_async_register_subdev_sensor(&hi1339->sd);
	if (ret < 0)
		goto err_rpm;

	pm_runtime_set_autosuspend_delay(hi1339->dev, 1000);
	pm_runtime_use_autosuspend(hi1339->dev);
	pm_runtime_idle(hi1339->dev);

	return 0;

err_rpm:
	pm_runtime_disable(hi1339->dev);
	pm_runtime_set_suspended(hi1339->dev);
	v4l2_subdev_cleanup(&hi1339->sd);
err_entity:
	media_entity_cleanup(&hi1339->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&hi1339->ctrl_handler);
err_power_off:
	hi1339_power_off(hi1339->dev);
	return ret;
}

static void hi1339_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi1339 *hi1339 = to_hi1339(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(hi1339->dev);

	if (!pm_runtime_status_suspended(hi1339->dev))
		hi1339_power_off(hi1339->dev);
	pm_runtime_set_suspended(hi1339->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(hi1339_pm_ops, hi1339_power_off,
				 hi1339_power_on, NULL);

static const struct of_device_id hi1339_of_match[] = {
	{ .compatible = "hynix,hi1339" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, hi1339_of_match);

static struct i2c_driver hi1339_i2c_driver = {
	.driver = {
		.name = "hi1339",
		.pm = pm_ptr(&hi1339_pm_ops),
		.of_match_table = hi1339_of_match,
	},
	.probe = hi1339_probe,
	.remove = hi1339_remove,
};
module_i2c_driver(hi1339_i2c_driver);

MODULE_DESCRIPTION("SK Hynix Hi-1339 image sensor driver");
MODULE_LICENSE("GPL");
