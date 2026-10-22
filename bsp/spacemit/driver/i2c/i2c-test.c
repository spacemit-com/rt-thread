// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (c) 2022-2025, SpacemiT
 *
 * SpacemiT K3 I2C shell test commands for the AP-domain (cpu0-3)
 * controllers.  The commands talk to a 7-bit slave through
 * rt_i2c_transfer() and therefore exercise the whole driver stack:
 * pinctrl state, clock/reset enable and the interrupt transfer path.
 *
 * Usage (RT-Thread MSH):
 *   i2c_list                             # List available I2C bus devices
 *   i2c_test [bus] [addr]                # Full range read/write verify
 *   i2c_read <bus> <addr> <len>          # Read len bytes starting at 0x00
 *   i2c_aging [bus] [addr] [options]     # Aging / burn-in test
 *   i2c_width [bus] [addr] [options]     # 8/16/32/64-bit access cycles
 *   i2c_dbg <bus> [poll]                 # Dump controller registers
 *   i2c_stop                             # Abort the running test thread
 *
 * Examples:
 *   i2c_list
 *   i2c_test i2c4 0x50                   # EEPROM on the com260 board
 *   i2c_read i2c4 0x50 64                # Dump 64 bytes from reg 0x00
 *   i2c_aging i2c4 0x50 -n 1000 -l 256
 *   i2c_aging i2c4 0x50 -w 2 -p 32 -l 32768  # 24C256
 *   i2c_aging i2c4 0x50 -R -n 1000           # read-only burn-in
 *   i2c_width i2c4 0x50 -n 100               # 8/16/32/64-bit cycles
 *
 * The test commands do not run in the calling thread.  Each one parses its
 * arguments, copies them and wakes the worker kernel thread "i2ct", then
 * returns to the prompt immediately, so a multi-hour aging run does not
 * keep the command line busy.  i2c_stop asks the worker to stop at the next
 * safe point.  The worker has its own 8 KB stack, which leaves room for the
 * FPU/vector register frame that a RISC-V interrupt pushes on the
 * interrupted thread's stack.
 *
 * WARNING: i2c_test() writes every byte of the 0x00-0xFF range and then
 * restores the original content.  Point it only at a scratch device (or
 * at the board EEPROM when you accept the risk of a failed restore).
 * Without -R, i2c_aging also writes the target device.
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <ioremap.h>
#include <drivers/dev_pin.h>
#include <drivers/dev_i2c.h>
#include <drivers/clk.h>
#include <string.h>
#include <stdlib.h>

#include "i2c-k3.h"

#ifndef I2C_K3_DEFAULT_ADDR
#define I2C_K3_DEFAULT_ADDR	0x50
#endif

#ifndef I2C_K3_DEFAULT_BUS
#define I2C_K3_DEFAULT_BUS	"i2c4"
#endif

/* K3 MFPR (pin controller) window, for the pad dump below */
#define I2C_K3_MFPR_BASE	0xd401e000UL
#define I2C_K3_MFPR_SIZE	0x400UL
#define I2C_K3_PAD_OFFSET_GAP	130u

/* background worker thread (see i2c_test_launch() at the end of file) */
#define I2C_TEST_THREAD_NAME		"i2ct"
#define I2C_TEST_THREAD_STACK_SIZE	8192
#define I2C_TEST_THREAD_TICK		10

/* keep the worker one step below the shell so the console stays usable */
#ifdef FINSH_THREAD_PRIORITY
#define I2C_TEST_THREAD_PRIORITY	(FINSH_THREAD_PRIORITY + 1)
#else
#define I2C_TEST_THREAD_PRIORITY	21
#endif

/* aging (burn-in) test limits */
#define I2C_AGING_MAX_LEN		(64u * 1024u)
#define I2C_AGING_MAX_WORD_ADDR		65536u
#define I2C_AGING_MAX_PAGE		256u
#define I2C_AGING_MAX_CHUNK		256u
#define I2C_AGING_MAX_DELAY_MS		10000u
#define I2C_AGING_MAX_SECONDS		(24u * 3600u)
#define I2C_AGING_NEG_PROBE_INTERVAL	128u
#define I2C_AGING_MAX_MISMATCH_PRINT	8u

/* access-width test */
#define I2C_WIDTH_MAX_BYTES	8u
#define I2C_WIDTH_NR		4u
#define I2C_WIDTH_MAX_ITER	100000u
/* payload programmed behind the SMBus length byte by the block-read check */
#define I2C_WIDTH_SMBUS_LEN	4u

struct i2c_k3_ctx {
	const char *bus_name;
	rt_uint16_t addr7;
};

/* access sizes exercised by one round, in bytes */
static const rt_uint32_t I2C_WIDTH_BYTES[I2C_WIDTH_NR] = { 1, 2, 4, 8 };

/* set by i2c_stop, polled by the test loops */
static volatile rt_bool_t i2c_test_stop_req;

static rt_bool_t i2c_test_stopped(void)
{
	return i2c_test_stop_req;
}

static struct rt_i2c_bus_device *i2c_k3_get_bus(const char *bus_name)
{
	struct rt_i2c_bus_device *bus = rt_i2c_bus_device_find(bus_name);

	if (bus == RT_NULL)
		rt_kprintf("I2C bus '%s' not found (use 'i2c_list' to check)\n",
			   bus_name);

	return bus;
}

static rt_err_t i2c_k3_read_byte(struct rt_i2c_bus_device *bus,
				 rt_uint16_t addr7, rt_uint8_t reg,
				 rt_uint8_t *val)
{
	rt_uint8_t reg_buf = reg;
	struct rt_i2c_msg msgs[2];

	msgs[0].addr = addr7;
	msgs[0].flags = RT_I2C_WR;
	msgs[0].buf = &reg_buf;
	msgs[0].len = 1;

	msgs[1].addr = addr7;
	msgs[1].flags = RT_I2C_RD;
	msgs[1].buf = val;
	msgs[1].len = 1;

	return (rt_i2c_transfer(bus, msgs, 2) == 2) ? RT_EOK : -RT_ERROR;
}

static rt_err_t i2c_k3_write_byte(struct rt_i2c_bus_device *bus,
				  rt_uint16_t addr7, rt_uint8_t reg,
				  rt_uint8_t val)
{
	rt_uint8_t buf[2] = { reg, val };
	struct rt_i2c_msg msg;

	msg.addr = addr7;
	msg.flags = RT_I2C_WR;
	msg.buf = buf;
	msg.len = 2;

	return (rt_i2c_transfer(bus, &msg, 1) == 1) ? RT_EOK : -RT_ERROR;
}

static rt_err_t test_full_range(struct i2c_k3_ctx *ctx)
{
	static rt_uint8_t original[256];
	static rt_uint8_t verify[256];
	struct rt_i2c_bus_device *bus;
	rt_err_t err = RT_EOK;
	rt_err_t restore_err = RT_EOK;
	int i, mism = 0;

	bus = i2c_k3_get_bus(ctx->bus_name);
	if (bus == RT_NULL)
		return -RT_ENOSYS;

	rt_kprintf("\n[TEST] Full Range Read/Write Verify (0x00-0xFF)\n");

	/* Step 1: Read and save original data */
	for (i = 0; i < 256; i++) {
		if (i2c_test_stopped()) {
			rt_kprintf("Stopped before writing anything\n");
			return -RT_EINTR;
		}

		err = i2c_k3_read_byte(bus, ctx->addr7, (rt_uint8_t)i,
				       &original[i]);
		if (err) {
			rt_kprintf("Read original failed at 0x%02X: %d\n",
				   i, err);
			return err;
		}
	}
	rt_kprintf("Step 1: Saved original data (0x00-0xFF)\n");

	/* Step 2: Write pattern data (0x00~0xFF) */
	for (i = 0; i < 256; i++) {
		if (i2c_test_stopped()) {
			err = -RT_EINTR;
			goto restore;
		}

		err = i2c_k3_write_byte(bus, ctx->addr7, (rt_uint8_t)i,
					(rt_uint8_t)i);
		if (err) {
			rt_kprintf("Write pattern failed at 0x%02X: %d\n",
				   i, err);
			goto restore;
		}
		/* EEPROM write cycle time */
		rt_thread_mdelay(50);
	}
	rt_kprintf("Step 2: Written pattern data (0x00-0xFF)\n");

	/* Step 3: Read back and verify */
	for (i = 0; i < 256; i++) {
		if (i2c_test_stopped()) {
			err = -RT_EINTR;
			goto restore;
		}

		err = i2c_k3_read_byte(bus, ctx->addr7, (rt_uint8_t)i,
				       &verify[i]);
		if (err) {
			rt_kprintf("Read verify failed at 0x%02X: %d\n",
				   i, err);
			goto restore;
		}
	}

	for (i = 0; i < 256; i++) {
		if (verify[i] != (rt_uint8_t)i) {
			if (mism < 8)
				rt_kprintf("Mismatch at 0x%02X: "
					   "exp 0x%02X got 0x%02X\n",
					   i, (rt_uint8_t)i, verify[i]);
			mism++;
		}
	}

	if (mism) {
		rt_kprintf("Verification FAILED, mismatches=%d\n", mism);
		err = -RT_ERROR;
		goto restore;
	}

	rt_kprintf("Verification PASSED\n");

restore:
	/* Step 4: Restore original data */
	rt_kprintf("Step 4: Restoring original data...\n");
	for (i = 0; i < 256; i++) {
		rt_err_t r;

		r = i2c_k3_write_byte(bus, ctx->addr7, (rt_uint8_t)i,
				      original[i]);
		if (r && restore_err == RT_EOK)
			restore_err = r;
		rt_thread_mdelay(50);
	}

	if (restore_err)
		rt_kprintf("Restore FAILED (%d)\n", restore_err);
	else
		rt_kprintf("Restore PASSED\n");

	if (err)
		return err;
	if (restore_err)
		return restore_err;

	rt_kprintf("Full range test PASSED\n");
	return RT_EOK;
}

static rt_err_t test_read_range(const char *bus_name, rt_uint16_t addr7,
				rt_size_t len)
{
	struct rt_i2c_bus_device *bus;
	rt_size_t i;

	bus = i2c_k3_get_bus(bus_name);
	if (bus == RT_NULL)
		return -RT_ENOSYS;

	if (len == 0 || len > 256) {
		rt_kprintf("Invalid length: %u (valid range: 1-256)\n",
			   (unsigned int)len);
		return -RT_ERROR;
	}

	rt_kprintf("\n[TEST] Read Range (0x00-0x%02X), len=%u\n",
		   0xFF & (unsigned int)(len - 1), (unsigned int)len);

	for (i = 0; i < len; i++) {
		rt_uint8_t val = 0;
		rt_err_t err;

		if (i2c_test_stopped()) {
			rt_kprintf("\n");
			return -RT_EINTR;
		}

		err = i2c_k3_read_byte(bus, addr7, (rt_uint8_t)i, &val);
		if (err) {
			rt_kprintf("Read failed at 0x%02X: %d\n",
				   (rt_uint8_t)i, err);
			return err;
		}

		if ((i % 16) == 0) {
			if (i != 0)
				rt_kprintf("\n");
			rt_kprintf("0x%02X: ", (rt_uint8_t)i);
		}
		rt_kprintf("%02X ", val);
	}
	rt_kprintf("\n");

	return RT_EOK;
}

static int parse_u32(const char *arg, rt_uint32_t *out)
{
	char *end;
	unsigned long value;

	if (arg == RT_NULL)
		return -1;

	/* tolerate the whitespace and CR a terminal line may leave behind */
	while (*arg == ' ' || *arg == '\t' || *arg == '\r' || *arg == '\n')
		arg++;

	if (*arg == '\0')
		return -1;

	value = strtoul(arg, &end, 0);
	if (end == arg)
		return -1;		/* no digits at all */

	while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n')
		end++;

	if (*end != '\0')
		return -1;

	*out = (rt_uint32_t)value;
	return 0;
}

static int i2c_test_run(int argc, char **argv)
{
	struct i2c_k3_ctx ctx;
	rt_uint32_t value;
	rt_err_t err;

	ctx.bus_name = (argc > 1) ? argv[1] : I2C_K3_DEFAULT_BUS;
	ctx.addr7 = I2C_K3_DEFAULT_ADDR;

	if (argc > 2 && parse_u32(argv[2], &value) == 0)
		ctx.addr7 = value & 0x7f;

	/*
	 * Accept the bus in either position: "i2c_test 0x50" and
	 * "i2c_test i2c4 0x50" are both accepted.
	 */
	if (argc == 2 && parse_u32(argv[1], &value) == 0) {
		ctx.bus_name = I2C_K3_DEFAULT_BUS;
		ctx.addr7 = value & 0x7f;
	}

	rt_kprintf("\n==== I2C Full Range Read/Write Test ====\n");
	rt_kprintf("Bus   : %s\n", ctx.bus_name);
	rt_kprintf("Addr  : 0x%02X (7-bit)\n", ctx.addr7 & 0x7f);

	err = test_full_range(&ctx);

	if (err)
		rt_kprintf("\nFull Range Test: FAILED (%d)\n", err);
	else
		rt_kprintf("\nFull Range Test: PASSED\n");

	return (int)err;
}

static int i2c_read_run(int argc, char **argv)
{
	rt_uint32_t addr, len;

	if (argc < 4) {
		rt_kprintf("Usage: i2c_read <bus> <addr> <len>\n");
		return -RT_EINVAL;
	}

	if (parse_u32(argv[2], &addr) || parse_u32(argv[3], &len)) {
		rt_kprintf("Invalid address or length: '%s' '%s'\n", argv[2],
			   argv[3]);
		return -RT_EINVAL;
	}

	rt_kprintf("\n==== I2C Read Test ====\n");
	rt_kprintf("Bus   : %s\n", argv[1]);
	rt_kprintf("Addr  : 0x%02X (7-bit)\n", addr & 0x7f);
	rt_kprintf("Len   : %u\n", (unsigned int)len);

	return (int)test_read_range(argv[1], addr & 0x7f, len);
}

/*
 * Aging (burn-in) test.
 *
 * Continuous write/read/verify rounds against one 7-bit slave, with
 * transfer error, data mismatch and per-round latency accounting.  Each
 * round uses a different data pattern instead of always transferring the
 * same bytes.
 *
 *   i2c_aging [bus] [addr] [-n count] [-t seconds] [-a start]
 *             [-l len] [-w 1|2] [-p page] [-d ms] [-b chunk]
 *             [-x neg_addr] [-R] [-e] [-q]
 *
 *     -n count   iterations, 0 = unlimited until -t expires (default 100)
 *     -t secs    stop after N seconds, 0 = no time limit (default 0)
 *     -a start   first word address (default 0)
 *     -l len     bytes per round (default 256)
 *     -w bytes   word address width, 1 or 2 (default 1)
 *     -p bytes   EEPROM page size for writes, 1 = byte at a time
 *                (default 8; use 32 for 24C32/64/128/256)
 *     -d ms      delay after each page write (default 5)
 *     -b bytes   read chunk size (default 32)
 *     -x addr    every 128 rounds probe this address, expect a failure
 *     -R         read-only: two consecutive reads are compared
 *     -e         stop at the first transfer error or mismatch
 *     -q         quiet: only errors and the final summary
 */

struct i2c_aging_cfg {
	const char *bus_name;
	rt_uint16_t addr7;

	rt_uint32_t start;
	rt_uint32_t len;
	rt_uint32_t iterations;
	rt_uint32_t seconds;

	rt_uint32_t word_bytes;
	rt_uint32_t page_size;
	rt_uint32_t delay_ms;
	rt_uint32_t chunk;

	rt_uint16_t neg_addr7;
	rt_bool_t neg_en;
	rt_bool_t read_only;
	rt_bool_t stop_on_error;
	rt_bool_t quiet;
};

struct i2c_aging_stats {
	rt_uint32_t iter_pass;
	rt_uint32_t iter_fail;
	rt_uint64_t bytes_written;
	rt_uint64_t bytes_read;
	rt_uint32_t xfer_errors;
	rt_uint32_t mismatches;
	rt_uint32_t neg_expected;
	rt_uint32_t neg_unexpected;

	rt_uint32_t iter_ms_min;
	rt_uint32_t iter_ms_max;
	rt_uint64_t iter_ms_sum;
};

static rt_uint32_t i2c_aging_ticks_to_ms(rt_tick_t ticks)
{
	return (rt_uint32_t)((rt_uint64_t)ticks * 1000u /
			     RT_TICK_PER_SECOND);
}

/*
 * EEPROM write-cycle delay, in real milliseconds.
 *
 * rt_thread_mdelay() rounds the request up to whole OS ticks and the
 * thread wakes on a tick boundary, so at RT_TICK_PER_SECOND=100 a 5 ms
 * request can return almost immediately.  That is shorter than the 5 ms
 * tWR of a 24C02, and the next page write is then answered with a NAK
 * (bus error, status 0x0048c000).  Sleep the whole ticks that fit and
 * spin the tail, so the wait is never shorter than asked for.
 */
static void i2c_aging_delay_ms(rt_uint32_t ms)
{
	rt_tick_t start, ticks;
	rt_uint32_t elapsed_us;

	if (!ms)
		return;

	start = rt_tick_get();
	ticks = rt_tick_from_millisecond((rt_int32_t)ms);

	/* sleep every tick but the last one */
	while ((rt_tick_get() - start) + 1 < ticks)
		rt_thread_mdelay(1);

	/* spin the remainder so the total is exact */
	elapsed_us = (rt_uint32_t)((rt_tick_get() - start) * 1000000u) /
		     RT_TICK_PER_SECOND;

	if (elapsed_us < ms * 1000u)
		rt_hw_us_delay(ms * 1000u - elapsed_us);
}

static void i2c_aging_encode_word(rt_uint8_t *buf, rt_uint32_t word,
				  rt_uint32_t word_bytes)
{
	if (word_bytes == 2) {
		buf[0] = (rt_uint8_t)(word >> 8);
		buf[1] = (rt_uint8_t)word;
	} else {
		buf[0] = (rt_uint8_t)word;
	}
}

static rt_err_t i2c_aging_write(struct rt_i2c_bus_device *bus,
				const struct i2c_aging_cfg *cfg,
				rt_uint8_t *xbuf, rt_uint32_t word,
				const rt_uint8_t *data, rt_uint32_t len)
{
	struct rt_i2c_msg msg;
	rt_ssize_t ret;

	i2c_aging_encode_word(xbuf, word, cfg->word_bytes);
	rt_memcpy(xbuf + cfg->word_bytes, data, len);

	msg.addr = cfg->addr7;
	msg.flags = RT_I2C_WR;
	msg.buf = xbuf;
	msg.len = cfg->word_bytes + len;

	ret = rt_i2c_transfer(bus, &msg, 1);
	if (ret == 1)
		return RT_EOK;

	return ret < 0 ? (rt_err_t)ret : -RT_EIO;
}

static rt_err_t i2c_aging_read(struct rt_i2c_bus_device *bus,
			       const struct i2c_aging_cfg *cfg,
			       rt_uint8_t *buf, rt_uint32_t word,
			       rt_uint32_t len)
{
	rt_uint8_t word_buf[2];
	struct rt_i2c_msg msgs[2];
	rt_ssize_t ret;

	i2c_aging_encode_word(word_buf, word, cfg->word_bytes);

	msgs[0].addr = cfg->addr7;
	msgs[0].flags = RT_I2C_WR;
	msgs[0].buf = word_buf;
	msgs[0].len = cfg->word_bytes;

	msgs[1].addr = cfg->addr7;
	msgs[1].flags = RT_I2C_RD;
	msgs[1].buf = buf;
	msgs[1].len = len;

	ret = rt_i2c_transfer(bus, msgs, 2);
	if (ret == 2)
		return RT_EOK;

	return ret < 0 ? (rt_err_t)ret : -RT_EIO;
}

/*
 * Pattern set: solid, inverted, zero, walking one, walking zero,
 * address/iteration mix and a deterministic LCG stream.
 */
static void i2c_aging_fill_pattern(rt_uint8_t *buf, rt_uint32_t len,
				   rt_uint32_t iter)
{
	rt_uint32_t rnd = iter * 2654435761u + 0x1234u;
	rt_uint32_t i;

	switch (iter % 7u) {
	case 0:
		rt_memset(buf, 0x55, len);
		break;
	case 1:
		rt_memset(buf, 0xaa, len);
		break;
	case 2:
		rt_memset(buf, 0x00, len);
		break;
	case 3:
		for (i = 0; i < len; i++)
			buf[i] = (rt_uint8_t)(1u << (i & 7u));
		break;
	case 4:
		for (i = 0; i < len; i++)
			buf[i] = (rt_uint8_t)~(1u << (i & 7u));
		break;
	case 5:
		for (i = 0; i < len; i++)
			buf[i] = (rt_uint8_t)((i * 31u + iter * 17u + 0x5au) ^
					      (i >> 8));
		break;
	default:
		for (i = 0; i < len; i++) {
			rnd = rnd * 1103515245u + 12345u;
			buf[i] = (rt_uint8_t)(rnd >> 16);
		}
		break;
	}
}

/*
 * One aging round.  Returns RT_EOK when the whole round passed.  The
 * mismatch counter is per-round so a single failure does not poison the
 * following rounds.
 */
static rt_err_t i2c_aging_round(struct rt_i2c_bus_device *bus,
				const struct i2c_aging_cfg *cfg,
				struct i2c_aging_stats *st,
				rt_uint8_t *wr_buf, rt_uint8_t *rd_buf,
				rt_uint8_t *xbuf, rt_uint32_t iter)
{
	rt_uint32_t round_mismatch = 0;
	rt_uint32_t off, word, chunk, i;
	rt_err_t err;

	if (i2c_test_stopped())
		return -RT_EINTR;

	if (cfg->read_only) {
		/* Read-only mode: take a snapshot as the reference. */
		for (off = 0; off < cfg->len;) {
			chunk = cfg->len - off;
			if (chunk > cfg->chunk)
				chunk = cfg->chunk;

			err = i2c_aging_read(bus, cfg, wr_buf + off,
					     cfg->start + off, chunk);
			if (err) {
				st->xfer_errors++;
				if (!cfg->quiet)
					rt_kprintf("  iter %u: read failed at "
						   "0x%04X (%u B): %d\n",
						   iter, cfg->start + off,
						   chunk, err);
				return err;
			}

			st->bytes_read += chunk;
			off += chunk;
		}
	} else {
		i2c_aging_fill_pattern(wr_buf, cfg->len, iter);

		/* Program the range, page by page. */
		for (off = 0; off < cfg->len;) {
			word = cfg->start + off;

			if (i2c_test_stopped())
				return -RT_EINTR;

			if (cfg->page_size > 1)
				chunk = cfg->page_size -
					(word % cfg->page_size);
			else
				chunk = 1;

			if (chunk > cfg->len - off)
				chunk = cfg->len - off;

			err = i2c_aging_write(bus, cfg, xbuf, word,
					      wr_buf + off, chunk);
			if (err) {
				st->xfer_errors++;
				if (!cfg->quiet)
					rt_kprintf("  iter %u: write failed at "
						   "0x%04X (%u B): %d\n",
						   iter, word, chunk, err);
				return err;
			}

			st->bytes_written += chunk;

			/*
			 * Full-length write-cycle wait.
			 * rt_thread_mdelay() alone can return before tWR
			 * expires at 100 Hz ticks, which the EEPROM answers
			 * with a NAK.
			 */
			i2c_aging_delay_ms(cfg->delay_ms);

			off += chunk;
		}
	}

	/* Read everything back and compare. */
	for (off = 0; off < cfg->len;) {
		chunk = cfg->len - off;

		if (i2c_test_stopped())
			return -RT_EINTR;
		if (chunk > cfg->chunk)
			chunk = cfg->chunk;

		err = i2c_aging_read(bus, cfg, rd_buf + off,
				     cfg->start + off, chunk);
		if (err) {
			st->xfer_errors++;
			if (!cfg->quiet)
				rt_kprintf("  iter %u: read failed at "
					   "0x%04X (%u B): %d\n",
					   iter, cfg->start + off, chunk,
					   err);
			return err;
		}

		st->bytes_read += chunk;

		for (i = 0; i < chunk; i++) {
			if (rd_buf[off + i] == wr_buf[off + i])
				continue;

			round_mismatch++;
			if (!cfg->quiet &&
			    st->mismatches + round_mismatch <=
				    I2C_AGING_MAX_MISMATCH_PRINT)
				rt_kprintf("  iter %u: mismatch at 0x%04X: "
					   "exp %02X got %02X\n",
					   iter, cfg->start + off + i,
					   wr_buf[off + i], rd_buf[off + i]);
		}

		off += chunk;
	}

	st->mismatches += round_mismatch;

	return round_mismatch ? -RT_ERROR : RT_EOK;
}

static int i2c_aging_parse_u32(const char *arg, rt_uint32_t *out)
{
	rt_uint32_t value = 0;
	rt_uint32_t base = 10;
	rt_uint32_t digit;

	if (arg == RT_NULL || *arg == '\0')
		return -1;

	if (*arg == '0' && (arg[1] == 'x' || arg[1] == 'X')) {
		base = 16;
		arg += 2;
	}

	if (*arg == '\0')
		return -1;

	for (; *arg; arg++) {
		if (*arg >= '0' && *arg <= '9')
			digit = *arg - '0';
		else if (*arg >= 'a' && *arg <= 'f')
			digit = *arg - 'a' + 10;
		else if (*arg >= 'A' && *arg <= 'F')
			digit = *arg - 'A' + 10;
		else
			return -1;

		if (digit >= base || value > (RT_UINT32_MAX - digit) / base)
			return -1;

		value = value * base + digit;
	}

	*out = value;
	return 0;
}

static void i2c_aging_usage(void)
{
	rt_kprintf("usage: i2c_aging [bus] [addr] [options]\n");
	rt_kprintf("  -n count   iterations, 0 = until -t, default 100\n");
	rt_kprintf("  -t secs    time limit in seconds, default 0 (none)\n");
	rt_kprintf("  -a start   first word address, default 0\n");
	rt_kprintf("  -l len     bytes per round, default 256\n");
	rt_kprintf("  -w 1|2     word address width, default 1\n");
	rt_kprintf("  -p page    write page size, default 8 (1 = byte)\n");
	rt_kprintf("  -d ms      delay after each page write, default 5\n");
	rt_kprintf("  -b bytes   read chunk size, default 32 (max %u)\n",
		   I2C_AGING_MAX_CHUNK);
	rt_kprintf("  -x addr    every %u rounds probe this address, "
		   "expect failure\n", I2C_AGING_NEG_PROBE_INTERVAL);
	rt_kprintf("  -R         read-only, compare two consecutive reads\n");
	rt_kprintf("  -e         stop on first error/mismatch\n");
	rt_kprintf("  -q         quiet, only errors and summary\n");
	rt_kprintf("defaults: bus %s addr 0x%02X\n", I2C_K3_DEFAULT_BUS,
		   I2C_K3_DEFAULT_ADDR);
	rt_kprintf("example: i2c_aging i2c4 0x50 -n 1000 -l 256\n");
}

static int i2c_aging_run(int argc, char **argv)
{
	struct i2c_aging_cfg cfg;
	struct i2c_aging_stats st;
	struct rt_i2c_bus_device *bus;
	rt_uint8_t *wr_buf = RT_NULL;
	rt_uint8_t *rd_buf = RT_NULL;
	rt_uint8_t *xbuf = RT_NULL;
	rt_uint32_t value, end, iter, step;
	rt_uint32_t elapsed_ms;
	rt_tick_t start_tick, deadline_ticks = 0;
	rt_bool_t stop = RT_FALSE;
	int argi = 1;
	int ret = -RT_ERROR;

	rt_memset(&cfg, 0, sizeof(cfg));
	rt_memset(&st, 0, sizeof(st));

	cfg.bus_name = I2C_K3_DEFAULT_BUS;
	cfg.addr7 = I2C_K3_DEFAULT_ADDR;
	cfg.len = 256;
	cfg.iterations = 100;
	cfg.word_bytes = 1;
	cfg.page_size = 8;
	cfg.delay_ms = 20;
	cfg.chunk = 32;

	if (argc < 1)
		goto usage;

	/* Optional leading "bus [addr]". */
	if (argi < argc && argv[argi][0] != '-') {
		cfg.bus_name = argv[argi++];

		if (argi < argc && argv[argi][0] != '-') {
			if (i2c_aging_parse_u32(argv[argi], &value) ||
			    value > 0x7f)
				goto usage;
			cfg.addr7 = (rt_uint16_t)value;
			argi++;
		}
	}

	while (argi < argc) {
		const char *opt = argv[argi++];

		if (!rt_strcmp(opt, "-h"))
			goto usage;

		if (!rt_strcmp(opt, "-R")) {
			cfg.read_only = RT_TRUE;
			continue;
		}
		if (!rt_strcmp(opt, "-e")) {
			cfg.stop_on_error = RT_TRUE;
			continue;
		}
		if (!rt_strcmp(opt, "-q")) {
			cfg.quiet = RT_TRUE;
			continue;
		}

		if (argi >= argc)
			goto usage;

		if (i2c_aging_parse_u32(argv[argi], &value))
			goto usage;
		argi++;

		if (!rt_strcmp(opt, "-n"))
			cfg.iterations = value;
		else if (!rt_strcmp(opt, "-t"))
			cfg.seconds = value;
		else if (!rt_strcmp(opt, "-a"))
			cfg.start = value;
		else if (!rt_strcmp(opt, "-l"))
			cfg.len = value;
		else if (!rt_strcmp(opt, "-w"))
			cfg.word_bytes = value;
		else if (!rt_strcmp(opt, "-p"))
			cfg.page_size = value;
		else if (!rt_strcmp(opt, "-d"))
			cfg.delay_ms = value;
		else if (!rt_strcmp(opt, "-b"))
			cfg.chunk = value;
		else if (!rt_strcmp(opt, "-x")) {
			if (value > 0x7f)
				goto usage;
			cfg.neg_addr7 = (rt_uint16_t)value;
			cfg.neg_en = RT_TRUE;
		} else
			goto usage;
	}

	if (cfg.addr7 > 0x7f)
		goto usage;

	if (cfg.word_bytes != 1 && cfg.word_bytes != 2) {
		rt_kprintf("invalid word width %u (use 1 or 2)\n",
			   cfg.word_bytes);
		return -RT_EINVAL;
	}

	if (!cfg.len || cfg.len > I2C_AGING_MAX_LEN) {
		rt_kprintf("invalid length %u (1..%u)\n", cfg.len,
			   I2C_AGING_MAX_LEN);
		return -RT_EINVAL;
	}

	end = cfg.start + cfg.len;
	if (end < cfg.start || (cfg.word_bytes == 1 && end > 256u) ||
	    (cfg.word_bytes == 2 && end > I2C_AGING_MAX_WORD_ADDR)) {
		rt_kprintf("range 0x%04X..0x%04X does not fit a %u-byte "
			   "word address\n", cfg.start, end - 1,
			   cfg.word_bytes);
		return -RT_EINVAL;
	}

	if (cfg.page_size < 1 || cfg.page_size > I2C_AGING_MAX_PAGE) {
		rt_kprintf("invalid page size %u (1..%u)\n", cfg.page_size,
			   I2C_AGING_MAX_PAGE);
		return -RT_EINVAL;
	}

	if (cfg.chunk < 1 || cfg.chunk > I2C_AGING_MAX_CHUNK) {
		rt_kprintf("invalid chunk %u (1..%u)\n", cfg.chunk,
			   I2C_AGING_MAX_CHUNK);
		return -RT_EINVAL;
	}

	if (cfg.delay_ms > I2C_AGING_MAX_DELAY_MS) {
		rt_kprintf("invalid delay %u ms (max %u)\n", cfg.delay_ms,
			   I2C_AGING_MAX_DELAY_MS);
		return -RT_EINVAL;
	}

	if (cfg.seconds > I2C_AGING_MAX_SECONDS) {
		rt_kprintf("invalid time limit %u s (max %u)\n", cfg.seconds,
			   I2C_AGING_MAX_SECONDS);
		return -RT_EINVAL;
	}

	if (!cfg.iterations && !cfg.seconds) {
		rt_kprintf("iterations and time limit are both zero\n");
		return -RT_EINVAL;
	}

	bus = rt_i2c_bus_device_find(cfg.bus_name);
	if (!bus) {
		rt_kprintf("I2C bus '%s' not found (use 'i2c_list')\n",
			   cfg.bus_name);
		return -RT_ENOENT;
	}

	wr_buf = rt_malloc(cfg.len);
	rd_buf = rt_malloc(cfg.len);
	xbuf = rt_malloc(cfg.word_bytes + cfg.page_size);
	if (!wr_buf || !rd_buf || !xbuf) {
		rt_kprintf("out of memory\n");
		goto out;
	}

	rt_kprintf("\n==== I2C Aging Test ====\n");
	rt_kprintf("Bus   : %s\n", cfg.bus_name);
	rt_kprintf("Addr  : 0x%02X (7-bit)\n", cfg.addr7);
	rt_kprintf("Range : 0x%04X..0x%04X, %u bytes, %u-byte word\n",
		   cfg.start, end - 1, cfg.len, cfg.word_bytes);
	if (cfg.read_only)
		rt_kprintf("Mode  : read-only (two-read compare)\n");
	else
		rt_kprintf("Mode  : write+verify, page %u B, delay %u ms\n",
			   cfg.page_size, cfg.delay_ms);
	rt_kprintf("Loop  : %u iterations, %u s time limit\n",
		   cfg.iterations, cfg.seconds);
	if (!cfg.read_only)
		rt_kprintf("NOTE  : this command writes the target device\n");
	rt_kprintf("\n");

	start_tick = rt_tick_get();
	if (cfg.seconds)
		deadline_ticks = rt_tick_from_millisecond(
			(rt_int32_t)(cfg.seconds * 1000u));

	step = cfg.iterations ? cfg.iterations / 20u : 100u;
	if (!step)
		step = 1;

	for (iter = 0; cfg.iterations == 0 || iter < cfg.iterations; iter++) {
		rt_tick_t round_start, round_ticks;
		rt_uint32_t round_ms;
		rt_err_t err;

		if (i2c_test_stopped()) {
			rt_kprintf("\n");
			break;
		}

		if (cfg.seconds && !stop &&
		    (rt_tick_get() - start_tick) >= deadline_ticks)
			break;

		round_start = rt_tick_get();
		err = i2c_aging_round(bus, &cfg, &st, wr_buf, rd_buf, xbuf,
				      iter);
		round_ticks = rt_tick_get() - round_start;
		round_ms = i2c_aging_ticks_to_ms(round_ticks);

		if (err == -RT_EINTR) {
			rt_kprintf("\nstopped during round %u\n", iter + 1);
			break;
		}

		if (!st.iter_pass && !st.iter_fail) {
			st.iter_ms_min = round_ms;
			st.iter_ms_max = round_ms;
		} else {
			if (round_ms < st.iter_ms_min)
				st.iter_ms_min = round_ms;
			if (round_ms > st.iter_ms_max)
				st.iter_ms_max = round_ms;
		}
		st.iter_ms_sum += round_ms;

		if (err) {
			st.iter_fail++;
			if (cfg.stop_on_error && !stop) {
				rt_kprintf("stopping at first error\n");
				stop = RT_TRUE;
			}
		} else {
			st.iter_pass++;
			if (!cfg.quiet &&
			    ((iter % step) == 0 ||
			     (cfg.iterations && iter + 1 == cfg.iterations)))
				rt_kprintf("iter %u/%u: PASS, %u ms\n",
					   iter + 1, cfg.iterations, round_ms);
		}

		/* Exercise the controller's error/timeout path. */
		if (cfg.neg_en &&
		    ((iter + 1) % I2C_AGING_NEG_PROBE_INTERVAL) == 0) {
			rt_uint8_t dummy = 0;
			struct rt_i2c_msg msg;
			rt_ssize_t r;

			msg.addr = cfg.neg_addr7;
			msg.flags = RT_I2C_RD;
			msg.buf = &dummy;
			msg.len = 1;
			r = rt_i2c_transfer(bus, &msg, 1);
			if (r == 1) {
				st.neg_unexpected++;
				if (!cfg.quiet)
					rt_kprintf("iter %u: unexpected ACK "
						   "from 0x%02X\n",
						   iter + 1, cfg.neg_addr7);
			} else {
				st.neg_expected++;
			}
		}

		if (stop)
			break;
	}

	elapsed_ms = i2c_aging_ticks_to_ms(rt_tick_get() - start_tick);

	rt_kprintf("\n==== I2C Aging Result ====\n");
	rt_kprintf("Iterations : %u pass, %u fail\n", st.iter_pass,
		   st.iter_fail);
	rt_kprintf("Bytes      : %llu written, %llu read\n",
		   (unsigned long long)st.bytes_written,
		   (unsigned long long)st.bytes_read);
	rt_kprintf("Errors     : %u transfer, %u mismatch\n", st.xfer_errors,
		   st.mismatches);
	if (cfg.neg_en)
		rt_kprintf("Neg probe  : %u expected fail, %u unexpected ACK\n",
			   st.neg_expected, st.neg_unexpected);
	if (st.iter_pass + st.iter_fail)
		rt_kprintf("Round ms   : min %u, avg %llu, max %u\n",
			   st.iter_ms_min,
			   (unsigned long long)(st.iter_ms_sum /
						(st.iter_pass + st.iter_fail)),
			   st.iter_ms_max);
	rt_kprintf("Elapsed    : %u ms\n", elapsed_ms);

	ret = (st.iter_fail || st.mismatches || st.neg_unexpected) ?
		      -RT_ERROR : RT_EOK;
	if (i2c_test_stopped() && ret == RT_EOK)
		ret = -RT_EINTR;

	rt_kprintf("Result     : %s\n",
		   ret == -RT_EINTR ? "STOPPED" :
		   (ret ? "FAILED" : "PASSED"));

out:
	if (wr_buf)
		rt_free(wr_buf);
	if (rd_buf)
		rt_free(rd_buf);
	if (xbuf)
		rt_free(xbuf);

	return ret;

usage:
	i2c_aging_usage();
	return -RT_EINVAL;
}

/*
 * Access-width cycle test.
 *
 * The other commands move bytes: i2c_read reads one byte per transfer and
 * i2c_aging writes pages of bytes.  This command instead treats the device
 * as 8/16/32/64-bit wide: each round writes one 1, 2, 4 and 8-byte value at
 * the same word address and reads it back, so the controller's byte-count
 * and FIFO paths are exercised for every access size.
 *
 * Every round it also issues two back-to-back SMBus block reads
 * (RT_I2C_M_RECV_LEN).  The driver has to re-arm the "length byte still
 * pending" state for each transfer; a stale state shows up as the second
 * read no longer shrinking msg.len to the length byte it received, which is
 * exactly the smbus_rcv_len reset bug seen in the first driver revision.
 */

struct i2c_width_cfg {
	const char *bus_name;
	rt_uint16_t addr7;
	rt_uint32_t start;
	rt_uint32_t iterations;
	rt_uint32_t word_bytes;
	rt_uint32_t delay_ms;
	rt_bool_t smbus_only;
};

static void i2c_width_usage(void)
{
	rt_kprintf("usage: i2c_width [bus] [addr] [options]\n");
	rt_kprintf("  -n count   rounds, default 10\n");
	rt_kprintf("  -a start   word address, aligned down to 8, default 0\n");
	rt_kprintf("  -w 1|2     word address width, default 1\n");
	rt_kprintf("  -d ms      delay after each write, default 5\n");
	rt_kprintf("  -S         only run the SMBus RECV_LEN check\n");
	rt_kprintf("defaults: bus %s addr 0x%02X\n", I2C_K3_DEFAULT_BUS,
		   I2C_K3_DEFAULT_ADDR);
	rt_kprintf("example: i2c_width i2c4 0x50 -n 100\n");
	rt_kprintf("NOTE: writes the target device\n");
}

static rt_err_t i2c_k3_word_write(struct rt_i2c_bus_device *bus,
				  rt_uint16_t addr7, rt_uint32_t word_bytes,
				  rt_uint8_t *xbuf, rt_uint32_t word,
				  const rt_uint8_t *data, rt_uint32_t len)
{
	struct rt_i2c_msg msg;
	rt_ssize_t ret;

	i2c_aging_encode_word(xbuf, word, word_bytes);
	rt_memcpy(xbuf + word_bytes, data, len);

	msg.addr = addr7;
	msg.flags = RT_I2C_WR;
	msg.buf = xbuf;
	msg.len = word_bytes + len;

	ret = rt_i2c_transfer(bus, &msg, 1);

	return (ret == 1) ? RT_EOK : (ret < 0 ? (rt_err_t)ret : -RT_EIO);
}

static rt_err_t i2c_k3_word_read(struct rt_i2c_bus_device *bus,
				 rt_uint16_t addr7, rt_uint32_t word_bytes,
				 rt_uint8_t *buf, rt_uint32_t word,
				 rt_uint32_t len)
{
	rt_uint8_t word_buf[2];
	struct rt_i2c_msg msgs[2];
	rt_ssize_t ret;

	i2c_aging_encode_word(word_buf, word, word_bytes);

	msgs[0].addr = addr7;
	msgs[0].flags = RT_I2C_WR;
	msgs[0].buf = word_buf;
	msgs[0].len = word_bytes;

	msgs[1].addr = addr7;
	msgs[1].flags = RT_I2C_RD;
	msgs[1].buf = buf;
	msgs[1].len = len;

	ret = rt_i2c_transfer(bus, msgs, 2);

	return (ret == 2) ? RT_EOK : (ret < 0 ? (rt_err_t)ret : -RT_EIO);
}

/*
 * One SMBus block read at word address @word.
 *
 * The driver shrinks the receive message to the length byte plus one, so
 * *out_len is the length byte the slave sent and msgs[1].len afterwards is
 * the proof that it was consumed as a length and not as data: a driver that
 * forgot to re-arm the receive state leaves len at the requested value.
 */
static rt_err_t i2c_k3_smbus_block_read(struct rt_i2c_bus_device *bus,
					rt_uint16_t addr7,
					rt_uint32_t word_bytes,
					rt_uint8_t *buf, rt_uint32_t word,
					rt_uint32_t *out_len)
{
	rt_uint8_t word_buf[2];
	struct rt_i2c_msg msgs[2];
	rt_uint32_t req_len = SPACEMIT_I2C_SMBUS_BLOCK_MAX + 2;
	rt_ssize_t ret;

	i2c_aging_encode_word(word_buf, word, word_bytes);

	msgs[0].addr = addr7;
	msgs[0].flags = RT_I2C_WR;
	msgs[0].buf = word_buf;
	msgs[0].len = word_bytes;

	msgs[1].addr = addr7;
	msgs[1].flags = RT_I2C_RD | RT_I2C_M_RECV_LEN;
	msgs[1].buf = buf;
	msgs[1].len = req_len;

	ret = rt_i2c_transfer(bus, msgs, 2);
	if (ret != 2)
		return ret < 0 ? (rt_err_t)ret : -RT_EIO;

	*out_len = buf[0];

	if (msgs[1].len == req_len)
		return -RT_EBUSY;	/* length byte not consumed */
	if (msgs[1].len != *out_len + 1)
		return -RT_ERROR;	/* length and message disagree */

	return RT_EOK;
}

/*
 * One SMBus block read plus payload check.  The slave has been programmed
 * with the length byte and payload in expect[-1..], so both the length
 * handling and the data can be verified.
 */
static rt_err_t i2c_width_smbus_check(struct rt_i2c_bus_device *bus,
				      const struct i2c_width_cfg *cfg,
				      const rt_uint8_t *expect)
{
	rt_uint8_t blk[SPACEMIT_I2C_SMBUS_BLOCK_MAX + 2];
	rt_uint32_t len = 0;
	rt_err_t err;

	rt_memset(blk, 0, sizeof(blk));

	err = i2c_k3_smbus_block_read(bus, cfg->addr7, cfg->word_bytes, blk,
				      cfg->start, &len);
	if (err)
		return err;

	if (len != I2C_WIDTH_SMBUS_LEN ||
	    blk[0] != I2C_WIDTH_SMBUS_LEN ||
	    rt_memcmp(&blk[1], expect, I2C_WIDTH_SMBUS_LEN))
		return -RT_ERROR;

	return RT_EOK;
}

static void i2c_width_one_round(struct rt_i2c_bus_device *bus,
				const struct i2c_width_cfg *cfg,
				rt_uint32_t iter, rt_uint32_t passes[],
				rt_uint32_t fails[])
{
	rt_uint8_t xbuf[2 + I2C_WIDTH_MAX_BYTES];
	rt_uint8_t wr[I2C_WIDTH_MAX_BYTES];
	rt_uint8_t rd[I2C_WIDTH_MAX_BYTES];
	rt_uint32_t wi, i, len;
	rt_err_t err;

	for (wi = 0; wi < I2C_WIDTH_NR; wi++) {
		if (i2c_test_stopped())
			return;

		len = I2C_WIDTH_BYTES[wi];

		for (i = 0; i < len; i++)
			wr[i] = (rt_uint8_t)(iter * 37u + wi * 11u + i * 7u +
					     0x5au);
		rt_memset(rd, 0, sizeof(rd));

		err = i2c_k3_word_write(bus, cfg->addr7, cfg->word_bytes,
					xbuf, cfg->start, wr, len);
		if (!err) {
			i2c_aging_delay_ms(cfg->delay_ms);
			err = i2c_k3_word_read(bus, cfg->addr7, cfg->word_bytes,
					       rd, cfg->start, len);
		}
		if (!err && rt_memcmp(wr, rd, len))
			err = -RT_ERROR;

		if (err) {
			fails[wi]++;
			rt_kprintf("round %u: %u-bit %s failed (%d)\n",
				   iter + 1, len * 8,
				   err == -RT_ERROR ? "data" : "xfer",
				   (int)err);
		} else {
			passes[wi]++;
		}
	}
}

static int i2c_width_run(int argc, char **argv)
{
	struct i2c_width_cfg cfg;
	struct rt_i2c_bus_device *bus;
	rt_uint32_t passes[I2C_WIDTH_NR] = { 0 };
	rt_uint32_t fails[I2C_WIDTH_NR] = { 0 };
	rt_uint32_t smbus_ok = 0, smbus_fail = 0, smbus_skip = 0;
	rt_uint32_t iter, wi, value;
	rt_uint8_t xbuf[2 + I2C_WIDTH_MAX_BYTES];
	rt_uint8_t smb[I2C_WIDTH_SMBUS_LEN + 1];
	rt_err_t err1, err2;
	int argi = 1;
	int ret = RT_EOK;

	rt_memset(&cfg, 0, sizeof(cfg));
	cfg.bus_name = I2C_K3_DEFAULT_BUS;
	cfg.addr7 = I2C_K3_DEFAULT_ADDR;
	cfg.iterations = 10;
	cfg.word_bytes = 1;
	cfg.delay_ms = 5;

	if (argi < argc && argv[argi][0] != '-') {
		cfg.bus_name = argv[argi++];

		if (argi < argc && argv[argi][0] != '-') {
			if (i2c_aging_parse_u32(argv[argi], &value) ||
			    value > 0x7f)
				goto usage;
			cfg.addr7 = (rt_uint16_t)value;
			argi++;
		}
	}

	while (argi < argc) {
		const char *opt = argv[argi++];

		if (!rt_strcmp(opt, "-h"))
			goto usage;

		if (!rt_strcmp(opt, "-S")) {
			cfg.smbus_only = RT_TRUE;
			continue;
		}

		if (argi >= argc)
			goto usage;

		if (i2c_aging_parse_u32(argv[argi], &value))
			goto usage;
		argi++;

		if (!rt_strcmp(opt, "-n"))
			cfg.iterations = value;
		else if (!rt_strcmp(opt, "-a"))
			cfg.start = value;
		else if (!rt_strcmp(opt, "-w"))
			cfg.word_bytes = value;
		else if (!rt_strcmp(opt, "-d"))
			cfg.delay_ms = value;
		else
			goto usage;
	}

	if (cfg.word_bytes != 1 && cfg.word_bytes != 2) {
		rt_kprintf("invalid word width %u (use 1 or 2)\n",
			   cfg.word_bytes);
		return -RT_EINVAL;
	}

	if (cfg.delay_ms > I2C_AGING_MAX_DELAY_MS) {
		rt_kprintf("invalid delay %u ms (max %u)\n", cfg.delay_ms,
			   I2C_AGING_MAX_DELAY_MS);
		return -RT_EINVAL;
	}

	if (!cfg.iterations || cfg.iterations > I2C_WIDTH_MAX_ITER) {
		rt_kprintf("invalid count %u (1..%u)\n", cfg.iterations,
			   I2C_WIDTH_MAX_ITER);
		return -RT_EINVAL;
	}

	/* every width is written at the same aligned address */
	cfg.start &= ~(I2C_WIDTH_MAX_BYTES - 1u);

	bus = rt_i2c_bus_device_find(cfg.bus_name);
	if (!bus) {
		rt_kprintf("I2C bus '%s' not found (use 'i2c_list')\n",
			   cfg.bus_name);
		return -RT_ENOENT;
	}

	rt_kprintf("\n==== I2C Access Width Test ====\n");
	rt_kprintf("Bus   : %s\n", cfg.bus_name);
	rt_kprintf("Addr  : 0x%02X (7-bit)\n", cfg.addr7);
	rt_kprintf("Word  : 0x%04X, %u-byte address\n", cfg.start,
		   cfg.word_bytes);
	rt_kprintf("Widths: 8, 16, 32, 64 bit\n");
	rt_kprintf("Rounds: %u\n", cfg.iterations);
	rt_kprintf("NOTE  : this command writes the target device\n");
	rt_kprintf("\n");

	for (iter = 0; iter < cfg.iterations; iter++) {
		if (i2c_test_stopped()) {
			rt_kprintf("\n");
			break;
		}

		if (!cfg.smbus_only)
			i2c_width_one_round(bus, &cfg, iter, passes, fails);

		/*
		 * SMBus block read.  Program [length][payload] first so the
		 * slave answers with a valid SMBus length byte, then issue two
		 * block reads in a row: the second one only behaves if the
		 * driver re-armed its receive state after the first.
		 */
		smb[0] = I2C_WIDTH_SMBUS_LEN;
		for (wi = 0; wi < I2C_WIDTH_SMBUS_LEN; wi++)
			smb[1 + wi] = (rt_uint8_t)(0xa0u + wi + iter);

		err1 = i2c_k3_word_write(bus, cfg.addr7, cfg.word_bytes, xbuf,
					 cfg.start, smb, I2C_WIDTH_SMBUS_LEN + 1);
		if (err1) {
			smbus_fail++;
			rt_kprintf("round %u: cannot program smbus header "
				   "(%d)\n", iter + 1, (int)err1);
			continue;
		}
		i2c_aging_delay_ms(cfg.delay_ms);

		err1 = i2c_width_smbus_check(bus, &cfg, &smb[1]);
		err2 = i2c_width_smbus_check(bus, &cfg, &smb[1]);

		if (err1 || err2) {
			/*
			 * A slave that does not implement block read fails
			 * both reads the same way; only a different outcome
			 * between them points at the driver state.
			 */
			if (err1 == err2) {
				smbus_skip++;
				if (iter == 0)
					rt_kprintf("round 1: smbus block read "
						   "not usable (%d), skipped\n",
						   (int)err1);
			} else {
				smbus_fail++;
				rt_kprintf("round %u: smbus state not reset, "
					   "first %d second %d\n",
					   iter + 1, (int)err1, (int)err2);
			}
		} else {
			smbus_ok++;
		}
	}

	rt_kprintf("\n==== I2C Access Width Result ====\n");
	if (!cfg.smbus_only) {
		for (wi = 0; wi < I2C_WIDTH_NR; wi++)
			rt_kprintf("%2u-bit : %u pass, %u fail\n",
				   I2C_WIDTH_BYTES[wi] * 8, passes[wi],
				   fails[wi]);
	}
	rt_kprintf("SMBus : %u pass, %u fail, %u skipped (RECV_LEN reset)\n",
		   smbus_ok, smbus_fail, smbus_skip);

	for (wi = 0; wi < I2C_WIDTH_NR; wi++)
		if (fails[wi])
			ret = -RT_ERROR;
	if (smbus_fail)
		ret = -RT_ERROR;
	if (i2c_test_stopped() && ret == RT_EOK)
		ret = -RT_EINTR;

	rt_kprintf("Result : %s\n",
		   ret == -RT_EINTR ? "STOPPED" : (ret ? "FAILED" : "PASSED"));

	return ret;

usage:
	i2c_width_usage();
	return -RT_EINVAL;
}

static int i2c_list_entry(int argc, char **argv)
{
	struct rt_object_information *info;
	struct rt_object *obj;
	int found = 0;

	RT_UNUSED(argc);
	RT_UNUSED(argv);

	info = rt_object_get_information(RT_Object_Class_Device);

	rt_kprintf("Available I2C buses:\n");

	if (info) {
		rt_list_for_each_entry(obj, &info->object_list, list) {
			struct rt_device *dev;

			dev = rt_container_of(obj, struct rt_device, parent);
			if (dev->type == RT_Device_Class_I2CBUS) {
				rt_kprintf("  %s\n", dev->parent.name);
				found++;
			}
		}
	}

	if (found == 0)
		rt_kprintf("  None\n");

	return RT_EOK;
}

static rt_uint32_t i2c_k3_read(struct spacemit_i2c_dev *i2c, rt_uint32_t reg)
{
	return HWREG32((rt_uint8_t *)i2c->mapbase + reg);
}

static void i2c_k3_write(struct spacemit_i2c_dev *i2c, rt_uint32_t reg,
			 rt_uint32_t val)
{
	HWREG32((rt_uint8_t *)i2c->mapbase + reg) = val;
}

static rt_uint32_t i2c_k3_pad_offset(rt_uint32_t pad)
{
	/* same rule as pinctrl-k3.c: pads above 130 skip two MFPR words */
	return (pad > I2C_K3_PAD_OFFSET_GAP ? pad + 2u : pad) << 2;
}

/*
 * Dump the controller, the clock rates and the MFPR words of the pads
 * named in the controller's pinctrl-0 group.  With "poll" it also starts
 * one address byte and polls the status register, which tells the
 * controller-clock path and the interrupt path apart: a start that never
 * raises SR_ITE/SR_BED means the unit is not running at all.
 */
static int i2c_dbg_run(int argc, char **argv)
{
	struct rt_i2c_bus_device *bus;
	struct spacemit_i2c_dev *i2c;
	struct rt_ofw_node *conf_np;
	rt_uint32_t val, pad, i;
	rt_uint32_t sr;
	void *mfpr;
	int ret = RT_EOK;
	rt_bool_t poll = RT_FALSE;

	if (argc < 2) {
		rt_kprintf("usage: i2c_dbg <bus> [poll]\n");
		return -RT_EINVAL;
	}

	if (argc > 2 && !rt_strcmp(argv[2], "poll"))
		poll = RT_TRUE;

	bus = i2c_k3_get_bus(argv[1]);
	if (bus == RT_NULL)
		return -RT_ENOENT;

	i2c = rt_container_of(bus, struct spacemit_i2c_dev, dev);

	rt_kprintf("\n==== I2C Debug (%s) ====\n", i2c->name);
	rt_kprintf("mapbase %p irq %d clk_rate %u fast %d\n",
		   i2c->mapbase, i2c->irq, i2c->clk_rate, i2c->fast_mode);
	rt_kprintf("CR  0x%08x  SR 0x%08x  BMR 0x%08x\n",
		   i2c_k3_read(i2c, REG_CR), i2c_k3_read(i2c, REG_SR),
		   i2c_k3_read(i2c, REG_BMR));
	rt_kprintf("LCR 0x%08x  WCR 0x%08x\n",
		   i2c_k3_read(i2c, REG_LCR), i2c_k3_read(i2c, REG_WCR));

	/* the rate is read back from the Linux CCU through the CRU proxy */
	rt_kprintf("func clk %lu Hz, bus clk %lu Hz\n",
		   (unsigned long)rt_clk_get_rate(i2c->clk),
		   (unsigned long)rt_clk_get_rate(i2c->bus_clk));

	/* pads of the pinctrl-0 group the i2c node points at */
	conf_np = rt_ofw_parse_phandle(bus->parent.ofw_node, "pinctrl-0", 0);

	mfpr = rt_ioremap((void *)I2C_K3_MFPR_BASE, I2C_K3_MFPR_SIZE);
	if (mfpr) {
		if (conf_np) {
			struct rt_ofw_node *pin_np;

			rt_ofw_foreach_available_child_node(conf_np, pin_np) {
				struct rt_ofw_prop *prop =
					rt_ofw_get_prop(pin_np, "pinmux",
							RT_NULL);
				const rt_uint32_t *cell = RT_NULL;

				while (prop && (cell = rt_ofw_prop_next_u32(
							prop, cell, &val))) {
					rt_uint32_t offset;
					rt_uint32_t mux;

					pad = val >> 16;
					offset = i2c_k3_pad_offset(pad);
					mux = HWREG32((rt_uint8_t *)mfpr +
						      offset);
					rt_kprintf("pad %u mfpr[0x%03x] = "
						   "0x%08x (mux %u)\n",
						   pad, offset, mux, mux & 0x7);
				}
			}
		}
		rt_iounmap(mfpr);
	}

	if (conf_np)
		rt_ofw_node_put(conf_np);

	if (!poll)
		return RT_EOK;

	/* one raw address byte, polled, no interrupt involvement */
	i2c_k3_write(i2c, REG_CR, CR_MODE_FAST | CR_GCD | CR_SCLE |
				 CR_MSDE | CR_MSDIE | CR_BEIE | CR_ALDIE);
	i2c_k3_write(i2c, REG_DBR, (0x50 << 1) | 0);
	i2c_k3_write(i2c, REG_CR, i2c_k3_read(i2c, REG_CR) |
				 CR_START | CR_TB | CR_DTEIE | CR_IUE);

	for (i = 0; i < 200; i++) {
		sr = i2c_k3_read(i2c, REG_SR);
		if (sr & (SR_ITE | SR_BED | SR_MSD | SR_ALD))
			break;
		rt_hw_us_delay(50);
	}

	rt_kprintf("poll: after %u us, SR 0x%08x "
		   "(UB %u IBB %u ITE %u BED %u MSD %u)\n",
		   i * 50u, i2c_k3_read(i2c, REG_SR),
		   !!(i2c_k3_read(i2c, REG_SR) & SR_UB),
		   !!(i2c_k3_read(i2c, REG_SR) & SR_IBB),
		   !!(i2c_k3_read(i2c, REG_SR) & SR_ITE),
		   !!(i2c_k3_read(i2c, REG_SR) & SR_BED),
		   !!(i2c_k3_read(i2c, REG_SR) & SR_MSD));

	/* leave the controller in the state the driver expects */
	i2c_k3_write(i2c, REG_CR, CR_UR);
	rt_hw_us_delay(10);
	i2c_k3_write(i2c, REG_CR, 0);
	i2c_k3_write(i2c, REG_LCR, i2c->i2c_lcr);
	i2c_k3_write(i2c, REG_WCR, SPACEMIT_I2C_WCR_INIT_VALUE);

	return ret;
}

/*
 * Background execution.
 *
 * The MSH entry points only validate and copy their arguments and start
 * this worker thread; the test body then runs there instead of on the
 * shell thread.  Only one test may run at a time because the commands poke
 * the same controllers and, for i2c_dbg poll, the bus directly.
 */
struct i2c_test_job {
	const char *name;
	int (*entry)(int argc, char **argv);
	int argc;
	char **argv;
};

static struct i2c_test_job i2c_test_job;
static volatile rt_bool_t i2c_test_busy;

static void i2c_test_thread_entry(void *parameter)
{
	struct i2c_test_job *job = (struct i2c_test_job *)parameter;
	int ret;

	ret = job->entry(job->argc, job->argv);

	if (ret == -RT_EINTR)
		rt_kprintf("\n[%s] stopped by user\n", job->name);
	else
		rt_kprintf("\n[%s] finished: %s (%d)\n", job->name,
			   ret ? "FAILED" : "PASSED", ret);

	if (job->argv != RT_NULL)
		rt_free(job->argv);
	job->argv = RT_NULL;
	i2c_test_busy = RT_FALSE;
}

/*
 * Deep-copy argv: the shell reuses its argument buffer as soon as the
 * command returns, while the worker runs for minutes or hours.
 */
static int i2c_test_launch(const char *name,
			   int (*entry)(int argc, char **argv),
			   int argc, char **argv)
{
	struct i2c_test_job *job = &i2c_test_job;
	rt_thread_t tid;
	rt_size_t size = (rt_size_t)(argc + 1) * sizeof(char *);
	char *block, *p;
	int i;

	if (i2c_test_busy) {
		rt_kprintf("%s is still running, use 'i2c_stop' first\n",
			   job->name);
		return -RT_EBUSY;
	}

	for (i = 0; i < argc; i++)
		size += rt_strlen(argv[i]) + 1;

	block = rt_malloc(size);
	if (block == RT_NULL) {
		rt_kprintf("out of memory\n");
		return -RT_ENOMEM;
	}

	job->name = name;
	job->entry = entry;
	job->argc = argc;
	job->argv = (char **)block;

	p = block + (rt_size_t)(argc + 1) * sizeof(char *);
	for (i = 0; i < argc; i++) {
		rt_size_t len = rt_strlen(argv[i]) + 1;

		rt_memcpy(p, argv[i], len);
		job->argv[i] = p;
		p += len;
	}
	job->argv[argc] = RT_NULL;

	i2c_test_stop_req = RT_FALSE;
	i2c_test_busy = RT_TRUE;

	tid = rt_thread_create(I2C_TEST_THREAD_NAME, i2c_test_thread_entry,
			       job, I2C_TEST_THREAD_STACK_SIZE,
			       I2C_TEST_THREAD_PRIORITY,
			       I2C_TEST_THREAD_TICK);
	if (tid == RT_NULL) {
		i2c_test_busy = RT_FALSE;
		rt_free(block);
		job->argv = RT_NULL;
		rt_kprintf("cannot create test thread\n");
		return -RT_ENOMEM;
	}

	rt_thread_startup(tid);
	rt_kprintf("%s started in thread '%s', use 'i2c_stop' to abort\n",
		   name, I2C_TEST_THREAD_NAME);
	return RT_EOK;
}

static int i2c_stop_entry(int argc, char **argv)
{
	RT_UNUSED(argc);
	RT_UNUSED(argv);

	if (!i2c_test_busy) {
		rt_kprintf("no test is running\n");
		return RT_EOK;
	}

	i2c_test_stop_req = RT_TRUE;
	rt_kprintf("stopping %s...\n", i2c_test_job.name);

	return RT_EOK;
}

/*
 * The test commands hand their work to the worker thread and return at
 * once; only i2c_list (a device-list walk) and i2c_stop (a flag write) run
 * on the shell thread.
 */
static int i2c_test_entry(int argc, char **argv)
{
	return i2c_test_launch("i2c_test", i2c_test_run, argc, argv);
}

static int i2c_read_entry(int argc, char **argv)
{
	return i2c_test_launch("i2c_read", i2c_read_run, argc, argv);
}

static int i2c_aging_entry(int argc, char **argv)
{
	return i2c_test_launch("i2c_aging", i2c_aging_run, argc, argv);
}

static int i2c_dbg_entry(int argc, char **argv)
{
	return i2c_test_launch("i2c_dbg", i2c_dbg_run, argc, argv);
}

static int i2c_width_entry(int argc, char **argv)
{
	return i2c_test_launch("i2c_width", i2c_width_run, argc, argv);
}

MSH_CMD_EXPORT_ALIAS(i2c_test_entry, i2c_test,
		     I2C full range read/write test - optional bus and addr);
MSH_CMD_EXPORT_ALIAS(i2c_read_entry, i2c_read,
		     I2C read test - needs bus addr and len);
MSH_CMD_EXPORT_ALIAS(i2c_aging_entry, i2c_aging,
		     I2C aging burn-in test with rotating patterns);
MSH_CMD_EXPORT_ALIAS(i2c_width_entry, i2c_width,
		     I2C 8/16/32/64-bit access cycle and SMBus RECV_LEN test);
MSH_CMD_EXPORT_ALIAS(i2c_list_entry, i2c_list,
		     List all available I2C devices);
MSH_CMD_EXPORT_ALIAS(i2c_dbg_entry, i2c_dbg,
		     Dump I2C registers and pinmux state);
MSH_CMD_EXPORT_ALIAS(i2c_stop_entry, i2c_stop,
		     Stop the running I2C test thread);
