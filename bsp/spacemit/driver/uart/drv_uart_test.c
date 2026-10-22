// SPDX-License-Identifier: Apache-2.0
/* K3 external UART loopback and RTS/CTS configuration checks. */
#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>
#include "drv_uart.h"

#include <finsh.h>

static int uart_loopback_one(const char *name, rt_uint32_t baud,
			     unsigned int rounds, rt_bool_t flow)
{
	rt_device_t dev = rt_device_find(name);
	struct k3_uart_info before = { 0 }, after = { 0 };
	struct serial_configure saved, config = RT_SERIAL_CONFIG_DEFAULT;
	rt_uint8_t tx[32], rx[32];
	unsigned int total = 0, round, offset, i;
	rt_err_t err;
	int result = -1;

	if (!dev || rt_device_control(dev, K3_UART_CTRL_GET_INFO, &before)) {
		rt_kprintf("FAIL %s: device missing or not a K3 UART\n", name);
		return -1;
	}

	if (dev == rt_console_get_device() || dev->ref_count ||
	    (rt_strcmp(name, "uart1") && rt_strcmp(name, "uart5"))) {
		rt_kprintf("SKIP %s: console, busy, or not UART1/UART5\n",
			   name);
		return -1;
	}

	if (flow && !before.auto_flow_control) {
		rt_kprintf("FAIL %s: this pin group has no RTS/CTS\n", name);
		return -1;
	}

	saved = ((struct rt_serial_device *)dev)->config;
	config.baud_rate = baud;
	config.flowcontrol = flow ? RT_SERIAL_FLOWCONTROL_CTSRTS :
				    RT_SERIAL_FLOWCONTROL_NONE;
	err = rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &config);
	if (err) {
		rt_kprintf("FAIL %s: configure baud=%u err=%d\n", name, baud,
			   err);
		goto restore;
	}

	err = rt_device_open(dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
	if (err) {
		rt_kprintf("FAIL %s: open err=%d\n", name, err);
		goto restore;
	}

	/* CONFIG before open only saves settings on an already activated device. */
	rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &config);
	rt_device_control(dev, K3_UART_CTRL_GET_INFO, &after);
	if (after.baud_rate != baud ||
	    (after.mcr & 0x32) != (flow ? 0x22 : 0)) {
		rt_kprintf("FAIL %s: requested baud=%u configured=%u\n", name,
			   baud, after.baud_rate);
		goto close;
	}

	/* Drain stale data before measuring. All subsequent reads use the ISR FIFO. */
	while (rt_device_read(dev, 0, rx, sizeof(rx)) > 0)
		;

	rt_device_control(dev, K3_UART_CTRL_GET_INFO, &before);

	for (round = 0; round < rounds; round++) {
		for (offset = 0; offset < 256; offset += sizeof(tx)) {
			rt_size_t received = 0;
			rt_tick_t start;

			for (i = 0; i < sizeof(tx); i++)
				tx[i] = (rt_uint8_t)(offset + i + round);

			if (rt_device_write(dev, 0, tx, sizeof(tx)) !=
			    sizeof(tx)) {
				rt_kprintf("FAIL %s: TX timeout at byte %u\n",
					   name, total);
				goto close;
			}

			start = rt_tick_get();
			while (received < sizeof(rx)) {
				rt_ssize_t n =
					rt_device_read(dev, 0, rx + received,
						       sizeof(rx) - received);

				if (n < 0) {
					rt_kprintf("FAIL %s: read err=%d\n",
						   name, (int)n);
					goto close;
				}

				received += n;
				if (received == sizeof(rx))
					break;

				if ((rt_tick_t)(rt_tick_get() - start) >=
				    rt_tick_from_millisecond(1000)) {
					rt_kprintf(
						"FAIL %s: RX timeout at byte %u got=%u/32\n",
						name, total,
						(unsigned int)received);
					goto close;
				}

				rt_thread_mdelay(1);
			}

			for (i = 0; i < sizeof(tx); i++) {
				if (rx[i] != tx[i]) {
					rt_kprintf(
						"FAIL %s: byte=%u expected=%02x got=%02x\n",
						name, total + i, tx[i], rx[i]);
					goto close;
				}
			}

			total += sizeof(tx);
		}
	}

	rt_device_control(dev, K3_UART_CTRL_GET_INFO, &after);
	if (after.irq_count == before.irq_count ||
	    after.rx_errors != before.rx_errors) {
		rt_kprintf("FAIL %s: IRQ delta=%u RX-error delta=%u\n", name,
			   after.irq_count - before.irq_count,
			   after.rx_errors - before.rx_errors);
		goto close;
	}

	rt_kprintf("PASS %s baud=%u bytes=%u flow=%u\n", name, baud, total,
		   flow);
	result = 0;

close:
	rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &saved);
	rt_device_close(dev);
restore:
	rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &saved);
	return result;
}

/*
 * No TX: verify actual register state, since serial v1 does not propagate
 * configure() errors through RT_DEVICE_CTRL_CONFIG on an open device.
 */
static int uart_config_test(const char *name)
{
	rt_device_t dev = rt_device_find(name);
	struct rt_serial_device *serial;
	struct serial_configure saved, cfg;
	struct k3_uart_info info = { 0 };
	int result = -1;
	unsigned int flow, max_flow;

	if (!dev || (rt_strcmp(name, "uart1") && rt_strcmp(name, "uart5")) ||
	    dev == rt_console_get_device() || dev->ref_count ||
	    rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info)) {
		return -1;
	}

	serial = (struct rt_serial_device *)dev;
	saved = serial->config;
	if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX))
		return -1;

	cfg = saved;
	max_flow = info.auto_flow_control ? 1 : 0;
	for (flow = 0; flow <= max_flow; flow++) {
		cfg.flowcontrol = flow;
		rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &cfg);
		rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info);
		if ((info.mcr & 0x32) != (flow ? 0x22 : 0)) {
			rt_kprintf("FAIL %s: flow configuration %u\n", name,
				   flow);
			goto close;
		}

		rt_kprintf("PASS %s config flow=%u (no TX)\n", name, flow);
	}

	if (!info.auto_flow_control) {
		cfg.flowcontrol = RT_SERIAL_FLOWCONTROL_CTSRTS;
		if (serial->ops->configure(serial, &cfg) != -RT_EINVAL) {
			rt_kprintf("FAIL %s accepted unsupported RTS/CTS\n",
				   name);
			goto close;
		}
		rt_kprintf("PASS %s rejects RTS/CTS on two-wire pin group\n",
			   name);
	}

	result = 0;

close:
	rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &saved);
	rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info);
	if ((info.mcr & 0x32) != (saved.flowcontrol ? 0x22 : 0)) {
		rt_kprintf("FAIL %s: restore configuration\n", name);
		result = -1;
	}

	rt_device_close(dev);
	return result;
}

static int uart_flow_aging(int argc, char **argv);
static rt_bool_t uart_flow_busy(void);

static int uart_test(int argc, char **argv)
{
	static const char *const devices[] = { "uart0", "uart1", "uart5" };
	unsigned int baud = 115200, rounds = 4, flow = 0, i, passed = 0,
		     failed = 0;
	char *end;

	if (argc >= 2 && !rt_strcmp(argv[1], "flow"))
		return uart_flow_aging(argc, argv);

	if (uart_flow_busy()) {
		rt_kprintf(
			"UART flow worker busy; use uart_test flow status/stop\n");
		return -RT_EBUSY;
	}

	if (argc == 2 && !rt_strcmp(argv[1], "list")) {
		for (i = 0; i < RT_ARRAY_SIZE(devices); i++) {
			struct k3_uart_info info = { 0 };
			rt_device_t dev = rt_device_find(devices[i]);

			if (!dev ||
			    rt_device_control(dev, K3_UART_CTRL_GET_INFO,
					      &info)) {
				rt_kprintf("%s: missing\n", devices[i]);
				continue;
			}

			rt_kprintf("%s role=%s baud=%u rtscts=%u\n", devices[i],
				   dev == rt_console_get_device() ? "console" :
								    "external",
				   info.actual_baud, info.auto_flow_control);
		}
		return 0;
	}

	if (argc == 3 && !rt_strcmp(argv[1], "config"))
		return uart_config_test(argv[2]);

	if (argc < 2 || argc > 5)
		goto usage;

	if (argc > 2) {
		baud = strtoul(argv[2], &end, 10);
		if (!argv[2][0] || *end || baud < 9600 || baud > 3000000)
			goto usage;
	}

	if (argc > 3) {
		rounds = strtoul(argv[3], &end, 10);
		if (!argv[3][0] || *end || !rounds || rounds > 1024)
			goto usage;
	}

	if (argc > 4) {
		flow = strtoul(argv[4], &end, 10);
		if (!argv[4][0] || *end || flow > 1)
			goto usage;
	}

	if (rt_strcmp(argv[1], "all"))
		return uart_loopback_one(argv[1], baud, rounds, flow);

	if (flow)
		goto usage;

	for (i = 1; i < RT_ARRAY_SIZE(devices); i++)
		if (uart_loopback_one(devices[i], baud, rounds, RT_FALSE))
			failed++;
		else
			passed++;

	rt_kprintf(
		"UART EXTERNAL LOOPBACK: pass=%u fail=%u baud=%u bytes/port=%u\n",
		passed, failed, baud, rounds * 256);
	return failed ? -1 : 0;

usage:
	rt_kprintf(
		"uart_test flow <rx|tx> [rounds=1000] (background RTS/CTS aging)\n");
	rt_kprintf("uart_test flow status | stop\n");
	rt_kprintf("uart_test list | config <uart1|uart5>\n");
	rt_kprintf(
		"uart_test <uart1|uart5|all> [baud=115200] [rounds=4] [flow=0]\n");
	rt_kprintf(
		"External jumpers required: UART1 8-10, RTS/CTS 11-36; UART5 3-5.\n");
	rt_kprintf("flow=1 only for UART1; no internal loopback is enabled.\n");
	return -1;
}
MSH_CMD_EXPORT(uart_test, K3 UART loopback and background RTS CTS flow test);

/*
 * Two-board automatic RTS/CTS test. The receiver deliberately stops the
 * hardware RX drain, not just the application read, to exercise FIFO backpressure.
 * Both roles run the same image; the console remains available.
 */
/* Shell and worker may run on different CPUs. Never hold this lock over I/O. */
static struct rt_spinlock flow_job_lock = RT_SPINLOCK_INIT;
static struct {
	rt_bool_t running, stop, receiver;
	unsigned int rounds, round, passed, failed;
	int result;
} flow_job;

static rt_bool_t uart_flow_busy(void)
{
	rt_base_t level = rt_spin_lock_irqsave(&flow_job_lock);
	rt_bool_t running = flow_job.running;

	rt_spin_unlock_irqrestore(&flow_job_lock, level);
	return running;
}

static rt_bool_t uart_flow_stop_requested(void)
{
	rt_base_t level = rt_spin_lock_irqsave(&flow_job_lock);
	rt_bool_t stop = flow_job.stop;

	rt_spin_unlock_irqrestore(&flow_job_lock, level);
	return stop;
}

static void uart_flow_progress(unsigned int round, unsigned int passed)
{
	rt_base_t level = rt_spin_lock_irqsave(&flow_job_lock);

	flow_job.round = round;
	flow_job.passed = passed;
	rt_spin_unlock_irqrestore(&flow_job_lock, level);
}

static rt_bool_t uart_flow_expired(rt_tick_t start, unsigned int ms)
{
	return (rt_tick_t)(rt_tick_get() - start) >=
	       rt_tick_from_millisecond(ms);
}

static int uart_flow_read(rt_device_t dev, rt_uint8_t *buf, unsigned int size,
			  unsigned int timeout_ms)
{
	rt_tick_t start = rt_tick_get();
	unsigned int pos = 0;

	while (pos < size) {
		rt_ssize_t n = rt_device_read(dev, 0, buf + pos, size - pos);

		if (n < 0 || uart_flow_expired(start, timeout_ms))
			return -1;

		pos += n;
		if (pos < size)
			rt_thread_mdelay(1);
	}

	return 0;
}

static int uart_flow_write(rt_device_t dev, const rt_uint8_t *buf,
			   unsigned int size, rt_tick_t start,
			   unsigned int timeout_ms, unsigned int *blocked)
{
	unsigned int pos = 0;

	while (pos < size) {
		rt_ssize_t n = rt_device_write(dev, 0, buf + pos, size - pos);

		if (n < 0 || uart_flow_expired(start, timeout_ms))
			return -1;

		pos += n;
		if (pos < size) {
			struct k3_uart_info info = { 0 };

			rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info);
			/* Do not gate writes in software. Only observe the hardware CTS. */
			if (!(info.msr & 0x10) && blocked)
				++*blocked;
			rt_thread_mdelay(1);
		}
	}

	return 0;
}

static rt_uint8_t uart_flow_pattern(unsigned int index)
{
	return (rt_uint8_t)((index * 73U) ^ (index >> 3) ^ (index >> 8) ^
			    0xa5U);
}

static int uart_flow_run(rt_bool_t receiver, unsigned int rounds)
{
	const unsigned int total = 8192, hold_ms = 2000;
	rt_uint8_t request[12] = { 'U', 'F', '0', '2' };
	const unsigned int request_size = sizeof(request);
	const rt_uint8_t ready[] = { 'R', 'D', 'Y', '1' };
	const rt_uint8_t good[] = { 'O', 'K', '0', '1' };
	rt_device_t dev;
	struct rt_serial_device *serial;
	struct serial_configure saved, cfg;
	struct k3_uart_info before = { 0 }, info = { 0 };
	rt_uint8_t buf[32];
	rt_bool_t held = RT_FALSE;
	unsigned int pos = 0, blocked = 0, i, round = 0, passed = 0;
	rt_tick_t start;
	int result = -1;
	const char *phase = "configure";

	dev = rt_device_find("uart1");
	if (!dev || dev == rt_console_get_device() || dev->ref_count ||
	    rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info) ||
	    !info.auto_flow_control) {
		rt_kprintf(
			"FAIL FLOW: UART1 missing, busy, console, or lacks RTS/CTS\n");
		return -1;
	}

	serial = (struct rt_serial_device *)dev;
	saved = serial->config;
	if (rt_device_open(dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX)) {
		rt_kprintf("FAIL FLOW: open UART1\n");
		return -1;
	}

	cfg = saved;
	cfg.baud_rate = 115200;
	cfg.data_bits = DATA_BITS_8;
	cfg.stop_bits = STOP_BITS_1;
	cfg.parity = PARITY_NONE;
	cfg.flowcontrol = RT_SERIAL_FLOWCONTROL_CTSRTS;
	rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &cfg);
	rt_device_control(dev, K3_UART_CTRL_GET_INFO, &before);
	if (before.baud_rate != 115200 || (before.mcr & 0x32) != 0x22) {
		rt_kprintf("FAIL FLOW: baud/flow configuration\n");
		goto close;
	}

	start = rt_tick_get();
	while (rt_device_read(dev, 0, buf, sizeof(buf)) > 0) {
		if (uart_flow_expired(start, 100)) {
			rt_kprintf("FAIL FLOW: input not idle before test\n");
			goto close;
		}
	}

	rt_kprintf("FLOW %s: start %u rounds, UART1 115200 RTS/CTS; "
		   "stop on first failure\n",
		   receiver ? "RX" : "TX", rounds);

	for (round = 0; round < rounds; ++round) {
		if (uart_flow_stop_requested()) {
			result = -RT_EINTR;
			goto close;
		}

		uart_flow_progress(round + 1, passed);
		pos = blocked = 0;

		request[0] = 'U';
		request[3] = '2';
		for (i = 0; i < 4; ++i) {
			request[4 + i] = (rt_uint8_t)((round + 1) >> (8 * i));
			request[8 + i] = (rt_uint8_t)(rounds >> (8 * i));
		}

		rt_device_control(dev, K3_UART_CTRL_GET_INFO, &before);

		if (receiver) {
			phase = "rx-handshake";
			if (round == 0) {
				rt_kprintf(
					"FLOW RX: ready for peer tx (60s timeout)\n");
			}
			if (uart_flow_read(dev, buf, request_size, 60000) ||
			    rt_memcmp(buf, request, request_size)) {
				rt_kprintf("FAIL FLOW RX: handshake\n");
				goto close;
			}

			/*
			 * Keep AFE and RTS enabled. Disabling RX service lets the hardware
			 * FIFO assert backpressure automatically; no software RTS toggling.
			 */
			phase = "rx-hold";
			if (rt_device_control(dev, RT_DEVICE_CTRL_CLR_INT,
					      (void *)RT_DEVICE_FLAG_INT_RX)) {
				goto close;
			}
			held = RT_TRUE;
			if (uart_flow_write(dev, ready, sizeof(ready),
					    rt_tick_get(), 3000, RT_NULL)) {
				goto close;
			}

			rt_thread_mdelay(hold_ms);
			rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info);
			if (!(info.lsr & 1) || (info.lsr & 0x1e) ||
			    (info.mcr & 0x32) != 0x22) {
				rt_kprintf(
					"FAIL FLOW RX: held FIFO empty, line error, or AFE disabled\n");
				goto close;
			}

			if (rt_device_control(dev, RT_DEVICE_CTRL_SET_INT,
					      (void *)RT_DEVICE_FLAG_INT_RX)) {
				goto close;
			}
			held = RT_FALSE;

			phase = "rx-payload";
			start = rt_tick_get();
			while (pos < total) {
				rt_ssize_t n = rt_device_read(dev, 0, buf,
							      sizeof(buf));

				if (n < 0 || uart_flow_expired(start, 15000)) {
					rt_kprintf(
						"FAIL FLOW RX: receive timeout/error at %u\n",
						pos);
					goto close;
				}

				for (i = 0; i < (unsigned int)n; i++) {
					if (buf[i] !=
					    uart_flow_pattern(pos + i)) {
						rt_kprintf(
							"FAIL FLOW RX: byte %u expected=%02x got=%02x\n",
							pos + i,
							uart_flow_pattern(pos +
									  i),
							buf[i]);
						goto close;
					}
				}

				pos += n;
				if (!n)
					rt_thread_mdelay(1);
			}

			rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info);
			if (pos != total ||
			    info.rx_errors != before.rx_errors ||
			    info.irq_count == before.irq_count ||
			    (info.lsr & 0x1e)) {
				rt_kprintf(
					"FAIL FLOW RX: byte count, RX errors, or no IRQ\n");
				goto close;
			}

			if (uart_flow_write(dev, good, sizeof(good),
					    rt_tick_get(), 3000, RT_NULL)) {
				goto close;
			}
		} else {
			phase = "tx-handshake";
			if (uart_flow_write(dev, request, request_size,
					    rt_tick_get(), 5000, RT_NULL) ||
			    uart_flow_read(dev, buf, sizeof(ready), 10000) ||
			    rt_memcmp(buf, ready, sizeof(ready))) {
				rt_kprintf(
					"FAIL FLOW TX: handshake (start peer rx first)\n");
				goto close;
			}

			phase = "tx-payload";
			start = rt_tick_get();
			while (pos < total) {
				for (i = 0; i < sizeof(buf); i++)
					buf[i] = uart_flow_pattern(pos + i);

				if (uart_flow_write(dev, buf, sizeof(buf),
						    start, 15000, &blocked)) {
					rt_kprintf(
						"FAIL FLOW TX: transmit timeout at %u\n",
						pos);
					goto close;
				}

				pos += sizeof(buf);
			}

			phase = "tx-ack";
			if (uart_flow_read(dev, buf, sizeof(good), 5000) ||
			    rt_memcmp(buf, good, sizeof(good))) {
				rt_kprintf(
					"FAIL FLOW TX: receiver did not validate full payload\n");
				goto close;
			}

			if (!blocked) {
				rt_kprintf(
					"FAIL FLOW TX: payload received but CTS blocking was not observed\n");
				goto close;
			}

			rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info);
			if (info.rx_errors != before.rx_errors ||
			    (info.lsr & 0x1e)) {
				goto close;
			}
		}

		/*
		 * Sequence/count are checked before each payload. After RX validates
		 * data and TX validates CTS blocking, exchange completion frames.
		 * Keep the UART open: the next request can safely queue while the peer
		 * finishes this round. Never flush between rounds.
		 */
		phase = "round-confirm";
		request[0] = 'D';
		if (receiver) {
			if (uart_flow_read(dev, buf, request_size, 5000) ||
			    rt_memcmp(buf, request, request_size)) {
				goto close;
			}

			request[0] = 'A';
			if (uart_flow_write(dev, request, request_size,
					    rt_tick_get(), 3000, RT_NULL)) {
				goto close;
			}
		} else {
			if (uart_flow_write(dev, request, request_size,
					    rt_tick_get(), 3000, RT_NULL)) {
				goto close;
			}

			request[0] = 'A';
			if (uart_flow_read(dev, buf, request_size, 5000) ||
			    rt_memcmp(buf, request, request_size)) {
				goto close;
			}
		}

		/* Drain this round's last control frame before counting success. */
		phase = "tx-drain";
		start = rt_tick_get();
		do {
			rt_device_control(dev, K3_UART_CTRL_GET_INFO, &info);
			if (uart_flow_expired(start, 1000)) {
				rt_kprintf("FAIL FLOW: TX did not drain\n");
				goto close;
			}
			if (!(info.lsr & 0x40))
				rt_thread_mdelay(1);
		} while (!(info.lsr & 0x40));

		++passed;
		uart_flow_progress(round + 1, passed);
		if (passed == 1 || passed % 10 == 0 || passed == rounds) {
			rt_kprintf("FLOW %s: round=%u/%u passed=%u failed=0\n",
				   receiver ? "RX" : "TX", round + 1, rounds,
				   passed);
		}
	}

	result = 0;

close:
	if (result && result != -RT_EINTR) {
		rt_kprintf("FAIL FLOW %s: phase=%s bytes=%u\n",
			   receiver ? "RX" : "TX", phase, pos);
	}

	if (held) {
		rt_device_control(dev, RT_DEVICE_CTRL_SET_INT,
				  (void *)RT_DEVICE_FLAG_INT_RX);
	}

	rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &saved);
	rt_device_close(dev);

	if (result && result != -RT_EINTR) {
		rt_kprintf(
			"FLOW failed; wait for peer timeout before retrying both roles.\n");
	}

	return result;
}

static void uart_flow_worker(void *parameter)
{
	rt_bool_t receiver;
	unsigned int rounds, passed, round;
	int result;
	rt_base_t level;

	(void)parameter;

	level = rt_spin_lock_irqsave(&flow_job_lock);
	receiver = flow_job.receiver;
	rounds = flow_job.rounds;
	rt_spin_unlock_irqrestore(&flow_job_lock, level);

	result = uart_flow_run(receiver, rounds);

	level = rt_spin_lock_irqsave(&flow_job_lock);
	flow_job.result = result;
	flow_job.failed = result && result != -RT_EINTR ? 1U : 0U;
	passed = flow_job.passed;
	round = flow_job.round;
	rt_spin_unlock_irqrestore(&flow_job_lock, level);

	rt_kprintf("FLOW %s: %s round=%u/%u passed=%u failed=%u\n",
		   receiver ? "RX" : "TX",
		   !result	       ? "DONE" :
		   result == -RT_EINTR ? "STOPPED" :
					 "FAILED",
		   round, rounds, passed,
		   result && result != -RT_EINTR ? 1U : 0U);

	level = rt_spin_lock_irqsave(&flow_job_lock);
	flow_job.running = RT_FALSE;
	rt_spin_unlock_irqrestore(&flow_job_lock, level);
}

static void uart_flow_status(void)
{
	rt_bool_t running, stop, receiver;
	unsigned int rounds, round, passed, failed;
	int result;
	rt_base_t level = rt_spin_lock_irqsave(&flow_job_lock);

	running = flow_job.running;
	stop = flow_job.stop;
	receiver = flow_job.receiver;
	rounds = flow_job.rounds;
	round = flow_job.round;
	passed = flow_job.passed;
	failed = flow_job.failed;
	result = flow_job.result;
	rt_spin_unlock_irqrestore(&flow_job_lock, level);

	rt_kprintf("FLOW %s: %s round=%u/%u passed=%u failed=%u\n",
		   receiver ? "RX" : "TX",
		   !rounds	       ? "IDLE" :
		   running	       ? (stop ? "STOPPING" : "RUNNING") :
		   !result	       ? "DONE" :
		   result == -RT_EINTR ? "STOPPED" :
					 "FAILED",
		   round, rounds, passed, failed);
}

static int uart_flow_aging(int argc, char **argv)
{
	unsigned int rounds = 1000;
	const char *p;
	rt_base_t level;
	rt_thread_t thread;
	rt_err_t err;

	if (argc == 3 && !rt_strcmp(argv[2], "status")) {
		uart_flow_status();
		return 0;
	}

	if (argc == 3 && !rt_strcmp(argv[2], "stop")) {
		level = rt_spin_lock_irqsave(&flow_job_lock);
		if (flow_job.running)
			flow_job.stop = RT_TRUE;
		rt_spin_unlock_irqrestore(&flow_job_lock, level);

		rt_kprintf(
			"Stop requested after current round/timeout; stop the peer too.\n");
		uart_flow_status();
		return 0;
	}

	if ((argc != 3 && argc != 4) ||
	    (rt_strcmp(argv[2], "rx") && rt_strcmp(argv[2], "tx"))) {
		goto usage;
	}

	if (argc == 4) {
		rounds = 0;
		for (p = argv[3]; *p; ++p) {
			if (*p < '0' || *p > '9' || rounds > 100000U)
				goto usage;

			rounds = rounds * 10 + (unsigned int)(*p - '0');
		}
		if (!rounds || rounds > 1000000U)
			goto usage;
	}

	level = rt_spin_lock_irqsave(&flow_job_lock);
	if (flow_job.running) {
		rt_spin_unlock_irqrestore(&flow_job_lock, level);

		rt_kprintf("UART flow worker already running\n");
		return -RT_EBUSY;
	}

	flow_job.running = RT_TRUE;
	flow_job.stop = RT_FALSE;
	flow_job.receiver = !rt_strcmp(argv[2], "rx");
	flow_job.rounds = rounds;
	flow_job.round = flow_job.passed = flow_job.failed = 0;
	flow_job.result = 0;
	rt_spin_unlock_irqrestore(&flow_job_lock, level);

	thread = rt_thread_create("uartflow", uart_flow_worker, RT_NULL,
				  16 * 1024, RT_THREAD_PRIORITY_MAX * 3 / 4,
				  10);
	if (!thread) {
		err = -RT_ENOMEM;
	} else {
		err = rt_thread_startup(thread);
		if (err)
			rt_thread_delete(thread);
	}

	if (err) {
		level = rt_spin_lock_irqsave(&flow_job_lock);
		flow_job.running = RT_FALSE;
		flow_job.result = err;
		flow_job.failed = 1;
		rt_spin_unlock_irqrestore(&flow_job_lock, level);

		rt_kprintf("FLOW: cannot start worker: %d\n", err);
		return err;
	}

	rt_kprintf("FLOW worker started; uart_test flow status/stop\n");
	return 0;

usage:
	rt_kprintf(
		"uart_test flow <rx|tx> [rounds=1000] (background, 1..1000000)\n");
	rt_kprintf("uart_test flow status | stop\n");
	rt_kprintf(
		"Both boards need this command and the same count; start rx then tx.\n");
	rt_kprintf(
		"Cross-board pins: A8-B10 A10-B8 A11-B36 A36-B11 and GND-GND.\n");
	return -1;
}
