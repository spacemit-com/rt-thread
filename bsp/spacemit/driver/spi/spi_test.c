/* SPDX-License-Identifier: Apache-2.0 */

#include <rtthread.h>

#if defined(BSP_SPI_TEST) && defined(RT_USING_FINSH) && defined(FINSH_USING_MSH)

#include <rtdevice.h>
#include <finsh.h>
#include <stdlib.h>
#include <errno.h>

#define SPI_TEST_DEVICE_NAME     "spitst"
#define NOR_SECTOR_SIZE          4096U
#define NOR_PAGE_SIZE            256U
#define NOR_CMD_JEDEC_ID         0x9f
#define NOR_CMD_READ_STATUS      0x05
#define NOR_CMD_WRITE_ENABLE     0x06
#define NOR_CMD_WRITE_DISABLE    0x04
#define NOR_CMD_SECTOR_ERASE     0x20
#define NOR_CMD_PAGE_PROGRAM     0x02
#define NOR_CMD_READ             0x03
#define NOR_STATUS_BUSY         0x01
#define NOR_STATUS_WEL          0x02
#define SPI_STRESS_CYCLES       20000U
#define SPI_STRESS_REPORT_CYCLES 1000U

struct spi_test_context
{
    struct rt_spi_device device;
    rt_uint8_t tx[NOR_PAGE_SIZE];
    rt_uint8_t rx[NOR_PAGE_SIZE];
};

enum spi_test_operation
{
    SPI_TEST_NONE,
    SPI_TEST_READ,
    SPI_TEST_WRITE,
    SPI_TEST_ERASE,
};

static rt_err_t spi_test_number(const char *text, rt_uint32_t min,
                               rt_uint32_t max, rt_uint32_t *value)
{
    unsigned long number;
    char *end;

    errno = 0;
    number = strtoul(text, &end, 0);
    if (errno || end == text || *end || text[0] == '-' ||
        number < min || number > max)
    {
        rt_kprintf("Invalid argument '%s': expected %u..%u (hex allowed)\n",
                   text, min, max);
        return -RT_EINVAL;
    }
    *value = number;
    return RT_EOK;
}

static rt_err_t spi_test_send(struct spi_test_context *test, const void *data,
                             rt_size_t length)
{
    rt_ssize_t result = rt_spi_transfer(&test->device, data, RT_NULL, length);

    if (result != (rt_ssize_t)length)
    {
        rt_kprintf("SPI send returned %ld, expected %u bytes\n",
                   (long)result, (unsigned int)length);
        return result < 0 ? (rt_err_t)result : -RT_EIO;
    }
    return RT_EOK;
}

static rt_err_t spi_test_status(struct spi_test_context *test, rt_uint8_t *status)
{
    rt_uint8_t command = NOR_CMD_READ_STATUS;
    rt_err_t err = rt_spi_send_then_recv(&test->device, &command, 1, status, 1);

    if (err)
    {
        rt_kprintf("Read flash status failed: %d\n", (int)err);
    }
    return err;
}

static rt_err_t spi_test_wait_ready(struct spi_test_context *test, rt_int32_t timeout_ms)
{
    rt_tick_t start = rt_tick_get();
    rt_tick_t timeout = rt_tick_from_millisecond(timeout_ms);
    rt_uint8_t status;
    rt_err_t err;

    do
    {
        err = spi_test_status(test, &status);
        if (err)
        {
            return err;
        }
        if (!(status & NOR_STATUS_BUSY))
        {
            return RT_EOK;
        }
        if ((rt_tick_t)(rt_tick_get() - start) >= timeout)
        {
            rt_kprintf("Flash busy timeout after %d ms, status=0x%02x\n",
                       timeout_ms, status);
            return -RT_ETIMEOUT;
        }
        rt_thread_mdelay(1);
    } while (1);
}

static rt_err_t spi_test_write_latch(struct spi_test_context *test, rt_bool_t enable)
{
    rt_uint8_t command = enable ? NOR_CMD_WRITE_ENABLE : NOR_CMD_WRITE_DISABLE;
    rt_uint8_t status;
    rt_err_t err = spi_test_status(test, &status);

    if (err)
    {
        return err;
    }
    if (status & NOR_STATUS_BUSY)
    {
        rt_kprintf("Cannot change write-enable latch while flash is busy\n");
        return -RT_EBUSY;
    }
    err = spi_test_send(test, &command, 1);
    if (err)
    {
        return err;
    }
    err = spi_test_status(test, &status);
    if (!err && (!!(status & NOR_STATUS_WEL) != !!enable))
    {
        rt_kprintf("Flash write-enable latch check failed: status=0x%02x\n", status);
        err = -RT_EIO;
    }
    return err;
}

static void spi_test_address(rt_uint8_t command[4], rt_uint8_t opcode,
                             rt_uint32_t address)
{
    command[0] = opcode;
    command[1] = address >> 16;
    command[2] = address >> 8;
    command[3] = address;
}

static rt_uint8_t spi_test_pattern(rt_uint32_t offset)
{
    return (rt_uint8_t)(0x55U + offset * 37U + (offset >> 3));
}

static rt_err_t spi_test_verify_sector(struct spi_test_context *test,
                                      rt_uint32_t address, rt_bool_t programmed)
{
    rt_uint8_t command[4], expected;
    rt_uint32_t offset, i;
    rt_err_t err;

    for (offset = 0; offset < NOR_SECTOR_SIZE; offset += NOR_PAGE_SIZE)
    {
        spi_test_address(command, NOR_CMD_READ, address + offset);
        err = rt_spi_send_then_recv(&test->device, command, sizeof(command),
                                   test->rx, sizeof(test->rx));
        if (err)
        {
            rt_kprintf("Flash read failed at 0x%06x: %d\n", address + offset, (int)err);
            return err;
        }
        for (i = 0; i < sizeof(test->rx); ++i)
        {
            expected = programmed && offset == 0 ? spi_test_pattern(i) : 0xff;
            if (test->rx[i] != expected)
            {
                rt_kprintf("FAIL %s at 0x%06x: expected=0x%02x received=0x%02x\n",
                           programmed ? "program" : "erase",
                           address + offset + i, expected, test->rx[i]);
                return -RT_EIO;
            }
        }
    }
    return RT_EOK;
}

static rt_err_t spi_test_rw(struct spi_test_context *test, rt_uint32_t address)
{
    rt_uint8_t command[4];
    rt_uint32_t i;
    rt_err_t err, disable_err;

    err = spi_test_wait_ready(test, 5000);
    if (err)
    {
        return err;
    }
    err = spi_test_write_latch(test, RT_TRUE);
    if (err)
    {
        goto disable;
    }
    spi_test_address(command, NOR_CMD_SECTOR_ERASE, address);
    err = spi_test_send(test, command, sizeof(command));
    if (err)
    {
        goto disable;
    }
    err = spi_test_wait_ready(test, 5000);
    if (err)
    {
        goto disable;
    }
    err = spi_test_verify_sector(test, address, RT_FALSE);
    if (err)
    {
        goto disable;
    }
    rt_kprintf("PASS erase: 4096 bytes verified as 0xff\n");

    err = spi_test_write_latch(test, RT_TRUE);
    if (err)
    {
        goto disable;
    }
    for (i = 0; i < sizeof(test->tx); ++i)
    {
        test->tx[i] = spi_test_pattern(i);
    }
    spi_test_address(command, NOR_CMD_PAGE_PROGRAM, address);
    err = rt_spi_send_then_send(&test->device, command, sizeof(command),
                               test->tx, sizeof(test->tx));
    if (err)
    {
        rt_kprintf("Page program transfer failed: %d\n", (int)err);
        goto disable;
    }
    err = spi_test_wait_ready(test, 1000);
    if (!err)
    {
        err = spi_test_verify_sector(test, address, RT_TRUE);
    }
    if (!err)
    {
        rt_kprintf("PASS program: 256-byte pattern and 3840 erased bytes verified\n");
    }

disable:
    disable_err = spi_test_write_latch(test, RT_FALSE);
    if (disable_err)
    {
        rt_kprintf("Write-disable cleanup failed: %d\n", (int)disable_err);
        if (!err)
        {
            err = disable_err;
        }
    }
    return err;
}

static rt_uint8_t spi_test_stress_pattern(rt_uint32_t offset, rt_uint32_t cycle)
{
    return spi_test_pattern(offset) ^ (rt_uint8_t)(offset >> 8) ^
           spi_test_pattern(cycle);
}

static rt_err_t spi_test_stress_verify(struct spi_test_context *test,
                                       rt_uint32_t address, rt_uint8_t *buffer,
                                       rt_uint32_t cycle, rt_bool_t programmed)
{
    rt_uint8_t command[4], expected;
    rt_uint32_t i;
    rt_err_t err;

    spi_test_address(command, NOR_CMD_READ, address);
    err = rt_spi_send_then_recv(&test->device, command, sizeof(command),
                               buffer, NOR_SECTOR_SIZE);
    if (err) {
        rt_kprintf("Stress %s read failed at 0x%06x: %d\n",
                   programmed ? "program" : "erase", address, (int)err);
        return err;
    }
    for (i = 0; i < NOR_SECTOR_SIZE; ++i) {
        expected = programmed ? spi_test_stress_pattern(i, cycle) : 0xff;
        if (buffer[i] != expected) {
            rt_kprintf("Stress %s mismatch at 0x%06x: expected=0x%02x received=0x%02x\n",
                       programmed ? "program" : "erase",
                       address + i, expected, buffer[i]);
            return -RT_EIO;
        }
    }
    return RT_EOK;
}

static rt_err_t spi_test_stress_cycle(struct spi_test_context *test,
                                      rt_uint32_t address, rt_uint8_t *buffer,
                                      rt_uint32_t cycle)
{
    rt_uint8_t command[4];
    rt_uint32_t offset;
    rt_err_t err;

    err = spi_test_wait_ready(test, 5000);
    if (err)
        return err;
    err = spi_test_write_latch(test, RT_TRUE);
    if (err)
        return err;
    spi_test_address(command, NOR_CMD_SECTOR_ERASE, address);
    err = spi_test_send(test, command, sizeof(command));
    if (err) {
        rt_kprintf("Stress erase failed at 0x%06x: %d\n", address, (int)err);
        return err;
    }
    err = spi_test_wait_ready(test, 5000);
    if (err)
        return err;
    err = spi_test_stress_verify(test, address, buffer, cycle, RT_FALSE);
    if (err)
        return err;

    for (offset = 0; offset < NOR_SECTOR_SIZE; ++offset)
        buffer[offset] = spi_test_stress_pattern(offset, cycle);
    for (offset = 0; offset < NOR_SECTOR_SIZE; offset += NOR_PAGE_SIZE) {
        err = spi_test_write_latch(test, RT_TRUE);
        if (err)
            return err;
        spi_test_address(command, NOR_CMD_PAGE_PROGRAM, address + offset);
        err = rt_spi_send_then_send(&test->device, command, sizeof(command),
                                   buffer + offset, NOR_PAGE_SIZE);
        if (err) {
            rt_kprintf("Stress program failed at 0x%06x: %d\n",
                       address + offset, (int)err);
            return err;
        }
        err = spi_test_wait_ready(test, 1000);
        if (err) {
            rt_kprintf("Stress program wait failed at 0x%06x: %d\n",
                       address + offset, (int)err);
            return err;
        }
    }
    return spi_test_stress_verify(test, address, buffer, cycle, RT_TRUE);
}

static rt_err_t spi_test_stress(struct spi_test_context *test, rt_uint32_t address)
{
    rt_uint8_t *buffer;
    rt_tick_t start, now;
    rt_uint32_t completed = 0, elapsed;
    rt_err_t err = RT_EOK, disable_err;

    buffer = rt_malloc(NOR_SECTOR_SIZE);
    if (!buffer) {
        rt_kprintf("Cannot allocate 4096-byte stress buffer\n");
        return -RT_ENOMEM;
    }
    rt_kprintf("Starting %u-cycle SPI stress test at 0x%06x; SPI bus reserved until exit\n",
               SPI_STRESS_CYCLES, address);
    rt_kprintf("Each cycle: erase 4 KiB, read/verify 4 KiB, program 4 KiB, read/verify 4 KiB\n");
    rt_kprintf("Progress every %u cycles; stop on the first failure\n",
               SPI_STRESS_REPORT_CYCLES);
    start = rt_tick_get();
    while (completed < SPI_STRESS_CYCLES) {
        err = spi_test_stress_cycle(test, address, buffer, completed);
        now = rt_tick_get();
        elapsed = (rt_tick_t)(now - start) / RT_TICK_PER_SECOND;
        if (err) {
            rt_kprintf("Stress FAILED: cycle=%u address=0x%06x elapsed=%u s error=%d\n",
                       completed + 1, address, elapsed, (int)err);
            break;
        }
        ++completed;
        if (completed % SPI_STRESS_REPORT_CYCLES == 0) {
            rt_kprintf("Stress progress: %02u:%02u:%02u cycles=%u/%u failures=0\n",
                       elapsed / 3600, elapsed / 60 % 60, elapsed % 60,
                       completed, SPI_STRESS_CYCLES);
        }
        rt_thread_yield();
    }
    elapsed = (rt_tick_t)(rt_tick_get() - start) / RT_TICK_PER_SECOND;
    rt_kprintf("Stress summary: elapsed=%u s completed_cycles=%u/%u failed_cycles=%u\n",
               elapsed, completed, SPI_STRESS_CYCLES, err ? 1U : 0U);

    disable_err = spi_test_write_latch(test, RT_FALSE);
    if (disable_err) {
        rt_kprintf("Stress write-disable cleanup failed: %d\n", (int)disable_err);
        if (!err)
            err = disable_err;
    }
    rt_free(buffer);
    return err;
}

static rt_err_t spi_test_access(struct spi_test_context *test,
                                enum spi_test_operation operation,
                                rt_uint32_t address, rt_uint32_t length)
{
    rt_uint8_t command[4];
    rt_uint32_t offset, chunk, i;
    rt_err_t err, disable_err;

    err = spi_test_wait_ready(test, 5000);
    if (err)
        return err;
    if (operation != SPI_TEST_READ) {
        rt_kprintf("WARNING: %s 0x%06x..0x%06x; no backup or restore\n",
                   operation == SPI_TEST_WRITE ? "programming 0x55 into" : "erasing",
                   address, address + length - 1);
    }

    /* Reject incompatible existing bits before programming any of the range. */
    if (operation == SPI_TEST_WRITE) {
        for (offset = 0; offset < length; offset += chunk) {
            chunk = length - offset;
            if (chunk > NOR_PAGE_SIZE)
                chunk = NOR_PAGE_SIZE;
            spi_test_address(command, NOR_CMD_READ, address + offset);
            err = rt_spi_send_then_recv(&test->device, command, sizeof(command),
                                       test->rx, chunk);
            if (err)
                goto cleanup;
            for (i = 0; i < chunk; ++i) {
                if ((test->rx[i] & 0x55) != 0x55) {
                    rt_kprintf("Erase required at 0x%06x: current=0x%02x requested=0x55\n",
                               address + offset + i, test->rx[i]);
                    err = -RT_EINVAL;
                    goto cleanup;
                }
            }
        }
        rt_memset(test->tx, 0x55, sizeof(test->tx));
    }

    if (operation != SPI_TEST_READ) {
        for (offset = 0; offset < length; offset += chunk) {
            if (operation == SPI_TEST_ERASE) {
                chunk = NOR_SECTOR_SIZE;
            } else {
                chunk = NOR_PAGE_SIZE - (address + offset) % NOR_PAGE_SIZE;
                if (chunk > length - offset)
                    chunk = length - offset;
            }
            err = spi_test_write_latch(test, RT_TRUE);
            if (err)
                goto cleanup;
            spi_test_address(command, operation == SPI_TEST_ERASE ?
                             NOR_CMD_SECTOR_ERASE : NOR_CMD_PAGE_PROGRAM,
                             address + offset);
            if (operation == SPI_TEST_ERASE)
                err = spi_test_send(test, command, sizeof(command));
            else
                err = rt_spi_send_then_send(&test->device, command, sizeof(command),
                                           test->tx, chunk);
            if (err)
                goto cleanup;
            err = spi_test_wait_ready(test, operation == SPI_TEST_ERASE ? 5000 : 1000);
            if (err)
                goto cleanup;
        }
    }

    for (offset = 0; offset < length; offset += chunk) {
        chunk = length - offset;
        if (chunk > NOR_PAGE_SIZE)
            chunk = NOR_PAGE_SIZE;
        spi_test_address(command, NOR_CMD_READ, address + offset);
        err = rt_spi_send_then_recv(&test->device, command, sizeof(command),
                                   test->rx, chunk);
        if (err)
            goto cleanup;
        for (i = 0; i < chunk; ++i) {
            if (operation == SPI_TEST_READ) {
                if (i % 16 == 0)
                    rt_kprintf("%06x:", address + offset + i);
                rt_kprintf(" %02x", test->rx[i]);
                if (i % 16 == 15 || i + 1 == chunk)
                    rt_kprintf("\n");
            } else if (test->rx[i] != (operation == SPI_TEST_ERASE ? 0xff : 0x55)) {
                rt_kprintf("Verify failed at 0x%06x: expected=%02x received=%02x\n",
                           address + offset + i,
                           operation == SPI_TEST_ERASE ? 0xff : 0x55, test->rx[i]);
                err = -RT_EIO;
                goto cleanup;
            }
        }
    }
cleanup:
    if (err)
        rt_kprintf("Flash access failed: offset=0x%06x error=%d\n", address, (int)err);
    if (operation != SPI_TEST_READ) {
        disable_err = spi_test_write_latch(test, RT_FALSE);
        if (disable_err) {
            rt_kprintf("Write-disable cleanup failed: %d\n", (int)disable_err);
            if (!err)
                err = disable_err;
        }
    }
    if (!err)
        rt_kprintf("%s %u bytes at 0x%06x%s\n",
                   operation == SPI_TEST_READ ? "Read" :
                   operation == SPI_TEST_WRITE ? "Wrote" : "Erased",
                   length, address, operation == SPI_TEST_READ ? "" : "; verified");
    return err;
}

static rt_err_t spi_test_at_rate(struct spi_test_context *test, rt_uint32_t hz,
                                rt_bool_t write_test, rt_bool_t stress,
                                rt_uint32_t address, enum spi_test_operation operation,
                                rt_uint32_t length,
                                rt_uint8_t reference_id[3], rt_bool_t have_reference)
{
    struct rt_spi_configuration config = { 0 };
    rt_uint8_t command = NOR_CMD_JEDEC_ID;
    rt_uint8_t id[3];
    rt_uint32_t capacity;
    rt_err_t err, release_err;

    config.mode = RT_SPI_MSB | RT_SPI_MODE_0;
    config.data_width = 8;
    config.max_hz = hz;
    err = rt_spi_configure(&test->device, &config);
    /* A non-owner defers configuration until take_bus/transfer. */
    if (err && err != -RT_EBUSY)
    {
        rt_kprintf("SPI configure failed: %d\n", (int)err);
        return err;
    }
    /* Keep other bus clients out of the flash's WREN/erase/program sequence. */
    err = rt_spi_take_bus(&test->device);
    if (err)
    {
        rt_kprintf("Cannot acquire/configure SPI bus: %d\n", (int)err);
        return err;
    }
    rt_kprintf("SPI NOR test: requested %u Hz, mode 0, 8 bits\n", hz);
    err = rt_spi_send_then_recv(&test->device, &command, 1, id, sizeof(id));
    if (err)
    {
        rt_kprintf("Read JEDEC ID failed: %d\n", (int)err);
        goto release;
    }
    rt_kprintf("JEDEC ID: %02x %02x %02x\n", id[0], id[1], id[2]);
    if (id[0] == 0 || id[0] == 0xff || id[1] == 0xff ||
        id[2] == 0 || id[2] == 0xff ||
        (have_reference && rt_memcmp(id, reference_id, sizeof(id))))
    {
        rt_kprintf("Invalid/changed JEDEC ID; check flash wiring, CS, pinmux and speed\n");
        err = -RT_EIO;
        goto release;
    }
    if (!have_reference)
    {
        rt_memcpy(reference_id, id, sizeof(id));
    }
    if (write_test || operation != SPI_TEST_NONE)
    {
        /* Restrict destructive tests to standard <=16 MiB, 24-bit NOR parts. */
        if (id[2] < 0x10 || id[2] > 0x18)
        {
            rt_kprintf("Unsupported JEDEC capacity; flash access refused\n");
            err = -RT_EINVAL;
            goto release;
        }
        capacity = 1U << id[2];
        if (length > capacity || address > capacity - length)
        {
            rt_kprintf("Requested range exceeds JEDEC capacity (%u bytes)\n", capacity);
            err = -RT_EINVAL;
            goto release;
        }
        if (operation != SPI_TEST_NONE)
            err = spi_test_access(test, operation, address, length);
        else
            err = stress ? spi_test_stress(test, address) : spi_test_rw(test, address);
    }

release:
    release_err = rt_spi_release_bus(&test->device);
    if (release_err)
    {
        rt_kprintf("SPI bus release failed: %d\n", (int)release_err);
        if (!err)
        {
            err = release_err;
        }
    }
    return err;
}

static int spi_test(int argc, char **argv)
{
    static const rt_uint32_t rates[] =
    {
        812500, 1000000, 1625000, 3250000, 6500000, 13000000, 26000000, 51200000
    };
    struct spi_test_context *test;
    struct rt_spi_bus *bus;
    rt_device_t dev;
    rt_uint8_t reference_id[3] = { 0 };
    rt_uint32_t hz = 1000000, address = 0;
    rt_uint32_t length = NOR_SECTOR_SIZE;
    enum spi_test_operation operation = SPI_TEST_NONE;
    const char *bus_name;
    rt_bool_t write_test = RT_FALSE, sweep = RT_FALSE, stress = RT_FALSE;
    rt_size_t i, count;
    rt_err_t err, detach_err;

    if (argc < 2)
    {
        goto usage;
    }
    bus_name = argv[1];
    if (!rt_strcmp(argv[1], "read") || !rt_strcmp(argv[1], "write") ||
        !rt_strcmp(argv[1], "erase")) {
        if (argc < 3 || argc > 6)
            goto usage;
        operation = !rt_strcmp(argv[1], "read") ? SPI_TEST_READ :
                    !rt_strcmp(argv[1], "write") ? SPI_TEST_WRITE : SPI_TEST_ERASE;
        bus_name = argv[2];
        length = operation == SPI_TEST_ERASE ? NOR_SECTOR_SIZE : NOR_PAGE_SIZE;
        if ((argc >= 4 && spi_test_number(argv[3], 6250, 51200000, &hz)) ||
            (argc >= 5 && spi_test_number(argv[4], 0, 0xffffff, &address)) ||
            (argc >= 6 && spi_test_number(argv[5], 1, 0x1000000, &length)))
            return -RT_EINVAL;
        if (operation == SPI_TEST_ERASE &&
            (address % NOR_SECTOR_SIZE || length % NOR_SECTOR_SIZE)) {
            rt_kprintf("Erase offset and length must be 4096-byte aligned\n");
            return -RT_EINVAL;
        }
    } else if (argc >= 3 && (!rt_strcmp(argv[2], "rw") || !rt_strcmp(argv[2], "sweep") ||
                     !rt_strcmp(argv[2], "stress"))) {
        write_test = RT_TRUE;
        sweep = !rt_strcmp(argv[2], "sweep");
        stress = !rt_strcmp(argv[2], "stress");
        if (argc < 4 || argc > (sweep ? 4 : 5))
        {
            goto usage;
        }
        if (spi_test_number(argv[3], 0, 0xffffff, &address) ||
            (!sweep && argc == 5 && spi_test_number(argv[4], 6250, 51200000, &hz)))
        {
            return -RT_EINVAL;
        }
        if (address % NOR_SECTOR_SIZE)
        {
            rt_kprintf("Scratch address must be 4096-byte aligned\n");
            return -RT_EINVAL;
        }
    }
    else if (argc > 3 ||
             (argc == 3 && spi_test_number(argv[2], 6250, 51200000, &hz)))
    {
        goto usage;
    }
    dev = rt_device_find(bus_name);
    if (!dev || dev->type != RT_Device_Class_SPIBUS)
    {
        rt_kprintf("SPI bus '%s' not found; enable its driver and DTS node/pinctrl\n",
                   bus_name);
        return -RT_EINVAL;
    }
    if (rt_device_find(SPI_TEST_DEVICE_NAME))
    {
        rt_kprintf("Device '%s' already exists; another test may be running\n",
                   SPI_TEST_DEVICE_NAME);
        return -RT_EBUSY;
    }
    test = rt_calloc(1, sizeof(*test));
    if (!test)
    {
        rt_kprintf("Cannot allocate SPI test buffers\n");
        return -RT_ENOMEM;
    }
    bus = (struct rt_spi_bus *)dev;
    err = rt_mutex_take(&bus->lock, RT_WAITING_FOREVER);
    if (err)
    {
        rt_kprintf("Cannot lock SPI bus: %d\n", (int)err);
        rt_free(test);
        return err;
    }
    err = rt_spi_bus_attach_device(&test->device, SPI_TEST_DEVICE_NAME, bus_name, RT_NULL);
    if (err && bus->owner == &test->device)
    {
        bus->owner = RT_NULL;
    }
    rt_mutex_release(&bus->lock);
    if (err)
    {
        rt_kprintf("Cannot attach SPI test device: %d\n", (int)err);
        rt_free(test);
        return err;
    }
    if (write_test)
    {
        rt_kprintf("WARNING: erasing 0x%06x..0x%06x; existing data will NOT be restored\n",
                   address, address + NOR_SECTOR_SIZE - 1);
        rt_kprintf("Requires standard 3-byte NOR, 4 KiB erase and 256-byte pages\n");
        if (stress)
            rt_kprintf("WARNING: this test performs %u erase cycles on the selected sector; check flash endurance\n",
                       SPI_STRESS_CYCLES);
    }
    count = sweep ? sizeof(rates) / sizeof(rates[0]) : 1;
    for (i = 0; i < count; ++i)
    {
        err = spi_test_at_rate(test, sweep ? rates[i] : hz, write_test, stress,
                              address, operation, length, reference_id, i != 0);
        if (err)
        {
            rt_kprintf("SPI NOR TEST FAILED: %d\n", (int)err);
            break;
        }
    }

    detach_err = rt_mutex_take(&bus->lock, RT_WAITING_FOREVER);
    if (!detach_err)
    {
        detach_err = rt_spi_bus_detach_device(&test->device);
        rt_mutex_release(&bus->lock);
    }
    if (detach_err)
    {
        rt_kprintf("SPI test detach failed: %d; retaining registered test device\n",
                   (int)detach_err);
        return detach_err;
    }
    rt_free(test);
    if (!err && operation == SPI_TEST_NONE)
    {
        rt_kprintf("SPI NOR %s PASS\n", stress ? "20000-CYCLE STRESS" :
                   write_test ? (sweep ? "SWEEP" : "ERASE/PROGRAM") :
                   "JEDEC READ");
    }
    return err;

usage:
    rt_kprintf("Usage:\n");
    rt_kprintf("  spi_test read <bus> [hz] [offset] [length]  Hex dump (defaults: 1000000, 0, 256)\n");
    rt_kprintf("  spi_test write <bus> [hz] [offset] [length] Program 0x55, no erase; verify (same defaults)\n");
    rt_kprintf("  spi_test erase <bus> [hz] [offset] [length] Erase/verify (defaults: 1000000, 0, 4096)\n");
    rt_kprintf("Erase offset/length must be 4 KiB aligned; write/erase destroy data\n");
    rt_kprintf("  spi_test <bus> [hz]                  Read JEDEC ID only (default 1 MHz)\n");
    rt_kprintf("  spi_test <bus> rw <address> [hz]     Erase/program/verify one 4 KiB sector\n");
    rt_kprintf("  spi_test <bus> sweep <address>       Repeat destructive test at 8 rates\n");
    rt_kprintf("  spi_test <bus> stress <address> [hz] %u-cycle 4 KiB erase/read/write/verify test\n",
               SPI_STRESS_CYCLES);
    rt_kprintf("Examples: spi_test spi0; spi_test spi0 rw 0; spi_test spi0 sweep 0\n");
    rt_kprintf("rw/sweep/stress DESTROY the selected sector; no backup or restore is performed\n");
    return -RT_EINVAL;
}
MSH_CMD_EXPORT(spi_test, SPI NOR JEDEC read or destructive rw/sweep/stress test);

#endif
