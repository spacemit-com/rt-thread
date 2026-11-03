/*
 * SOEM EtherCAT cyclic test for RT-Thread / RT-Smart.
 *
 * Adapted from upstream SOEM ec_sample startup ordering:
 *   - one target slave at position 0 (vendor 0x00000009, product 0x26483052)
 *   - default PDO mapping
 *   - when output PDO exists: LED pattern once per second
 *   - when input PDO exists: capture first input byte every cycle
 *   - if output PDO is not mapped: safely run input-only
 *   - 1 ms cyclic task; no Distributed Clocks (free-run / normal PDO mode)
 *
 * The command is:
 *   ek1100_demo <test_seconds>
 *
 * Cyclic-loop printing is intentionally disabled by default.
 */

#include <rtthread.h>
#include <rtdevice.h>
#ifdef RT_USING_FINSH
#include <finsh.h>
#endif

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

#include "soem/soem.h"
#include "osal.h"

/* ---------------- User configuration ---------------- */

#ifndef SOEM_DEMO_IFNAME
#define SOEM_DEMO_IFNAME              "eqos0"
#endif

/* Fixed 1 ms cycle requested for this SOEM test. */
#ifndef SOEM_DEMO_CYCLE_NS
#define SOEM_DEMO_CYCLE_NS            1000000UL
#endif

#ifndef SOEM_DEMO_RX_TIMEOUT_US
#define SOEM_DEMO_RX_TIMEOUT_US       1000
#endif

#ifndef SOEM_DEMO_WARMUP_SECONDS
#define SOEM_DEMO_WARMUP_SECONDS      10
#endif

#ifndef SOEM_DEMO_IO_MAP_SIZE
#define SOEM_DEMO_IO_MAP_SIZE         4096
#endif

#ifndef SOEM_DEMO_THREAD_STACK
#define SOEM_DEMO_THREAD_STACK        16384
#endif

#ifndef SOEM_DEMO_THREAD_PRIORITY
#define SOEM_DEMO_THREAD_PRIORITY     2
#endif

#ifndef SOEM_DEMO_DEBUG
#define SOEM_DEMO_DEBUG               0
#endif

#if SOEM_DEMO_DEBUG
#define SOEM_DEMO_LOG(...)            rt_kprintf(__VA_ARGS__)
#else
#define SOEM_DEMO_LOG(...)            do { } while (0)
#endif

#define SOEM_DEMO_NSEC_PER_SEC        1000000000ULL
#define SOEM_DEMO_TEST_MAX_SECONDS    86400UL

/* IgH demo's BusCouplerPos / Beckhoff_EK1100 identity. */
#define SOEM_DEMO_VENDOR_ID           0x00000009UL
#define SOEM_DEMO_PRODUCT_CODE        0x26483052UL

typedef struct
{
    uint64_t period_min_ns;
    uint64_t period_max_ns;
    uint64_t jitter_max_ns;
    uint64_t latency_min_ns;
    uint64_t latency_max_ns;
    uint64_t exec_min_ns;
    uint64_t exec_max_ns;
    uint64_t timing_samples;

    int wkc_min;
    int wkc_max;
    uint64_t wkc_bad_cycles;
    uint64_t cycles;
    uint8_t last_switch;
    rt_bool_t has_output;
    rt_bool_t has_input;
} soem_demo_stats_t;

/* Keep the large SOEM context and IOmap out of the RT thread stack. */
static ecx_contextt g_soem_context;
static uint8_t g_soem_iomap[SOEM_DEMO_IO_MAP_SIZE];
#ifdef RT_USING_FINSH
static struct rt_semaphore g_soem_done_sem;
static rt_bool_t g_soem_sem_ready;
static volatile rt_bool_t g_soem_running;
#endif

static void soem_demo_add_ns(ec_timet *t, uint64_t ns)
{
    uint64_t nsec;

    nsec = (uint64_t)t->tv_nsec + (ns % SOEM_DEMO_NSEC_PER_SEC);
    t->tv_sec += (time_t)(ns / SOEM_DEMO_NSEC_PER_SEC);
    if (nsec >= SOEM_DEMO_NSEC_PER_SEC)
    {
        t->tv_sec++;
        nsec -= SOEM_DEMO_NSEC_PER_SEC;
    }
    t->tv_nsec = (long)nsec;
}

static int64_t soem_demo_diff_ns(const ec_timet *start, const ec_timet *end)
{
    return ((int64_t)end->tv_sec - (int64_t)start->tv_sec) *
               (int64_t)SOEM_DEMO_NSEC_PER_SEC +
           ((int64_t)end->tv_nsec - (int64_t)start->tv_nsec);
}

static uint64_t soem_demo_abs_i64(int64_t value)
{
    return (value < 0) ? (uint64_t)(-value) : (uint64_t)value;
}

static void soem_demo_update_minmax(uint64_t value,
                                    uint64_t *minimum,
                                    uint64_t *maximum)
{
    if (value < *minimum)
    {
        *minimum = value;
    }
    if (value > *maximum)
    {
        *maximum = value;
    }
}

static void soem_demo_print_stats(const soem_demo_stats_t *stats,
                                  uint32_t requested_seconds,
                                  uint32_t expected_wkc,
                                  uint32_t warmup_seconds)
{
    rt_kprintf("\n========== SOEM EtherCAT test result ==========\n");
    rt_kprintf("Interface       : %s\n", SOEM_DEMO_IFNAME);
    rt_kprintf("Mode            : Free-run (DC disabled)\n");
    rt_kprintf("Cycle           : %u us\n",
               (unsigned int)(SOEM_DEMO_CYCLE_NS / 1000UL));
    rt_kprintf("Requested time  : %u s\n", requested_seconds);
    rt_kprintf("Completed cycles: %llu\n", (unsigned long long)stats->cycles);
    rt_kprintf("Warmup          : %u s\n", warmup_seconds);
    rt_kprintf("Expected WKC    : %u\n", expected_wkc);
    rt_kprintf("WKC min / max   : %d / %d\n", stats->wkc_min, stats->wkc_max);
    rt_kprintf("WKC bad cycles  : %llu\n",
               (unsigned long long)stats->wkc_bad_cycles);

    if (stats->timing_samples != 0)
    {
        rt_kprintf("Timing samples  : %llu\n",
                   (unsigned long long)stats->timing_samples);
        rt_kprintf("Period min / max: %llu / %llu us\n",
                   (unsigned long long)(stats->period_min_ns / 1000ULL),
                   (unsigned long long)(stats->period_max_ns / 1000ULL));
        rt_kprintf("Max period jitter: %llu ns\n",
                   (unsigned long long)stats->jitter_max_ns);
        rt_kprintf("Latency min / max: %llu / %llu us\n",
                   (unsigned long long)(stats->latency_min_ns / 1000ULL),
                   (unsigned long long)(stats->latency_max_ns / 1000ULL));
        rt_kprintf("Exec min / max  : %llu / %llu us\n",
                   (unsigned long long)(stats->exec_min_ns / 1000ULL),
                   (unsigned long long)(stats->exec_max_ns / 1000ULL));
    }
    else
    {
        rt_kprintf("Timing samples  : 0 (test shorter than warmup)\n");
    }

    if (stats->has_input)
        rt_kprintf("Last input byte : 0x%02X\n", stats->last_switch);
    rt_kprintf("LED output      : %s\n", stats->has_output ? "enabled (byte 0)" : "not mapped");
    rt_kprintf("===============================================\n");
}

/*
 * One SOEM process-data exchange. SOEM's API sends the previously prepared
 * output image and then receives the current input image.
 */
static int soem_demo_exchange(ecx_contextt *context)
{
    (void)ecx_send_processdata(context);
    return ecx_receive_processdata(context, SOEM_DEMO_RX_TIMEOUT_US);
}

/* Read physical ESC state; don't infer success from SOEM's cached state. */
static int soem_demo_read_esc_state(ecx_contextt *context, ec_slavet *slave,
                                    uint16 *al_state, uint16 *al_code)
{
    uint16 raw_state = 0;
    uint16 raw_code = 0;
    int swkc, cwkc;

    swkc = ecx_FPRD(&context->port, slave->configadr, ECT_REG_ALSTAT,
                    sizeof(raw_state), &raw_state, EC_TIMEOUTRET3);
    cwkc = ecx_FPRD(&context->port, slave->configadr, ECT_REG_ALSTATCODE,
                    sizeof(raw_code), &raw_code, EC_TIMEOUTRET3);
    if (swkc <= 0 || cwkc <= 0)
        return -1;

    *al_state = etohs(raw_state);
    *al_code = etohs(raw_code);
    return 0;
}

/* Keep the test core compiled even when the FinSH command is unavailable. */
#if !defined(RT_USING_FINSH) && defined(__GNUC__)
#define SOEM_DEMO_UNUSED __attribute__((unused))
#else
#define SOEM_DEMO_UNUSED
#endif

static int SOEM_DEMO_UNUSED soem_demo_run(uint32_t test_seconds)
{
    ecx_contextt *context = &g_soem_context;
    ec_slavet *slave;
    ec_groupt *group;
    soem_demo_stats_t stats;
    ec_timet deadline, cycle_start, cycle_end, previous_start;
    uint64_t cycle_ns = (uint64_t)SOEM_DEMO_CYCLE_NS;
    uint64_t cycles_per_second, total_cycles, warmup_cycles;
    uint64_t cycle;
    uint32_t expected_wkc;
    uint32_t bit_index = 0;
    uint32_t i;
    int slave_count, map_size, wkc, state, write_wkc;
    int ret = -1;
    uint16 al_state = 0, al_code = 0;
    rt_bool_t nic_open = RT_FALSE;
    rt_bool_t have_output, have_input, have_previous_start = RT_FALSE;
    rt_bool_t op_reached = RT_FALSE;

    memset(&stats, 0, sizeof(stats));
    stats.period_min_ns = UINT64_MAX;
    stats.latency_min_ns = UINT64_MAX;
    stats.exec_min_ns = UINT64_MAX;
    stats.wkc_min = INT_MAX;
    stats.wkc_max = INT_MIN;
    memset(context, 0, sizeof(*context));
    memset(g_soem_iomap, 0, sizeof(g_soem_iomap));

    if (cycle_ns == 0 || SOEM_DEMO_NSEC_PER_SEC % cycle_ns != 0)
    {
        rt_kprintf("SOEM: invalid cycle configuration\n");
        goto cleanup;
    }
    cycles_per_second = SOEM_DEMO_NSEC_PER_SEC / cycle_ns;
    total_cycles = (uint64_t)test_seconds * cycles_per_second;
    warmup_cycles = (test_seconds > SOEM_DEMO_WARMUP_SECONDS) ?
                    ((uint64_t)SOEM_DEMO_WARMUP_SECONDS * cycles_per_second) : 0;

    rt_kprintf("SOEM: opening %s, cycle=%llu us, duration=%u s (DC off)\n",
               SOEM_DEMO_IFNAME, (unsigned long long)(cycle_ns / 1000ULL),
               (unsigned int)test_seconds);

    if (!ecx_init(context, SOEM_DEMO_IFNAME))
    {
        rt_kprintf("SOEM: cannot open interface\n");
        goto cleanup;
    }
    nic_open = RT_TRUE;

    slave_count = ecx_config_init(context);
    if (slave_count <= 0)
    {
        rt_kprintf("SOEM: no EtherCAT slaves found\n");
        goto cleanup;
    }
    rt_kprintf("SOEM: found %d slave(s)\n", slave_count);
    slave = &context->slavelist[1];

    /* An EEPROM read that failed during config_init must not be mistaken
       for a different product. Confirm directly, but don't mask config errors. */
    {
        uint32 vendor = slave->eep_man;
        uint32 product = slave->eep_id;
        if (vendor != SOEM_DEMO_VENDOR_ID || product != SOEM_DEMO_PRODUCT_CODE)
        {
            rt_kprintf("SOEM: cached ID %08X/%08X; checking EEPROM\n",
                       (unsigned int)vendor, (unsigned int)product);
            vendor = etohl(ecx_readeeprom(context, 1, ECT_SII_MANUF, EC_TIMEOUTEEP));
            product = etohl(ecx_readeeprom(context, 1, ECT_SII_ID, EC_TIMEOUTEEP));
            rt_kprintf("SOEM: EEPROM ID %08X/%08X\n",
                       (unsigned int)vendor, (unsigned int)product);
        }
        if (vendor != SOEM_DEMO_VENDOR_ID || product != SOEM_DEMO_PRODUCT_CODE)
        {
            rt_kprintf("SOEM: identity mismatch (expected %08X/%08X)\n",
                       (unsigned int)SOEM_DEMO_VENDOR_ID,
                       (unsigned int)SOEM_DEMO_PRODUCT_CODE);
            goto cleanup;
        }
    }

    map_size = ecx_config_map_group(context, g_soem_iomap, 0);
    if (map_size <= 0 || map_size > (int)sizeof(g_soem_iomap))
    {
        rt_kprintf("SOEM: invalid IOmap length %d\n", map_size);
        goto cleanup;
    }
    slave = &context->slavelist[1];
    have_output = (slave->outputs != RT_NULL && slave->Obytes > 0);
    have_input = (slave->inputs != RT_NULL && slave->Ibytes > 0);
    stats.has_output = have_output;
    stats.has_input = have_input;
    rt_kprintf("SOEM: mapped O=%u I=%u (IOmap=%d)\n",
               (unsigned int)slave->Obytes, (unsigned int)slave->Ibytes,
               map_size);
    if (!have_output && !have_input)
    {
        rt_kprintf("SOEM: no usable PDO image\n");
        goto cleanup;
    }
    group = &context->grouplist[0];
    expected_wkc = (uint32_t)(group->outputsWKC * 2 + group->inputsWKC);
    if (expected_wkc == 0)
    {
        rt_kprintf("SOEM: expected WKC is zero\n");
        goto cleanup;
    }

    /* Official ec_sample starts process data BEFORE requesting OP.
       Do not rely solely on ecx_statecheck(), since on this RT-Smart
       port its cached result has disagreed with direct ESC FPRD. */
    if (soem_demo_read_esc_state(context, slave, &al_state, &al_code) == 0)
        rt_kprintf("SOEM: after mapping ESC AL=0x%04X code=0x%04X\n",
                   (unsigned int)al_state, (unsigned int)al_code);
    else
        rt_kprintf("SOEM: warning: ESC AL state read failed\n");

    if (have_output)
        slave->outputs[0] = 0;

    rt_kprintf("SOEM: priming process data for 1000 ms before OP\n");
    osal_get_monotonic_time(&deadline);
    for (i = 0; i < (uint32_t)cycles_per_second; i++)
    {
        soem_demo_add_ns(&deadline, cycle_ns);
        if (osal_monotonic_sleep(&deadline) != 0)
        {
            rt_kprintf("SOEM: timer sleep failed during pre-OP priming\n");
            goto cleanup;
        }
        (void)soem_demo_exchange(context);
    }

    if (soem_demo_read_esc_state(context, slave, &al_state, &al_code) == 0)
        rt_kprintf("SOEM: before OP ESC AL=0x%04X code=0x%04X\n",
                   (unsigned int)al_state, (unsigned int)al_code);

    /* One physical slave: use addressed write and monitor physical state.
       This avoids a misleading cached slavelist[0] aggregate state. */
    slave->state = EC_STATE_OPERATIONAL;
    write_wkc = ecx_writestate(context, 1);
    rt_kprintf("SOEM: request OP WKC=%d\n", write_wkc);
    if (write_wkc <= 0)
        goto op_failed;

    /* Continue process data while waiting for OP; do not block for long
       inside ecx_statecheck() without exchanging PDO frames. */
    for (i = 0; i < 2000U; i++)
    {
        soem_demo_add_ns(&deadline, cycle_ns);
        if (osal_monotonic_sleep(&deadline) != 0)
        {
            rt_kprintf("SOEM: timer sleep failed while entering OP\n");
            goto cleanup;
        }
        (void)soem_demo_exchange(context);
        if (soem_demo_read_esc_state(context, slave, &al_state, &al_code) == 0)
        {
            if ((al_state & 0x000fU) == EC_STATE_OPERATIONAL)
            {
                op_reached = RT_TRUE;
                break;
            }
            if (al_state & EC_STATE_ERROR)
                break;
        }
    }
    if (!op_reached)
    {
op_failed:
        (void)ecx_readstate(context);
        rt_kprintf("SOEM: OP failed; cached=0x%04X code=0x%04X, "
                   "ESC=0x%04X code=0x%04X\n",
                   (unsigned int)slave->state,
                   (unsigned int)slave->ALstatuscode,
                   (unsigned int)al_state, (unsigned int)al_code);
        goto cleanup;
    }
    rt_kprintf("SOEM: entered OP; starting %u s cyclic test\n",
               (unsigned int)test_seconds);

    /* Begin measured run on a fresh absolute time baseline. */
    osal_get_monotonic_time(&deadline);
    for (cycle = 0; cycle < total_cycles; cycle++)
    {
        int64_t delta;
        uint64_t period_ns, latency_ns, exec_ns, jitter_ns;
        soem_demo_add_ns(&deadline, cycle_ns);
        if (osal_monotonic_sleep(&deadline) != 0)
        {
            rt_kprintf("SOEM: sleep failed at cycle %llu\n",
                       (unsigned long long)cycle);
            break;
        }
        osal_get_monotonic_time(&cycle_start);

        if (have_previous_start && cycle >= warmup_cycles)
        {
            delta = soem_demo_diff_ns(&previous_start, &cycle_start);
            period_ns = delta > 0 ? (uint64_t)delta : 0;
            jitter_ns = soem_demo_abs_i64(delta - (int64_t)cycle_ns);
            soem_demo_update_minmax(period_ns,
                                    &stats.period_min_ns, &stats.period_max_ns);
            if (jitter_ns > stats.jitter_max_ns)
                stats.jitter_max_ns = jitter_ns;
        }
        delta = soem_demo_diff_ns(&deadline, &cycle_start);
        latency_ns = delta > 0 ? (uint64_t)delta : 0;

        wkc = soem_demo_exchange(context);
        if (wkc < stats.wkc_min) stats.wkc_min = wkc;
        if (wkc > stats.wkc_max) stats.wkc_max = wkc;
        if (wkc != (int)expected_wkc) stats.wkc_bad_cycles++;

        if (cycle && (cycle % cycles_per_second) == 0)
            bit_index = (bit_index + 1U) & 7U;
        if (have_output) slave->outputs[0] = (uint8)(1U << bit_index);
        if (have_input) stats.last_switch = slave->inputs[0];

        osal_get_monotonic_time(&cycle_end);
        delta = soem_demo_diff_ns(&cycle_start, &cycle_end);
        exec_ns = delta > 0 ? (uint64_t)delta : 0;
        if (cycle >= warmup_cycles)
        {
            soem_demo_update_minmax(latency_ns,
                                    &stats.latency_min_ns, &stats.latency_max_ns);
            soem_demo_update_minmax(exec_ns,
                                    &stats.exec_min_ns, &stats.exec_max_ns);
            stats.timing_samples++;
        }
        previous_start = cycle_start;
        have_previous_start = RT_TRUE;
        stats.cycles++;
    }
    if (stats.cycles == total_cycles)
        ret = 0;
    rt_kprintf("SOEM: cyclic test %s\n", ret == 0 ? "completed" : "stopped early");
    soem_demo_print_stats(&stats, test_seconds, expected_wkc,
                          (uint32_t)(warmup_cycles / cycles_per_second));

cleanup:
    if (nic_open)
    {
        context->slavelist[0].state = EC_STATE_INIT;
        (void)ecx_writestate(context, 0);
        ecx_close(context);
    }
    return ret;
}

#ifdef RT_USING_FINSH
static void soem_demo_thread_entry(void *parameter)
{
    uint32_t test_seconds = (uint32_t)(rt_ubase_t)parameter;

    (void)soem_demo_run(test_seconds);

    g_soem_running = RT_FALSE;
    (void)rt_sem_release(&g_soem_done_sem);
}

/*
 * MSH command:
 *   ek1100_demo 60
 *
 * The shell waits for completion while the cyclic work runs in a dedicated
 * higher-priority thread. No printing is performed in the cyclic loop.
 */
static int ek1100_demo_cmd(int argc, char **argv)
{
    char *end;
    unsigned long seconds;
    rt_thread_t thread;

    if (argc != 2)
    {
        rt_kprintf("Usage: ek1100_demo <test_seconds>\n");
        rt_kprintf("Example: ek1100_demo 60\n");
        return -RT_EINVAL;
    }

    seconds = strtoul(argv[1], &end, 10);
    if ((end == argv[1]) || (*end != '\0') ||
        (seconds == 0UL) || (seconds > SOEM_DEMO_TEST_MAX_SECONDS))
    {
        rt_kprintf("Invalid duration. Range: 1..%lu seconds\n",
                   SOEM_DEMO_TEST_MAX_SECONDS);
        return -RT_EINVAL;
    }

    if (g_soem_running)
    {
        rt_kprintf("SOEM test is already running\n");
        return -RT_EBUSY;
    }

    if (!g_soem_sem_ready)
    {
        if (rt_sem_init(&g_soem_done_sem, "soem_done", 0,
                        RT_IPC_FLAG_PRIO) != RT_EOK)
        {
            rt_kprintf("SOEM: cannot initialize completion semaphore\n");
            return -RT_ERROR;
        }
        g_soem_sem_ready = RT_TRUE;
    }

    g_soem_running = RT_TRUE;

    thread = rt_thread_create("soem_ecat",
                              soem_demo_thread_entry,
                              (void *)(rt_ubase_t)seconds,
                              SOEM_DEMO_THREAD_STACK,
                              SOEM_DEMO_THREAD_PRIORITY,
                              10);
    if (thread == RT_NULL)
    {
        g_soem_running = RT_FALSE;
        rt_kprintf("SOEM: cannot create cyclic thread\n");
        return -RT_ERROR;
    }

    if (rt_thread_startup(thread) != RT_EOK)
    {
        g_soem_running = RT_FALSE;
        (void)rt_thread_delete(thread);
        rt_kprintf("SOEM: cannot start cyclic thread\n");
        return -RT_ERROR;
    }

    (void)rt_sem_take(&g_soem_done_sem, RT_WAITING_FOREVER);
    return 0;
}

MSH_CMD_EXPORT_ALIAS(ek1100_demo_cmd, ek1100_demo, run EK1100 EtherCAT cyclic test);
#endif /* RT_USING_FINSH */
