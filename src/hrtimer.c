/* SPDX-License-Identifier: Apache-2.0 */
#include <rthw.h>
#include <rtthread.h>

#define DBG_TAG "hrtimer"
#define DBG_LVL DBG_ERROR
#include <rtdbg.h>

#include "rt_hrtimer_internal.h"

#ifdef RT_USING_SMP
#include <smp_call.h>
#endif

#define HRTIMER_EARLY_FIRE_NS       1000U
#define HRTIMER_SCORE_DECAY_HALF_US 1024U
#define HRTIMER_SCORE_DECAY_ZERO_US 2048U
#define HRTIMER_SCORE_EWMA_SHIFT    3U

/* DECAY_ZERO_US is twice DECAY_HALF_US; EWMA_SHIFT must be in [1, 63]. */
typedef char hrtimer_score_params_valid[
    (HRTIMER_SCORE_DECAY_HALF_US > 0U &&
     HRTIMER_SCORE_DECAY_ZERO_US == HRTIMER_SCORE_DECAY_HALF_US * 2ULL &&
     HRTIMER_SCORE_EWMA_SHIFT > 0U && HRTIMER_SCORE_EWMA_SHIFT < 64U) ? 1 : -1];

struct hrtimer_waiter
{
    rt_list_t node;
    struct rt_hrtimer *timer;
    struct rt_completion done;
    rt_bool_t linked;
};

struct rt_hrtimer_cpu_base
{
    rt_spinlock_t lock;
    rt_list_t queue;
    rt_list_t event_registry;
    rt_list_t waiters;
    rt_uint64_t next_deadline;
    rt_atomic_t lateness_score_ns;
    rt_uint64_t min_latency_ns;
    rt_uint64_t max_latency_ns;
    rt_uint64_t last_score_time;
    rt_uint32_t queued_count;
    struct rt_hrtimer *running;
    rt_bool_t in_event;
    struct rt_hrtimer_event *active_event;
#ifdef RT_USING_SMP
    struct rt_smp_call_req rearm_req;
    rt_bool_t req_busy;
#endif
};

static struct rt_hrtimer_cpu_base _cpu_base[RT_CPUS_NR];
static rt_bool_t _core_ready;


static rt_uint32_t _owner(struct rt_hrtimer *timer)
{
    return __atomic_load_n(&timer->owner_cpu, __ATOMIC_ACQUIRE);
}

static void _set_owner(struct rt_hrtimer *timer, rt_uint32_t cpu)
{
    __atomic_store_n(&timer->owner_cpu, cpu, __ATOMIC_RELEASE);
}

/* All owner changes hold both bases in CPU-number order. */
struct hrtimer_locks
{
    rt_uint32_t first, second;
    rt_base_t first_level, second_level;
};

static void _lock_pair(rt_uint32_t a, rt_uint32_t b,
                       struct hrtimer_locks *locks)
{
    locks->first = a < b ? a : b;
    locks->second = a < b ? b : a;
    locks->first_level = rt_spin_lock_irqsave(&_cpu_base[locks->first].lock);
    /* Unused when both CPUs are the same; keep it defined for _unlock_pair. */
    locks->second_level = locks->first_level;
    if (a != b)
        locks->second_level = rt_spin_lock_irqsave(&_cpu_base[locks->second].lock);
}

static void _unlock_pair(struct hrtimer_locks *locks)
{
    if (locks->first != locks->second)
        rt_spin_unlock_irqrestore(&_cpu_base[locks->second].lock,
                                  locks->second_level);
    rt_spin_unlock_irqrestore(&_cpu_base[locks->first].lock,
                              locks->first_level);
}

static struct rt_hrtimer_cpu_base *_lock_owner(struct rt_hrtimer *timer,
                                               rt_base_t *level)
{
    rt_uint32_t cpu;
    struct rt_hrtimer_cpu_base *base;

    for (;;)
    {
        cpu = _owner(timer);
        if (cpu >= RT_CPUS_NR)
            return RT_NULL;
        base = &_cpu_base[cpu];
        *level = rt_spin_lock_irqsave(&base->lock);
        if (_owner(timer) == cpu)
            return base;
        rt_spin_unlock_irqrestore(&base->lock, *level);
    }
}

/* Provider failure is a local fail-stop, not an AMP-wide shutdown. */
static void _hrtimer_fatal(rt_err_t err)
{
    rt_hw_local_irq_disable();
    rt_kprintf("hrtimer: fatal cpu%u error %d\n",
               (unsigned int)rt_hw_cpu_id(), err);
    for (;;)
        rt_hw_cpu_relax();
}

static struct hrtimer_waiter *_find_waiter(struct rt_hrtimer_cpu_base *base,
                                           struct rt_hrtimer *timer)
{
    struct hrtimer_waiter *waiter;

    rt_list_for_each_entry(waiter, &base->waiters, node)
    {
        if (waiter->timer == timer)
            return waiter;
    }
    return RT_NULL;
}

/* Caller holds the old owner lock until completion_done has returned. */
static void _finish_timer(struct rt_hrtimer_cpu_base *base,
                          struct rt_hrtimer *timer)
{
    struct hrtimer_waiter *waiter = _find_waiter(base, timer);

    timer->state = RT_HRTIMER_STATE_INACTIVE;
    if (waiter)
    {
        rt_list_remove(&waiter->node);
        waiter->linked = RT_FALSE;
        rt_completion_done(&waiter->done);
    }
}

static rt_bool_t _before(rt_uint64_t a, rt_uint64_t b)
{
    return (rt_int64_t)(a - b) < 0;
}

static struct rt_hrtimer *first_timer(struct rt_hrtimer_cpu_base *base)
{
    return rt_list_isempty(&base->queue) ? RT_NULL :
           rt_list_first_entry(&base->queue, struct rt_hrtimer, node);
}

static void insert_timer(struct rt_hrtimer_cpu_base *base,
                         struct rt_hrtimer *timer)
{
    struct rt_hrtimer *iter;

    rt_list_for_each_entry(iter, &base->queue, node)
    {
        if (_before(timer->expires, iter->expires))
            break;
    }
    rt_list_insert_before(&iter->node, &timer->node);
    timer->state = RT_HRTIMER_STATE_QUEUED;
    base->queued_count++;
}

static void _queued_dec(struct rt_hrtimer_cpu_base *base)
{
    RT_ASSERT(base->queued_count > 0);

    base->queued_count--;
}

static rt_err_t _counter_to_ns(struct rt_hrtimer_event *event,
                               rt_uint64_t counter, rt_uint64_t *ns);

static rt_uint64_t _ewma_lateness(rt_uint64_t score, rt_uint64_t lateness)
{
    rt_uint64_t old_q = score >> HRTIMER_SCORE_EWMA_SHIFT;
    rt_uint64_t old_r = score & ((1ULL << HRTIMER_SCORE_EWMA_SHIFT) - 1);
    rt_uint64_t sample_q = lateness >> HRTIMER_SCORE_EWMA_SHIFT;
    rt_uint64_t sample_r = lateness & ((1ULL << HRTIMER_SCORE_EWMA_SHIFT) - 1);
    rt_uint64_t weight = (1ULL << HRTIMER_SCORE_EWMA_SHIFT) - 1;
    rt_uint64_t weighted;

    if (old_q > (UINT64_MAX - sample_q) / weight)
        return UINT64_MAX;
    weighted = old_q * weight + sample_q;
    if (weighted > UINT64_MAX -
        ((old_r * weight + sample_r) >> HRTIMER_SCORE_EWMA_SHIFT))
        return UINT64_MAX;
    weighted += (old_r * weight + sample_r) >> HRTIMER_SCORE_EWMA_SHIFT;
    return weighted;
}

static rt_uint64_t _score_effective(struct rt_hrtimer_cpu_base *base,
                                    rt_uint64_t now)
{
    rt_uint64_t score = (rt_uint64_t)rt_atomic_load(&base->lateness_score_ns);
    rt_uint64_t age_cnt;
    rt_uint64_t age_ns;
    rt_uint64_t age_us;
    rt_uint64_t whole;
    rt_uint64_t remainder;

    if (!score || !base->last_score_time ||
        !_before(base->last_score_time, now))
        return score;
    age_cnt = now - base->last_score_time;
    if (!base->active_event ||
        _counter_to_ns(base->active_event, age_cnt, &age_ns) != RT_EOK)
        return score;
    age_us = age_ns / 1000ULL;
    if (age_us >= HRTIMER_SCORE_DECAY_ZERO_US)
        return 0;
    whole = score / HRTIMER_SCORE_DECAY_ZERO_US;
    remainder = score % HRTIMER_SCORE_DECAY_ZERO_US;
    age_us = HRTIMER_SCORE_DECAY_ZERO_US - age_us;
    return base->queued_count + (whole * age_us + remainder * age_us /
           HRTIMER_SCORE_DECAY_ZERO_US);
}

struct hrtimer_score_snapshot
{
    rt_uint64_t score;
    rt_uint64_t last_score_time;
    rt_uint64_t rate;
    struct rt_hrtimer_conversion counter;
    rt_bool_t has_event;
    rt_uint32_t queued_count;
};

static rt_uint64_t _score_effective_snapshot(
    const struct hrtimer_score_snapshot *snapshot, rt_uint64_t now)
{
    rt_uint64_t age_cnt;
    rt_uint64_t age_ns;
    rt_uint64_t age_us;
    rt_uint64_t whole;
    rt_uint64_t remainder;

    if (!snapshot->score || !snapshot->last_score_time ||
        !_before(snapshot->last_score_time, now))
        return snapshot->score;
    age_cnt = now - snapshot->last_score_time;
    if (!snapshot->has_event || !snapshot->rate ||
        age_cnt > snapshot->counter.max)
        return snapshot->score;
    age_ns = age_cnt * snapshot->counter.mult;
    age_ns >>= snapshot->counter.shift;
    age_us = age_ns / 1000ULL;
    if (age_us >= HRTIMER_SCORE_DECAY_ZERO_US)
        return 0;
    whole = snapshot->score / HRTIMER_SCORE_DECAY_ZERO_US;
    remainder = snapshot->score % HRTIMER_SCORE_DECAY_ZERO_US;
    age_us = HRTIMER_SCORE_DECAY_ZERO_US - age_us;
    return snapshot->queued_count + (whole * age_us + remainder * age_us /
           HRTIMER_SCORE_DECAY_ZERO_US);
}

static void _account_lateness(struct rt_hrtimer_cpu_base *base,
                              rt_uint64_t now,
                              const struct rt_hrtimer *timer)
{
    rt_uint64_t lateness = _before(timer->expires, now) ?
                           now - timer->expires : 0;
    rt_uint64_t score = _score_effective(base, now);
    struct rt_hrtimer_conversion *conversion = &base->active_event->counter;
    rt_uint64_t q = lateness >> conversion->shift;
    rt_uint64_t r = lateness & ((1ULL << conversion->shift) - 1);
    rt_uint64_t tail = (r * conversion->mult) >> conversion->shift;

    if (q > (UINT64_MAX - tail) / conversion->mult)
        lateness = UINT64_MAX;
    else
        lateness = q * conversion->mult + tail;

    /* UINT64_MAX marks the no-sample state for minimum latency. */
    if (lateness < base->min_latency_ns)
        base->min_latency_ns = lateness;
    if (lateness > base->max_latency_ns)
        base->max_latency_ns = lateness;

    rt_atomic_store(&base->lateness_score_ns,
                    (rt_base_t)_ewma_lateness(score, lateness));
    base->last_score_time = now;
}

static rt_err_t _calc_mult_shift(rt_uint64_t from, rt_uint64_t to,
                                  rt_uint32_t max_shift,
                                  struct rt_hrtimer_conversion *conversion)
{
    rt_uint32_t s;

    if (from == 0 || to == 0 || !conversion)
        return -RT_EINVAL;

    for (s = max_shift + 1; s-- > 0;)
    {
        rt_uint64_t scaled;
        rt_uint64_t value;
        rt_uint64_t remainder;
        rt_uint64_t half;

        if (to > (UINT64_MAX >> s))
            continue;
        scaled = to << s;
        value = scaled / from;
        remainder = scaled % from;
        half = from / 2 + from % 2;
        if (remainder >= half)
            value++;
        if (value <= UINT32_MAX && value != 0)
        {
            conversion->mult = (rt_uint32_t)value;
            conversion->shift = s;
            conversion->max = UINT64_MAX / value;
            return RT_EOK;
        }
    }
    return -RT_EINVAL;
}

static rt_err_t _counter_to_ns(struct rt_hrtimer_event *event,
                               rt_uint64_t counter, rt_uint64_t *ns)
{
    rt_uint64_t value;

    if (!event || !event->rate || !ns ||
        counter > event->counter.max)
        return -RT_EINVAL;
    value = counter * event->counter.mult;
    *ns = value >> event->counter.shift;
    return RT_EOK;
}

static rt_err_t _ns_to_counter(struct rt_hrtimer_event *event,
                               rt_uint64_t ns, rt_uint64_t *counter)
{
    rt_uint64_t value;
    rt_uint64_t max_input_ns;

    if (!event || !event->rate || !counter)
        return -RT_EINVAL;
    if (event->counter.shift >= 64 || event->counter.mult == 0)
        return -RT_EINVAL;
    max_input_ns = (UINT64_MAX - (event->counter.mult - 1)) >>
                   event->counter.shift;
    if (ns > max_input_ns)
        return -RT_EINVAL;
    value = (ns << event->counter.shift) +
            event->counter.mult - 1;
    value /= event->counter.mult;
    if (value == 0)
        value = 1;
    if (value >= (UINT64_MAX / 2))
        return -RT_EINVAL;
    *counter = value;
    return RT_EOK;
}

static rt_err_t _ns_to_event_ticks(struct rt_hrtimer_event *event,
                                   rt_uint64_t ns, rt_uint64_t *ticks)
{
    rt_uint64_t value;
    rt_uint64_t exact;
    rt_uint64_t max_ns_by_rate;

    if (!event || !event->rate || !ticks || ns > event->event.max)
        return -RT_EINVAL;
    max_ns_by_rate = (UINT64_MAX - (1000000000ULL - 1)) /
                     event->rate;
    if (ns > max_ns_by_rate)
        return -RT_EINVAL;
    value = (ns * event->event.mult) >> event->event.shift;
    exact = (ns * event->rate + 1000000000ULL - 1) /
            1000000000ULL;
    if (value < exact)
        value = exact;
    if (ns && value == 0)
        value = 1;
    *ticks = value;
    return RT_EOK;
}

static rt_err_t program_next(struct rt_hrtimer_cpu_base *base)
{
    struct rt_hrtimer *timer = first_timer(base);
    rt_uint64_t now, delta_cnt, delta_ns, delta_ticks;
    rt_err_t err;

    if (!base->active_event || !base->active_event->set_next_event)
        return -RT_ENOSYS;

    base->next_deadline = 0;

    if (!timer)
    {
        if (base->active_event->shutdown)
            base->active_event->shutdown(base->active_event);
        return RT_EOK;
    }

    now = base->active_event->read_counter(base->active_event);
    delta_cnt = _before(timer->expires, now) ? 1 : timer->expires - now;
    err = _counter_to_ns(base->active_event, delta_cnt, &delta_ns);
    if (err != RT_EOK)
        return err;
    if (delta_ns > HRTIMER_EARLY_FIRE_NS)
        delta_ns -= HRTIMER_EARLY_FIRE_NS;
    else
        delta_ns = 0;
    /* Arm early; callback dispatch still requires now >= timer->expires. */
    if (base->active_event->event.max &&
        delta_ns > base->active_event->event.max)
        return -RT_EINVAL;
    err = _ns_to_event_ticks(base->active_event, delta_ns, &delta_ticks);
    if (err != RT_EOK)
        return err;
    if (delta_ticks < base->active_event->min_delta)
        delta_ticks = base->active_event->min_delta;
    err = base->active_event->set_next_event(base->active_event,
                                             delta_ticks);
    if (err != RT_EOK)
        return err;
    base->next_deadline = timer->expires;
    return RT_EOK;
}

#ifdef RT_USING_SMP
static void _hrtimer_rearm_handler(void *data)
{
    struct rt_hrtimer_cpu_base *base = (struct rt_hrtimer_cpu_base *)data;
    rt_base_t level;
    rt_err_t err;

    level = rt_spin_lock_irqsave(&base->lock);
    err = program_next(base);
    if (err != RT_EOK)
        _hrtimer_fatal(err);
    base->req_busy = RT_FALSE;
    rt_spin_unlock_irqrestore(&base->lock, level);
}

/* Remote-only, serialized by base->lock; never wait for framework release. */
static rt_err_t _request_remote_rearm(rt_uint32_t cpu,
                                      struct rt_hrtimer_cpu_base *base)
{
    rt_err_t err;

    if (base->req_busy)
        return -RT_EBUSY;
    base->req_busy = RT_TRUE;
    err = rt_smp_call_request((int)cpu, 0, &base->rearm_req);
    if (err != RT_EOK)
        base->req_busy = RT_FALSE;
    return err;
}
#endif /* RT_USING_SMP */

/* K3 bases share the rdtime epoch and rate.  Expires is computed once. */
static rt_err_t _enqueue_on_cpu(rt_uint32_t cpu, struct rt_hrtimer *timer,
                                rt_uint64_t delay_ns, rt_uint64_t expires,
                                rt_bool_t periodic, rt_bool_t pinned)
{
    struct rt_hrtimer_cpu_base *base = &_cpu_base[cpu];
    struct rt_hrtimer_cpu_base *old_base;
    struct hrtimer_locks locks;
    rt_uint32_t old_cpu, old_state;
    rt_uint64_t old_expires, old_delay, old_score_time;
    rt_base_t old_score;
    rt_bool_t remote;
    rt_err_t err;
#ifdef RT_USING_SMP
    rt_bool_t request_rearm = RT_FALSE;
#endif

    for (;;)
    {
        old_cpu = _owner(timer);
        if (old_cpu >= RT_CPUS_NR)
            return -RT_EINVAL;
        _lock_pair(old_cpu, cpu, &locks);
        if (_owner(timer) == old_cpu)
            break;
        _unlock_pair(&locks);
    }
    old_base = &_cpu_base[old_cpu];
    old_state = timer->state;
    if (old_state != (periodic ? RT_HRTIMER_STATE_RUNNING :
                                RT_HRTIMER_STATE_INACTIVE))
    {
        _unlock_pair(&locks);
        return -RT_ERROR;
    }
    if (periodic && timer->cancelled)
    {
        _finish_timer(old_base, timer);
        _unlock_pair(&locks);
        return RT_EOK;
    }
    if (!base->active_event)
    {
        _unlock_pair(&locks);
        return -RT_ENOSYS;
    }

    remote = cpu != (rt_uint32_t)rt_hw_cpu_id();
    if (remote)
    {
#ifdef RT_USING_SMP
        if (base->req_busy ||
            (!pinned && base->next_deadline &&
             _before(expires, base->next_deadline)))
        {
            _unlock_pair(&locks);
            return -RT_EBUSY;
        }
        request_rearm = !base->next_deadline ||
                        _before(expires, base->next_deadline);
#else
        _unlock_pair(&locks);
        return -RT_EINVAL;
#endif
    }

    old_expires = timer->expires;
    old_delay = timer->delay_ns;
    old_score = rt_atomic_load(&base->lateness_score_ns);
    old_score_time = base->last_score_time;
    timer->expires = expires;
    timer->delay_ns = delay_ns;
    insert_timer(base, timer);
    if (!remote)
        err = program_next(base);
    else
    {
        err = RT_EOK;
#ifdef RT_USING_SMP
        if (request_rearm)
            err = _request_remote_rearm(cpu, base);
#endif
    }
    if (err != RT_EOK)
    {
        rt_list_remove(&timer->node);
        _queued_dec(base);
        rt_atomic_store(&base->lateness_score_ns, old_score);
        base->last_score_time = old_score_time;
        timer->expires = old_expires;
        timer->delay_ns = old_delay;
        timer->state = old_state;
        if (!remote)
        {
            rt_err_t restore = program_next(base);
            if (restore != RT_EOK)
                _hrtimer_fatal(restore);
        }
        _unlock_pair(&locks);
        return err;
    }

    timer->cancelled = RT_FALSE;
    _set_owner(timer, cpu);
    /* No timer access after releasing the locks: stop may reclaim it. */
    _unlock_pair(&locks);
    return RT_EOK;
}

static rt_bool_t _order_precedes(rt_uint32_t a, rt_uint32_t b,
                                 rt_uint32_t current,
                                 rt_uint64_t lowest,
                                 const rt_uint64_t *score)
{
    if (score[a] != score[b])
        return score[a] < score[b];
    if (lowest == score[current] && a == current)
        return b != current;
    return RT_FALSE;
}

static void _order_cpus(rt_uint32_t current, rt_uint64_t now,
                        rt_uint32_t *order)
{
    rt_uint64_t score[RT_CPUS_NR];
    rt_uint64_t lowest = UINT64_MAX;
    rt_uint32_t i, j;

    for (i = 0; i < RT_CPUS_NR; i++)
    {
        struct hrtimer_score_snapshot snapshot;
        rt_base_t level;

        level = rt_spin_lock_irqsave(&_cpu_base[i].lock);
        snapshot.score = (rt_uint64_t)
                         rt_atomic_load(&_cpu_base[i].lateness_score_ns);
        snapshot.last_score_time = _cpu_base[i].last_score_time;
        snapshot.has_event = _cpu_base[i].active_event != RT_NULL;
        snapshot.queued_count = _cpu_base[i].queued_count;
        if (snapshot.has_event)
        {
            snapshot.rate = _cpu_base[i].active_event->rate;
            snapshot.counter = _cpu_base[i].active_event->counter;
        }
        rt_spin_unlock_irqrestore(&_cpu_base[i].lock, level);

        order[i] = i;
        score[i] = _score_effective_snapshot(&snapshot, now);
        if (score[i] < lowest)
            lowest = score[i];
    }

    /* insertion sort; current CPU wins only the lowest-score tie */
    for (i = 1; i < RT_CPUS_NR; i++)
    {
        rt_uint32_t cpu = order[i];

        j = i;
        while (j > 0 &&
               !_order_precedes(order[j - 1], cpu, current, lowest, score))
        {
            order[j] = order[j - 1];
            j--;
        }
        order[j] = cpu;
    }
}

static rt_err_t _enqueue_select(struct rt_hrtimer *timer, rt_uint64_t delay_ns,
                                rt_bool_t periodic)
{
    struct rt_hrtimer_cpu_base *base;
    struct rt_hrtimer_event *event;
    rt_uint32_t order[RT_CPUS_NR];
    rt_uint32_t current, target, i;
    rt_uint64_t expires, delay_cnt;
    rt_bool_t pinned;
    rt_base_t level;
    rt_ubase_t critical = rt_enter_critical();
    rt_err_t err = -RT_EINVAL;

    current = (rt_uint32_t)rt_hw_cpu_id();
    base = _lock_owner(timer, &level);
    if (!base)
        goto out;
    if (timer->state != (periodic ? RT_HRTIMER_STATE_RUNNING :
                                   RT_HRTIMER_STATE_INACTIVE))
    {
        err = -RT_ERROR;
        goto unlock;
    }
    if (periodic && timer->cancelled)
    {
        _finish_timer(base, timer);
        err = RT_EOK;
        goto unlock;
    }
    pinned = !!(timer->flags & RT_HRTIMER_FLAG_PINNED);
    target = timer->target_cpu;
    if (pinned && target >= RT_CPUS_NR)
        goto unlock;
    /* Conversion uses the shared K3 time domain, not a candidate's new now. */
    event = base->active_event;
    if (!event)
    {
        err = -RT_ENOSYS;
        goto unlock;
    }
    if (periodic)
        delay_ns = timer->delay_ns;
    err = _ns_to_counter(event, delay_ns, &delay_cnt);
    if (err != RT_EOK)
        goto unlock;
    expires = (periodic ? timer->expires : event->read_counter(event)) + delay_cnt;
    rt_spin_unlock_irqrestore(&base->lock, level);

    if (pinned)
    {
        err = _enqueue_on_cpu(target, timer, delay_ns, expires,
                              periodic, RT_TRUE);
        goto out;
    }
    _order_cpus(current, event->read_counter(event), order);
    for (i = 0; i < RT_CPUS_NR; i++)
    {
        err = _enqueue_on_cpu(order[i], timer, delay_ns, expires,
                              periodic, RT_FALSE);
        if (order[i] != current && (err == -RT_ENOSYS || err == -RT_EBUSY))
            continue;
        goto out;
    }
    goto out;
unlock:
    rt_spin_unlock_irqrestore(&base->lock, level);
out:
    rt_exit_critical_safe(critical);
    return err;
}

rt_err_t rt_hrtimer_core_init(void)
{
    unsigned int cpu;

    if (_core_ready)
        return RT_EOK;

    for (cpu = 0; cpu < RT_CPUS_NR; cpu++)
    {
        rt_spin_lock_init(&_cpu_base[cpu].lock);
        rt_list_init(&_cpu_base[cpu].queue);
        rt_list_init(&_cpu_base[cpu].event_registry);
        rt_list_init(&_cpu_base[cpu].waiters);
        _cpu_base[cpu].next_deadline = 0;
        rt_atomic_store(&_cpu_base[cpu].lateness_score_ns, 0);
        _cpu_base[cpu].min_latency_ns = UINT64_MAX;
        _cpu_base[cpu].max_latency_ns = 0;
        _cpu_base[cpu].last_score_time = 0;
        _cpu_base[cpu].queued_count = 0;
        _cpu_base[cpu].running = RT_NULL;
        _cpu_base[cpu].in_event = RT_FALSE;
        _cpu_base[cpu].active_event = RT_NULL;
#ifdef RT_USING_SMP
        _cpu_base[cpu].req_busy = RT_FALSE;
        rt_smp_call_req_init(&_cpu_base[cpu].rearm_req,
                             _hrtimer_rearm_handler, &_cpu_base[cpu]);
#endif
    }

    _core_ready = RT_TRUE;
    return RT_EOK;
}

void rt_hrtimer_init(struct rt_hrtimer *timer, const char *name,
                     rt_uint32_t flags,
                     void (*callback)(void *parameter), void *parameter)
{
    RT_ASSERT(timer != RT_NULL);
    RT_ASSERT(callback != RT_NULL);

    rt_memset(timer, 0, sizeof(*timer));
    rt_list_init(&timer->node);
    rt_completion_init(&timer->done);
    timer->name = name;
    timer->target_cpu = 0;
    timer->flags = flags & (RT_HRTIMER_FLAG_PINNED | RT_HRTIMER_FLAG_PERIODIC);
    timer->callback = callback;
    timer->parameter = parameter;
    timer->state = RT_HRTIMER_STATE_INACTIVE;
}

void rt_hrtimer_set_target_cpu(struct rt_hrtimer *timer, rt_uint32_t cpu)
{
    RT_ASSERT(timer != RT_NULL);
    timer->target_cpu = cpu;
}

rt_err_t rt_hrtimer_register_event(struct rt_hrtimer_event *event,
                                    const char *name_fmt, ...)
{
    va_list args;
    struct rt_hrtimer_cpu_base *base;
    struct rt_hrtimer_event *iter;
    rt_base_t level;
    rt_bool_t inserted = RT_FALSE;

    if (!_core_ready || !event || event->cpu >= RT_CPUS_NR ||
        !event->read_counter || !event->set_next_event || !event->rate)
        return -RT_EINVAL;

    if (_calc_mult_shift(event->rate, 1000000000ULL, 24,
                         &event->counter) != RT_EOK)
        return -RT_EINVAL;
    if (_calc_mult_shift(1000000000ULL, event->rate, 29,
                         &event->event) != RT_EOK)
        return -RT_EINVAL;
    va_start(args, name_fmt);
    if (name_fmt)
        rt_vsnprintf(event->name, sizeof(event->name), name_fmt, args);
    else
        rt_snprintf(event->name, sizeof(event->name), "riscv-timer%d",
                    event->cpu);
    va_end(args);
    event->name[sizeof(event->name) - 1] = '\0';

    base = &_cpu_base[event->cpu];
    level = rt_spin_lock_irqsave(&base->lock);
    rt_list_for_each_entry(iter, &base->event_registry, node)
    {
        if (iter == event)
        {
            rt_spin_unlock_irqrestore(&base->lock, level);
            return -RT_EBUSY;
        }
        if (!inserted && iter->rating < event->rating)
        {
            rt_list_insert_before(&iter->node, &event->node);
            inserted = RT_TRUE;
            break;
        }
    }
    if (!inserted)
        rt_list_insert_before(&base->event_registry, &event->node);
    base->active_event = rt_list_first_entry(&base->event_registry,
                                             struct rt_hrtimer_event, node);
    rt_spin_unlock_irqrestore(&base->lock, level);
    return RT_EOK;
}

rt_err_t rt_hrtimer_start(struct rt_hrtimer *timer, rt_uint64_t delay_ns)
{
    RT_ASSERT(timer != RT_NULL);

    if (!_core_ready)
        return -RT_EINVAL;

    return _enqueue_select(timer, delay_ns, RT_FALSE);
}

rt_err_t rt_hrtimer_stop(struct rt_hrtimer *timer)
{
    struct rt_hrtimer_cpu_base *base;
    struct hrtimer_waiter waiter;
    rt_base_t level;
    rt_err_t err;

    RT_ASSERT(timer != RT_NULL);
    base = _lock_owner(timer, &level);
    if (!base)
        return -RT_ERROR;
    if (timer->state == RT_HRTIMER_STATE_QUEUED)
    {
        rt_list_remove(&timer->node);
        timer->state = RT_HRTIMER_STATE_INACTIVE;
        _queued_dec(base);
        /* A remote removal can retain its earlier compare, even if now empty. */
        if (base == &_cpu_base[rt_hw_cpu_id()])
        {
            err = program_next(base);
            if (err != RT_EOK)
                _hrtimer_fatal(err);
        }
        rt_spin_unlock_irqrestore(&base->lock, level);
        return RT_EOK;
    }
    if (timer->state != RT_HRTIMER_STATE_RUNNING)
    {
        rt_spin_unlock_irqrestore(&base->lock, level);
        return -RT_ERROR;
    }
    /* Blocking/self-stop in a callback is outside the API contract. */
    if (rt_interrupt_get_nest() || _find_waiter(base, timer))
    {
        rt_spin_unlock_irqrestore(&base->lock, level);
        return -RT_EBUSY;
    }
    rt_completion_init(&waiter.done);
    waiter.timer = timer;
    waiter.linked = RT_TRUE;
    rt_list_insert_before(&base->waiters, &waiter.node);
    timer->cancelled = RT_TRUE;
    rt_spin_unlock_irqrestore(&base->lock, level);

    err = rt_completion_wait(&waiter.done, RT_WAITING_FOREVER);
    /* Also waits for completion_done to stop accessing the stack record. */
    level = rt_spin_lock_irqsave(&base->lock);
    if (waiter.linked)
    {
        rt_list_remove(&waiter.node);
        waiter.linked = RT_FALSE;
    }
    else
        err = RT_EOK;
    rt_spin_unlock_irqrestore(&base->lock, level);
    return err;
}

rt_err_t rt_hrtimer_restart(struct rt_hrtimer *timer, rt_uint64_t delay_ns)
{
    rt_err_t err;

    RT_ASSERT(timer != RT_NULL);

    if (rt_hrtimer_get_state(timer) != RT_HRTIMER_STATE_INACTIVE)
    {
        err = rt_hrtimer_stop(timer);
        if (err != RT_EOK)
            return err;
    }
    return rt_hrtimer_start(timer, delay_ns);
}

rt_err_t rt_hrtimer_update(struct rt_hrtimer *timer, rt_uint64_t delay_ns,
                           rt_uint32_t flags, void (*callback)(void *),
                           void *parameter, rt_uint32_t update_mask)
{
    struct rt_hrtimer_cpu_base *base;
    rt_base_t level;
    rt_bool_t queued;
    rt_err_t err = RT_EOK;
    rt_uint64_t delay_cnt = 0;
    rt_uint64_t old_expires, old_delay, old_score_time;
    rt_uint64_t old_next_deadline;
    rt_uint32_t cpu, old_owner, old_state;
    rt_base_t old_score;
    rt_list_t *old_next = RT_NULL;

    RT_ASSERT(timer != RT_NULL);
    base = _lock_owner(timer, &level);
    if (!base)
        return -RT_ERROR;
    cpu = _owner(timer);
    if (timer->state == RT_HRTIMER_STATE_RUNNING)
    {
        rt_spin_unlock_irqrestore(&base->lock, level);
        return -RT_EBUSY;
    }

    if (update_mask & RT_HRTIMER_UPDATE_DELAY)
    {
        if (!base->active_event)
        {
            rt_spin_unlock_irqrestore(&base->lock, level);
            return -RT_ENOSYS;
        }
        if (_ns_to_counter(base->active_event, delay_ns, &delay_cnt) != RT_EOK)
        {
            rt_spin_unlock_irqrestore(&base->lock, level);
            return -RT_EINVAL;
        }
    }

    queued = timer->state == RT_HRTIMER_STATE_QUEUED;
    old_owner = cpu;
    old_state = timer->state;
    old_expires = timer->expires;
    old_delay = timer->delay_ns;
    old_next_deadline = base->next_deadline;
    old_score = rt_atomic_load(&base->lateness_score_ns);
    old_score_time = base->last_score_time;
    if (update_mask & RT_HRTIMER_UPDATE_DELAY)
    {
        if (queued)
        {
            old_next = timer->node.next;
            rt_list_remove(&timer->node);
            _queued_dec(base);
        }
        timer->delay_ns = delay_ns;
        timer->expires = base->active_event->read_counter(base->active_event) +
                         delay_cnt;
        if (queued)
        {
            insert_timer(base, timer);
            if (cpu == (rt_uint32_t)rt_hw_cpu_id())
                err = program_next(base);
#ifdef RT_USING_SMP
            else if (!base->next_deadline ||
                     _before(first_timer(base)->expires, base->next_deadline))
                err = _request_remote_rearm(cpu, base);
#endif
            if (err != RT_EOK)
            {
                rt_list_remove(&timer->node);
                _queued_dec(base);
                timer->expires = old_expires;
                timer->delay_ns = old_delay;
                timer->state = old_state;
                rt_list_insert_before(old_next, &timer->node);
                base->queued_count++;
                _set_owner(timer, old_owner);
                rt_atomic_store(&base->lateness_score_ns, old_score);
                base->last_score_time = old_score_time;
                if (cpu == (rt_uint32_t)rt_hw_cpu_id())
                {
                    rt_err_t restore = program_next(base);
                    if (restore != RT_EOK)
                        _hrtimer_fatal(restore);
                }
                base->next_deadline = old_next_deadline;
                rt_spin_unlock_irqrestore(&base->lock, level);
                return err;
            }
        }
    }
    if (update_mask & RT_HRTIMER_UPDATE_FLAGS)
        timer->flags = (timer->flags & ~RT_HRTIMER_FLAG_PERIODIC) |
                       (flags & RT_HRTIMER_FLAG_PERIODIC);
    if (update_mask & RT_HRTIMER_UPDATE_CALLBACK)
        timer->callback = callback;
    if (update_mask & RT_HRTIMER_UPDATE_PARAMETER)
        timer->parameter = parameter;
    rt_spin_unlock_irqrestore(&base->lock, level);
    return RT_EOK;
}

rt_uint32_t rt_hrtimer_get_state(struct rt_hrtimer *timer)
{
    struct rt_hrtimer_cpu_base *base;
    rt_base_t level;
    rt_uint32_t state;

    if (!timer)
        return RT_HRTIMER_STATE_INACTIVE;
    base = _lock_owner(timer, &level);
    if (!base)
        return RT_HRTIMER_STATE_INACTIVE;
    state = timer->state;
    rt_spin_unlock_irqrestore(&base->lock, level);
    return state;
}

static void _callback_done(struct rt_hrtimer_cpu_base *base,
                           struct rt_hrtimer *timer)
{
    rt_base_t level;
    rt_err_t err;

    level = rt_spin_lock_irqsave(&base->lock);
    base->running = RT_NULL;
    base->in_event = RT_FALSE;

    /*
     * A pinned periodic timer comes back to this same base below, and
     * _enqueue_on_cpu() always programs the event after re-inserting it.
     * Programming the queue here first would arm a queue that is about to
     * change and cost a second timer ecall on every period - the 1 ms tick is
     * exactly this case.  An unpinned timer may migrate, and a finished one
     * leaves the queue to the next timer, so those must program now.
     */
    if (timer->cancelled || !(timer->flags & RT_HRTIMER_FLAG_PERIODIC) ||
        !(timer->flags & RT_HRTIMER_FLAG_PINNED) ||
        timer->target_cpu != (rt_uint32_t)rt_hw_cpu_id())
    {
        /*
         * An empty queue still has to be masked, but rt_hrtimer_event_handler()
         * does exactly that on its next loop pass because next_deadline is 0.
         * Programming it here as well would repeat the same shutdown ecall on
         * every one-shot expiry, which is the common case for this component.
         */
        if (first_timer(base))
        {
            err = program_next(base);
            if (err != RT_EOK)
                _hrtimer_fatal(err);
        }
    }

    if (timer->cancelled || !(timer->flags & RT_HRTIMER_FLAG_PERIODIC))
    {
        _finish_timer(base, timer);
        rt_spin_unlock_irqrestore(&base->lock, level);
        return;
    }
    rt_spin_unlock_irqrestore(&base->lock, level);

    err = _enqueue_select(timer, 0, RT_TRUE);
    if (err != RT_EOK)
        _hrtimer_fatal(err);
}

void rt_hrtimer_event_handler(struct rt_hrtimer_event *event)
{
    struct rt_hrtimer_cpu_base *base;
    struct rt_hrtimer *timer;
    rt_base_t level;
    rt_uint64_t now;
    rt_bool_t first_pass = RT_TRUE;

    if (!event || event->cpu >= RT_CPUS_NR)
        return;
    base = &_cpu_base[event->cpu];

    for (;;)
    {
        level = rt_spin_lock_irqsave(&base->lock);

        /*
         * The event that just fired is consumed, so the deadline recorded for
         * it must not be trusted until this interrupt reprograms.  Doing this
         * on the first loop pass keeps the entry path to one lock round trip
         * instead of two.
         */
        if (first_pass)
        {
            base->next_deadline = 0;
            first_pass = RT_FALSE;
        }

        now = event->read_counter(event);
        timer = first_timer(base);
        if (!timer || _before(now, timer->expires))
        {
            /*
             * program_next() publishes what it armed in next_deadline.  Once a
             * callback has run, an unchanged head is already armed and
             * reprogramming it here would repeat an identical timer ecall on
             * every wakeup.  A head that changed (remote stop, re-enqueue) does
             * not match, and an empty queue always re-arms so the shutdown path
             * still masks a spurious event.
             */
            if (!timer || base->next_deadline != timer->expires)
            {
                rt_err_t err = program_next(base);
                if (err != RT_EOK)
                    _hrtimer_fatal(err);
            }
            rt_spin_unlock_irqrestore(&base->lock, level);
            return;
        }

        _account_lateness(base, now, timer);
        rt_list_remove(&timer->node);
        _queued_dec(base);
        timer->state = RT_HRTIMER_STATE_RUNNING;
        timer->cancelled = RT_FALSE;
        base->running = timer;
        base->in_event = RT_TRUE;
        rt_spin_unlock_irqrestore(&base->lock, level);

        timer->callback(timer->parameter);

        _callback_done(base, timer);
    }
}

void rt_hrtimer_event_handler_current(void)
{
    unsigned int cpu = (unsigned int)rt_hw_cpu_id();

    if (cpu < RT_CPUS_NR && _cpu_base[cpu].active_event)
        rt_hrtimer_event_handler(_cpu_base[cpu].active_event);
}

#if defined(RT_USING_FINSH) && defined(FINSH_USING_MSH) && defined(FINSH_USING_SYMTAB)
#define HRTIMER_LIST_MAX 8U

struct hrtimer_list_entry
{
    char name[RT_NAME_MAX];
    rt_uint64_t expires_ns;
    rt_uint64_t delay_ns;
    rt_uint32_t state;
    rt_uint32_t flags;
    rt_bool_t expires_valid;
};

static const char *hrtimer_list_state_name(rt_uint32_t state)
{
    switch (state)
    {
    case RT_HRTIMER_STATE_INACTIVE:
        return "inactive";
    case RT_HRTIMER_STATE_QUEUED:
        return "queued";
    case RT_HRTIMER_STATE_RUNNING:
        return "running";
    default:
        return "unknown";
    }
}

static int hrtimer_list(int argc, char **argv)
{
    struct hrtimer_list_entry entries[HRTIMER_LIST_MAX];
    rt_uint32_t cpu;
    int result = RT_EOK;

    RT_UNUSED(argv);
    if (argc != 1)
    {
        rt_kprintf("Usage: hrtimer_list\n");
        return -RT_EINVAL;
    }
    if (!_core_ready)
    {
        rt_kprintf("hrtimer: core not initialized\n");
        return -RT_ERROR;
    }

    for (cpu = 0; cpu < RT_CPUS_NR; cpu++)
    {
        struct rt_hrtimer_cpu_base *base = &_cpu_base[cpu];
        struct rt_hrtimer_event *event;
        rt_list_t *node;
        rt_base_t level;
        rt_uint64_t now = 0, next_deadline_ns = 0;
        rt_uint64_t lateness_score_ns;
        rt_uint64_t min_latency_ns, max_latency_ns;
        rt_uint64_t next_deadline;
        rt_uint32_t queued_count, count = 0, i;
        rt_bool_t event_valid = RT_FALSE, next_valid = RT_FALSE;
        char event_name[sizeof(((struct rt_hrtimer_event *)0)->name)];

        level = rt_spin_lock_irqsave(&base->lock);
        event = base->active_event;
        if (event)
        {
            rt_strncpy(event_name, event->name, sizeof(event_name) - 1);
            event_name[sizeof(event_name) - 1] = '\0';
            if (!event_name[0])
                rt_strncpy(event_name, "unknown", sizeof(event_name));
            if (event->read_counter)
            {
                now = event->read_counter(event);
                event_valid = RT_TRUE;
            }
        }
        else
            rt_strncpy(event_name, "unknown", sizeof(event_name));
        event_name[sizeof(event_name) - 1] = '\0';

        queued_count = base->queued_count;
        lateness_score_ns = event_valid ? _score_effective(base, now) :
                             (rt_uint64_t)rt_atomic_load(&base->lateness_score_ns);
        min_latency_ns = base->min_latency_ns == UINT64_MAX ? 0 :
                         base->min_latency_ns;
        max_latency_ns = base->max_latency_ns;
        next_deadline = base->next_deadline;
        if (!next_deadline)
            next_valid = RT_TRUE;
        else if (event_valid &&
                 _counter_to_ns(event,
                                _before(next_deadline, now) ?
                                0 : next_deadline - now,
                                &next_deadline_ns) == RT_EOK)
            next_valid = RT_TRUE;

        node = base->queue.next;
        while (node != &base->queue && count < HRTIMER_LIST_MAX)
        {
            struct rt_hrtimer *timer = rt_list_entry(node, struct rt_hrtimer, node);
            struct hrtimer_list_entry *entry = &entries[count++];
            rt_uint64_t delta;

            rt_strncpy(entry->name, timer->name ? timer->name : "<unnamed>",
                       sizeof(entry->name) - 1);
            entry->name[sizeof(entry->name) - 1] = '\0';
            if (!entry->name[0])
                rt_strncpy(entry->name, "<unnamed>", sizeof(entry->name));
            entry->name[sizeof(entry->name) - 1] = '\0';
            entry->state = timer->state;
            entry->delay_ns = timer->delay_ns;
            entry->flags = timer->flags;
            entry->expires_valid = RT_FALSE;
            if (event_valid)
            {
                delta = _before(timer->expires, now) ? 0 : timer->expires - now;
                entry->expires_valid =
                    _counter_to_ns(event, delta, &entry->expires_ns) == RT_EOK;
            }
            node = node->next;
        }
        rt_spin_unlock_irqrestore(&base->lock, level);

        rt_kprintf("cpu=%u\n  event: %s\n"
                   "  queued_count = %u\n"
                   "  lateness_score_ns = %llu ns\n"
                   "  min_latency_ns = %llu ns\n"
                   "  max_latency_ns = %llu ns\n",
                   (unsigned int)cpu, event_name, (unsigned int)queued_count,
                   (unsigned long long)lateness_score_ns,
                   (unsigned long long)min_latency_ns,
                   (unsigned long long)max_latency_ns);
        if (next_valid)
            rt_kprintf("  next_deadline = %llu ns\n\n",
                       (unsigned long long)next_deadline_ns);
        else if (!event_valid)
            rt_kprintf("  next_deadline = unknown (no event)\n\n");
        else
            rt_kprintf("  next_deadline = unknown (conversion error)\n\n");

        for (i = 0; i < count; i++)
        {
            const struct hrtimer_list_entry *entry = &entries[i];

            rt_kprintf("  %s%s timer%u = %s\n"
                       "   state = %s\n",
                       (entry->flags & RT_HRTIMER_FLAG_PINNED) ? "[pinned]" : "",
                       (entry->flags & RT_HRTIMER_FLAG_PERIODIC) ? "[periodic]" : "",
                       (unsigned int)i, entry->name,
                       hrtimer_list_state_name(entry->state));
            if (entry->expires_valid)
                rt_kprintf("   expires = %llu ns\n",
                           (unsigned long long)entry->expires_ns);
            else if (!event_valid)
                rt_kprintf("   expires = unknown (no event)\n");
            else
                rt_kprintf("   expires = unknown (conversion error)\n");
            rt_kprintf("   delay_ns = %llu ns\n",
                       (unsigned long long)entry->delay_ns);
        }
        if (queued_count > count)
        {
            rt_kprintf("  truncated: shown=%u omitted=%u\n",
                       (unsigned int)count, (unsigned int)(queued_count - count));
            result = -RT_EFULL;
        }
    }
    return result;
}
MSH_CMD_EXPORT(hrtimer_list, List per-CPU hrtimer snapshots);
#endif /* RT_USING_FINSH && FINSH_USING_MSH && FINSH_USING_SYMTAB */

RTM_EXPORT(rt_hrtimer_core_init);
RTM_EXPORT(rt_hrtimer_init);
RTM_EXPORT(rt_hrtimer_set_target_cpu);
RTM_EXPORT(rt_hrtimer_start);
RTM_EXPORT(rt_hrtimer_stop);
RTM_EXPORT(rt_hrtimer_restart);
RTM_EXPORT(rt_hrtimer_update);
RTM_EXPORT(rt_hrtimer_get_state);
