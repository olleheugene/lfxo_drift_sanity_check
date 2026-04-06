#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <hal/nrf_timer.h>
#include <zephyr/devicetree.h>
#include <hal/nrf_ficr.h>

#define NRF54L_GET_FICR_SLOPE() \
    ((NRF_FICR->XOSC32KTRIM & FICR_XOSC32KTRIM_SLOPE_Msk) >> FICR_XOSC32KTRIM_SLOPE_Pos)

#define NRF54L_GET_FICR_OFFSET() \
    ((NRF_FICR->XOSC32KTRIM & FICR_XOSC32KTRIM_OFFSET_Msk) >> FICR_XOSC32KTRIM_OFFSET_Pos)

#define NRF54L_LFXO_INTCAP_CALCULATE_FIXED(_cap_ff, _slope, _offset) \
    ( ( ( ((((_cap_ff) * 2) / 1000) - 12) * ((_slope) + 392) ) + ((_offset) * 8) + 256 ) / 512 )

LOG_MODULE_REGISTER(lfxo_drift, LOG_LEVEL_INF);

#define MEASURE_INTERVAL_SEC    60      /* unit(in seconds) */
#define LFXO_NODE DT_NODELABEL(lfxo)
const char *cap_str = DT_PROP(LFXO_NODE, load_capacitors);

#if defined(NRF54L_SERIES)
#define HF_TIMER        NRF_TIMER20     /* 16MHz Timer */
uint32_t lfxo_intcap_f = DT_PROP(LFXO_NODE, load_capacitance_femtofarad);
#elif defined(NRF53_SERIES)
uint32_t lfxo_intcap_f = DT_PROP(LFXO_NODE, load_capacitance_picofarad);
#define HF_TIMER        NRF_TIMER2      /* 16MHz Timer */
#endif

#define HF_TIMER_FREQ   16000000UL      /* 16 MHz */

static struct onoff_manager *lfxo_mgr;
static struct onoff_client   lfxo_cli;

static struct onoff_manager *hfxo_mgr;
static struct onoff_client   hfxo_cli;
static K_SEM_DEFINE(hfxo_sem, 0, 1);

/* Stores previous timer value to handle 32-bit overflow */
static uint32_t prev_hf;
static uint32_t prev_lf;

/* 64-bit accumulator for raw cycles to avoid division error accumulation */
static uint64_t total_hf_cycles = 0;
static uint64_t total_lf_cycles = 0;

static uint32_t sys_lf_freq;

static void hfxo_cb(struct onoff_manager *mgr,
                    struct onoff_client  *cli,
                    uint32_t state, int res)
{
    ARG_UNUSED(mgr);
    ARG_UNUSED(cli);
    ARG_UNUSED(state);
    k_sem_give(&hfxo_sem);
}

static int enable_lfxo(void)
{
    lfxo_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_LF);
    if (!lfxo_mgr) {
        printk("LFXO manager not found\n");
        return -ENODEV;
    }

    sys_notify_init_spinwait(&lfxo_cli.notify);
    int err = onoff_request(lfxo_mgr, &lfxo_cli);
    if (err < 0) {
        printk("LFXO request failed: %d\n", err);
        return err;
    }

    printk("LFCLK (LFXO) explicitly requested.\n");
    return 0;
}

static int enable_hfxo(void)
{
    hfxo_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (!hfxo_mgr) {
        printk("HFXO manager not found\n");
        return -ENODEV;
    }

    sys_notify_init_callback(&hfxo_cli.notify, hfxo_cb);

    int err = onoff_request(hfxo_mgr, &hfxo_cli);
    if (err < 0) {
        printk("HFXO request failed: %d\n", err);
        return err;
    }

    if (k_sem_take(&hfxo_sem, K_MSEC(2000)) != 0) {
        printk("HFXO timeout\n");
        return -ETIMEDOUT;
    }

    printk("HFXO enabled (32 MHz crystal)\n");
    return 0;
}

static void hf_timer_init(void)
{
    nrf_timer_task_trigger(HF_TIMER, NRF_TIMER_TASK_STOP);
    nrf_timer_task_trigger(HF_TIMER, NRF_TIMER_TASK_CLEAR);

    nrf_timer_mode_set(HF_TIMER, NRF_TIMER_MODE_TIMER);
    nrf_timer_bit_width_set(HF_TIMER, NRF_TIMER_BIT_WIDTH_32);

    nrf_timer_prescaler_set(HF_TIMER, NRF_TIMER_FREQ_16MHz);
    nrf_timer_task_trigger(HF_TIMER, NRF_TIMER_TASK_START);

    printk("TIMER started @ %lu Hz (HFXO 16MHz domain)\n", HF_TIMER_FREQ);
}

static uint32_t hf_timer_capture(void)
{
    nrf_timer_task_trigger(HF_TIMER, NRF_TIMER_TASK_CAPTURE0);
    return nrf_timer_cc_get(HF_TIMER, NRF_TIMER_CC_CHANNEL0);
}

static void take_base(void)
{
    sys_lf_freq = sys_clock_hw_cycles_per_sec(); // Get system cLock cycle

    /* Disable interrupts and capture both hardware counters as simultaneously as possible */
    unsigned int key = irq_lock();
    prev_hf = hf_timer_capture();
    prev_lf = k_cycle_get_32(); // Read hardware cycle values directly instead of OS ticks
    irq_unlock(key);

    total_hf_cycles = 0;
    total_lf_cycles = 0;

    printk("\n========================================================\n");
    printk(" Clock Drift Measurement Configuration\n");
    printk("========================================================\n");
    printk(" Board  : %s\n", CONFIG_BOARD_TARGET);
#if defined(NRF54L_SERIES)
    printk(" HFCLK  : TIMER20 @ 16 MHz (HFXO 32 MHz)\n");
#elif defined(NRF53_SERIES)
    printk(" HFCLK  : TIMER2 @ 16 MHz (HFXO 32 MHz)\n");
#endif
    printk(" LFCLK  : k_cycle_get_32() @ %u Hz (LFXO)\n", sys_lf_freq);
    printk(" Period : %d seconds\n", MEASURE_INTERVAL_SEC);
    if(memcmp(cap_str, "external", sizeof("external")) == 0) {
        printk(" Load Cap mode : external\n");
    } else {
#if defined(NRF54L_SERIES)
        printk(" Load Cap mode : internal (%d fF)\n", lfxo_intcap_f);
#elif defined(NRF53_SERIES)
        printk(" Load Cap mode : internal (%d pF)\n", lfxo_intcap_f);
#endif
    }
    printk("========================================================\n");
}

static void measure(int iter)
{
    uint32_t cur_hf;
    uint32_t cur_lf;
    int64_t hf_ns,lf_ns;
    int64_t skew_ns,skew_ppm,skew_ppb;
    int64_t int_hf_ns,int_lf_ns,delta_ns;
    int time_sec;
    uint32_t hf_delta,lf_delta;

    /* Avoid OS interrupt */
    unsigned int key = irq_lock();
    cur_hf = hf_timer_capture();
    cur_lf = k_cycle_get_32();
    irq_unlock(key);

    hf_delta = cur_hf - prev_hf;
    lf_delta = cur_lf - prev_lf;

    prev_hf = cur_hf;
    prev_lf = cur_lf;

    /* Total Time */
    total_hf_cycles += hf_delta;
    total_lf_cycles += lf_delta;
    
    int64_t hf_sec = total_hf_cycles / HF_TIMER_FREQ;
    int64_t hf_rem = total_hf_cycles % HF_TIMER_FREQ;
    hf_ns = (hf_sec * 1000000000LL) + (hf_rem * 1000000000LL / HF_TIMER_FREQ);

    int64_t lf_sec = total_lf_cycles / sys_lf_freq;
    int64_t lf_rem = total_lf_cycles % sys_lf_freq;
    lf_ns = (lf_sec * 1000000000LL) + (lf_rem * 1000000000LL / sys_lf_freq);

    skew_ns  = lf_ns - hf_ns;
    skew_ppm = (hf_ns > 0) ? (skew_ns * 1000000LL / hf_ns) : 0;
    skew_ppb = (hf_ns > 0) ? (skew_ns * 1000000000LL / hf_ns) : 0;

    /* Time in meaurement period(Interval) */
    int64_t int_hf_sec = hf_delta / HF_TIMER_FREQ;
    int64_t int_hf_rem = hf_delta % HF_TIMER_FREQ;
    int_hf_ns = (int_hf_sec * 1000000000LL) + (int_hf_rem * 1000000000LL / HF_TIMER_FREQ);
    
    int64_t int_lf_sec = lf_delta / sys_lf_freq;
    int64_t int_lf_rem = lf_delta % sys_lf_freq;
    int_lf_ns = (int_lf_sec * 1000000000LL) + (int_lf_rem * 1000000000LL / sys_lf_freq);
    delta_ns = int_lf_ns - int_hf_ns;

    time_sec = iter * MEASURE_INTERVAL_SEC;

    printk("\n=== Measurement #%d ===\n", iter);
    printk("Elapsed             : %d sec\n\n", time_sec);

    printk("[HFCLK] TIMER (16MHz) / 62.5ns tick\n");
    printk("  Elapsed           : %lld ms\n\n", hf_ns / 1000000LL);

    printk("[LFCLK] Hardware Cycle / %u Hz tick\n", sys_lf_freq);
    printk("  Elapsed           : %lld ms\n\n", lf_ns / 1000000LL);

    printk("[DRIFT - Cumulative from start]\n");
    printk("  Skew              : %c%lld us\n",
           skew_ns >= 0 ? '+' : '-',
           (skew_ns >= 0 ? skew_ns : -skew_ns) / 1000);
    printk("  PPM               : %c%lld ppm\n",
           skew_ppm >= 0 ? '+' : '-',
           skew_ppm >= 0 ? skew_ppm : -skew_ppm);
    printk("  PPB               : %c%lld ppb\n",
           skew_ppb >= 0 ? '+' : '-',
           skew_ppb >= 0 ? skew_ppb : -skew_ppb);
    printk("  Status            : LFCLK %s\n",
           skew_ppm > 0 ? "FASTER than HFCLK (Load Cap may be small)" :
           skew_ppm < 0 ? "SLOWER than HFCLK (Load Cap may be large)" :
                          "SAME as HFCLK (<1 ppm)");

    printk("\n[DRIFT - Last %d sec interval]\n", MEASURE_INTERVAL_SEC);
    printk("  Delta Skew        : %c%lld us\n",
           delta_ns >= 0 ? '+' : '-',
           (delta_ns >= 0 ? delta_ns : -delta_ns) / 1000);
    printk("  Drift rate        : %c%lld ppb/interval\n",
           delta_ns >= 0 ? '+' : '-',
           (int_hf_ns > 0) ?
           ((delta_ns >= 0 ? delta_ns : -delta_ns) * 1000000000LL / int_hf_ns) : 0LL);
}

int main(void)
{
    int err = enable_hfxo();
    if (err) {
        printk("HFXO failed (%d) - TIMER will run on HFINT (less accurate)\n", err);
    }

    hf_timer_init();

    k_sleep(K_MSEC(200));

    take_base();

    for (int i = 1; ; i++) {
        k_sleep(K_SECONDS(MEASURE_INTERVAL_SEC));
        measure(i);
    }

    return 0;
}


static int apply_lfxo_fix_early(void)
{
#if defined(NRF54L_SERIES)
    uint32_t current_intcap = NRF_OSCILLATORS->XOSC32KI.INTCAP;
    uint32_t correct_intcap = NRF54L_LFXO_INTCAP_CALCULATE_FIXED(
                                    lfxo_intcap_f,
                                    NRF54L_GET_FICR_SLOPE(),
                                    NRF54L_GET_FICR_OFFSET());
    NRF_OSCILLATORS->XOSC32KI.INTCAP = correct_intcap;

    printk("LFXO internal capacitance check: %d fF -> Previous INTCAP: %u, Calculated: %u\n", lfxo_intcap_f, current_intcap, correct_intcap);
#endif
    return 0;
}
SYS_INIT(apply_lfxo_fix_early, PRE_KERNEL_1, 0);
