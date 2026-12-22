/*
 * Minimal bare-metal ARM Cortex-M4F benchmark harness (verify/m4f_bench/bench_entry.c)
 * Executed directly in Unicorn Cortex-M4F with CPACR FPU enabled.
 */
#include "sp1_dsp_state.h"

#include <stdint.h>

/* Caller-owned static state & I/O buffers placed in SRAM */
sp1_dsp_pipeline_t g_pipe;
float g_in_lr[SP1_BLOCK_FRAMES * 2U + 16U];
float g_asrc_out_lr[SP1_BLOCK_FRAMES * 2U];
int32_t g_out_i2s[SP1_BLOCK_FRAMES * 2U];
size_t g_asrc_consumed;
size_t g_asrc_produced;

static void init_test_profile(int bypass)
{
    sp1_dsp_init(&g_pipe);
    sp1_peq_profile_t prof;
    prof.preamp_db = bypass ? 0.0f : -6.0f;
    prof.global_bypass = (bypass != 0);

    /* Realistic 10-band Harman/AutoEQ profile */
    static const sp1_peq_band_cfg_t bands[SP1_PEQ_MAX_BANDS] = {
        {SP1_PEQ_LOW_SHELF,  105.0f,  5.5f, 0.707f, true},
        {SP1_PEQ_PEAKING,    180.0f, -2.0f, 1.400f, true},
        {SP1_PEQ_PEAKING,    320.0f,  1.5f, 2.000f, true},
        {SP1_PEQ_PEAKING,    650.0f, -1.8f, 1.600f, true},
        {SP1_PEQ_PEAKING,   1200.0f,  2.2f, 2.500f, true},
        {SP1_PEQ_PEAKING,   2400.0f, -3.0f, 3.000f, true},
        {SP1_PEQ_PEAKING,   3800.0f,  3.5f, 2.200f, true},
        {SP1_PEQ_PEAKING,   6000.0f, -2.5f, 4.000f, true},
        {SP1_PEQ_PEAKING,   8500.0f,  1.8f, 3.200f, true},
        {SP1_PEQ_HIGH_SHELF, 11000.0f, 2.0f, 0.707f, true},
    };
    for (uint32_t i = 0; i < SP1_PEQ_MAX_BANDS; i++) {
        prof.bands[i] = bands[i];
    }
    sp1_dsp_set_peq_profile(&g_pipe, &prof);
    sp1_asrc_reset(&g_pipe);
    sp1_asrc_set_ratio(&g_pipe, 1.0005); /* +500 ppm */
}

/* Mode selector passed in r0:
 *   0 = setup only (10-band PEQ active)
 *   1 = setup bypass
 *   2 = setup + warm ASRC
 * Then Unicorn calls the timed block entry directly via LR sentinel! */
void bench_setup(uint32_t mode)
{
    init_test_profile(mode == 1U ? 1 : 0);
}

void bench_peq_10band(void)
{
    sp1_dsp_process_stereo_block(&g_pipe, g_in_lr, g_out_i2s, SP1_BLOCK_FRAMES);
}

void bench_bypass(void)
{
    sp1_dsp_process_stereo_block(&g_pipe, g_in_lr, g_out_i2s, SP1_BLOCK_FRAMES);
}

void bench_asrc(void)
{
    g_asrc_produced = sp1_asrc_process_stereo(
        &g_pipe, g_in_lr, SP1_BLOCK_FRAMES + 8U,
        g_asrc_out_lr, SP1_BLOCK_FRAMES, &g_asrc_consumed);
}

void bench_combined(void)
{
    g_asrc_produced = sp1_asrc_process_stereo(
        &g_pipe, g_in_lr, SP1_BLOCK_FRAMES + 8U,
        g_asrc_out_lr, SP1_BLOCK_FRAMES, &g_asrc_consumed);
    sp1_dsp_process_stereo_block(&g_pipe, g_asrc_out_lr, g_out_i2s, g_asrc_produced);
}

uint32_t bench_sizeof_pipeline(void)
{
    return (uint32_t)sizeof(sp1_dsp_pipeline_t);
}
