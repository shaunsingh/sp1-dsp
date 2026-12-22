#ifndef SP1_DATA_DYSON_H
#define SP1_DATA_DYSON_H

#include "../dsp/dsp.h"

// 4 dyson zone crinacle/harman peq slots, gras 43ag-7 raw, walkplay schemeno16 quantized
#define SP1_NUM_DEFAULT_PRESETS 4U

static const char *const g_sp1_default_preset_names[SP1_NUM_DEFAULT_PRESETS] = {
    "Dyson Zone - Crinacle DF Tilt + Bass",
    "Dyson Zone - Harman OE 2018",
    "Dyson Zone - Crinacle IEF Neutral",
    "Flat / Transparent (0 dB)",
};

static const sp1_peq_profile_t g_sp1_default_presets[SP1_NUM_DEFAULT_PRESETS] = {
    /* Slot 0 (LED 1 (Default)): Dyson Zone - Crinacle DF Tilt + Bass | 20-10k RMSE 1.68 -> 0.35 dB | peak -0.76 dB */
    {
        .preamp_db = -2.0f,
        .global_bypass = false,
        .bands = {
            { SP1_PEQ_LOW_SHELF ,    84.0f, +6.10547f, 0.863281f, true  }, /* B0 */
            { SP1_PEQ_PEAKING   ,    40.0f, -9.55078f, 0.558594f, true  }, /* B1 */
            { SP1_PEQ_PEAKING   ,   233.0f, -1.00000f, 3.042969f, true  }, /* B2 */
            { SP1_PEQ_PEAKING   ,   409.0f, -2.94531f, 1.351562f, true  }, /* B3 */
            { SP1_PEQ_PEAKING   ,   893.0f, -0.91016f, 2.343750f, true  }, /* B4 */
            { SP1_PEQ_PEAKING   ,  1531.0f, -2.82812f, 2.121094f, true  }, /* B5 */
            { SP1_PEQ_PEAKING   ,  3116.0f, +1.70312f, 4.500000f, true  }, /* B6 */
            { SP1_PEQ_PEAKING   ,  6037.0f, -3.12891f, 2.667969f, true  }, /* B7 */
            { SP1_PEQ_PEAKING   ,  7071.0f, -8.02734f, 4.000000f, true  }, /* B8 */
            { SP1_PEQ_HIGH_SHELF,  9143.0f, -3.56250f, 1.000000f, true  }, /* B9 */
        },
    },
    /* Slot 1 (LED 2): Dyson Zone - Harman OE 2018 | 20-10k RMSE 1.51 -> 0.26 dB | peak -0.93 dB */
    {
        .preamp_db = -3.0f,
        .global_bypass = false,
        .bands = {
            { SP1_PEQ_LOW_SHELF ,    86.0f, +3.52344f, 0.941406f, true  }, /* B0 */
            { SP1_PEQ_PEAKING   ,    41.0f, -7.96484f, 0.554688f, true  }, /* B1 */
            { SP1_PEQ_PEAKING   ,   238.0f, -1.17188f, 2.460938f, true  }, /* B2 */
            { SP1_PEQ_PEAKING   ,   416.0f, -1.72266f, 1.949219f, true  }, /* B3 */
            { SP1_PEQ_PEAKING   ,  1300.0f, +3.08594f, 1.269531f, true  }, /* B4 */
            { SP1_PEQ_PEAKING   ,  1509.0f, -4.72266f, 1.062500f, true  }, /* B5 */
            { SP1_PEQ_PEAKING   ,  3283.0f, +2.61328f, 4.500000f, true  }, /* B6 */
            { SP1_PEQ_PEAKING   ,  4722.0f, +3.22656f, 3.503906f, true  }, /* B7 */
            { SP1_PEQ_PEAKING   ,  6960.0f, -4.39844f, 4.000000f, true  }, /* B8 */
            { SP1_PEQ_HIGH_SHELF, 13234.0f, -10.00000f, 0.500000f, true  }, /* B9 */
        },
    },
    /* Slot 2 (LED 3): Dyson Zone - Crinacle IEF Neutral | 20-10k RMSE 3.38 -> 0.27 dB | peak -1.46 dB */
    {
        .preamp_db = -4.0f,
        .global_bypass = false,
        .bands = {
            { SP1_PEQ_LOW_SHELF ,   135.0f, -2.54297f, 1.000000f, true  }, /* B0 */
            { SP1_PEQ_PEAKING   ,    39.0f, -6.89453f, 0.613281f, true  }, /* B1 */
            { SP1_PEQ_PEAKING   ,   323.0f, -1.72656f, 0.500000f, true  }, /* B2 */
            { SP1_PEQ_PEAKING   ,   645.0f, +0.81641f, 3.066406f, true  }, /* B3 */
            { SP1_PEQ_PEAKING   ,  1130.0f, +1.24609f, 1.375000f, true  }, /* B4 */
            { SP1_PEQ_PEAKING   ,  1665.0f, -2.26172f, 1.300781f, true  }, /* B5 */
            { SP1_PEQ_PEAKING   ,  3284.0f, +2.69141f, 4.500000f, true  }, /* B6 */
            { SP1_PEQ_PEAKING   ,  4725.0f, +3.41016f, 3.289062f, true  }, /* B7 */
            { SP1_PEQ_PEAKING   ,  6957.0f, -4.23438f, 4.000000f, true  }, /* B8 */
            { SP1_PEQ_HIGH_SHELF, 14000.0f, -10.00000f, 0.500000f, true  }, /* B9 */
        },
    },
    /* Slot 3 (LED 4): Flat / Transparent (0 dB) scratch slot */
    {
        .preamp_db = 0.0f,
        .global_bypass = false,
        .bands = {
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B0 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B1 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B2 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B3 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B4 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B5 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B6 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B7 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B8 */
            { SP1_PEQ_BYPASS    ,  1000.0f, +0.00000f, 1.000000f, false }, /* B9 */
        },
    },
};

#endif
