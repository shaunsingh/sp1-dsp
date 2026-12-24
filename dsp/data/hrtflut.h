#ifndef SP1_DATA_HRTF_H
#define SP1_DATA_HRTF_H

#include "../atmos.h"

// 2nd-order butterworth lpf at 150 hz, 48 khz
static const sp1_biquad_f32_t K_ATMOS_LFE_150 = {
    0.0000944692f, 0.0001889384f, 0.0000944692f, 1.97223373f, -0.97261161f
};

static const float K_ATMOS_DIST_SCALE[4] = { 0.0f, 0.16667f, 1.0f, 2.4f };

// shared hrtf biquads (stage 1 has b0 == 1.0f across all speakers)
static const sp1_atmos_hrtf_core_t K_ATMOS_HRTF_CORE = {
    .fl  = { { 1.4540244f, -2.3534427f, 1.0034035f, 1.2794542f, -0.5382035f },
             { 1.0000000f, -0.9929309f, 0.7682314f, 0.8011777f, -0.1604714f } },
    .fc  = { { 0.9304510f, -1.7683605f, 0.8708900f, 1.8328647f, -0.8794136f },
             { 1.0000000f, -1.0552936f, 0.8206163f, 0.6614443f, -0.3653455f } },
    .sl  = { { 1.0116887f, -1.6455444f, 0.8595295f, 1.4751618f, -0.7455339f },
             { 1.0000000f,  0.3596127f, 0.9139673f, -0.1637076f, -0.6725234f } },
    .bl  = { { 1.0116887f, -1.6455444f, 0.8595295f, 1.4751618f, -0.7455339f },
             { 1.0000000f,  0.2000000f, 0.8200000f, -0.0500000f, -0.6800000f } },
    .tfl = { { 0.7417642f, -0.2564226f, 0.2703518f, 0.7366905f, -0.6695241f },
             { 1.0000000f, -0.0463770f, 0.8378370f, -0.0544868f, -0.7035582f } },
    .fl_c  = { 0.5677206f, 0.2653236f, 0.3111574f },
    .sl_c  = { 0.7483330f, 0.0791678f, 0.0000000f },
    .bl_c  = { 0.5092159f, 0.1774235f, 0.0000000f },
    .tfl_c = { 0.5431712f, 0.2458469f, 0.0000000f },
    // tfl at 45 deg azimuth and 45 deg elevation sits 30 deg off the median plane, woodworth gives 261 us
    .itd_fl = 11U, .itd_sl = 27U, .itd_bl = 12U, .itd_tfl = 12U,
    .base_send_fl = 0.35f, .base_send_fc = 0.18f, .base_send_sl = 1.00f, .base_send_aux = 1.15f,
};

// pres b0 factored into g_fl..g_tfl so both post biquads run with b0 == 1.0f
static const sp1_atmos_prof_cfg_t K_ATMOS_PROF_DOLBY = {
    .pres  = { { 1.0000000f, -1.6203351f, 0.6774943f, 1.7004155f, -0.7603996f },
               { 1.0000000f,  0.1799934f, 0.1515296f, 0.0304750f, -0.1456553f } },
    .g_fl = 0.78f * 0.8789145f,
    .g_fc = 0.76f * 0.8789145f,
    .g_sl = 0.70f * 0.8789145f,
    .g_bl = 0.68f * 0.8789145f,
    .g_tfl = 0.68f * 0.8789145f,
    .lfe_default_db = 3.5f,
};

// same cascade as the 2.0 apple pinna: q 2 air lift at 12.5 khz, pink-noise power within 0.002 db of the old 13.96 khz spike
static const sp1_atmos_prof_cfg_t K_ATMOS_PROF_APPLE = {
    .pres  = { { 1.0000000f, -1.4908250f, 0.9216000f, 1.5209768f, -0.9146117f },
               { 1.0000000f,  0.1001597f, 0.5314205f, -0.1086982f, -0.6619717f } },
    .g_fl = 0.70795f * 0.9402278f,
    .g_fc = 0.70795f * 0.9402278f,
    .g_sl = 0.70795f * 0.9402278f,
    .g_bl = 0.70795f * 0.9402278f,
    .g_tfl = 0.70795f * 0.9402278f,
    .lfe_default_db = 0.0f,
};

#endif
