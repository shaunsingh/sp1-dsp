#ifndef SP1_DATA_HRTF_H
#define SP1_DATA_HRTF_H

#include "../atmos.h"

// 2nd-order butterworth lpf at 150 hz, 48 khz
static const sp1_biquad_f32_t K_ATMOS_LFE_150 = {
    0.0000944692f, 0.0001889384f, 0.0000944692f, 1.97223373f, -0.97261161f
};

// 2nd-order butterworth high-pass at 200 hz on what the room gets, bass and low mids stay dry
static const sp1_biquad_f32_t K_ATMOS_SEND_HP = {
    0.9816582826f, -1.9633165651f, 0.9816582826f, 1.9629801013f, -0.9636530290f
};

static const float K_ATMOS_DIST_SCALE[4] = { 0.0f, 0.16667f, 1.0f, 2.4f };

// shared hrtf biquads (stage 1 has b0 == 1.0f across all speakers)
static const sp1_atmos_hrtf_core_t K_ATMOS_HRTF_CORE = {
    .fl  = { { 1.5482562f, -1.4195328f, 0.1395127f, 1.2361813f, -0.4167807f },
             { 1.0000000f, -0.7334124f, 0.5387444f, -0.0382801f, -0.3004320f } },
    .fc  = { { 0.9606402f, -1.8295878f, 0.9029469f, 1.8503487f, -0.8925536f },
             { 1.0000000f, -1.0562095f, 0.8242196f, 0.6660391f, -0.4487887f } },
    .sl  = { { 1.0116887f, -1.6455444f, 0.8595295f, 1.4751618f, -0.7455339f },
             { 1.0000000f,  0.3596127f, 0.9139673f, -0.1637076f, -0.6725234f } },
    .bl  = { { 1.0116887f, -1.6455444f, 0.8595295f, 1.4751618f, -0.7455339f },
             { 1.0000000f,  0.2000000f, 0.8200000f, -0.0500000f, -0.6800000f } },
    .tfl = { { 0.7895467f, -0.2412910f, 0.2685297f, 0.7505921f, -0.7081609f },
             { 1.0000000f, -0.0474768f, 0.8380735f, -0.0522843f, -0.7012801f } },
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
    .pres  = { { 1.0000000f, -1.6999674f, 0.7331165f, 1.7098755f, -0.7539017f },
               { 1.0000000f,  1.1057200f, 0.5768955f, -0.8227802f, -0.1278298f } },
    .g_fl = 0.78f * 0.8321083f,
    .g_fc = 0.82f * 0.8321083f,
    .g_sl = 0.70f * 0.8321083f,
    .g_bl = 0.68f * 0.8321083f,
    .g_tfl = 0.68f * 0.8321083f,
    .lfe_default_db = 0.0f,
    .rt60_s = { 0.07f, 0.12f, 0.20f }, .damp = { 0.88f, 0.85f, 0.82f },
    .wet = { 0.06f, 0.10f, 0.17f }, .dry = { 1.00f, 0.99f, 0.97f },
};

// a drier room and a flatter presence than dolby, the air above 12 khz stays
static const sp1_atmos_prof_cfg_t K_ATMOS_PROF_APPLE = {
    .pres  = { { 1.0000000f, -1.4755739f, 0.7399242f, 1.4408750f, -0.6242540f },
               { 1.0000000f, -0.8962118f, 0.0808463f, 1.1490890f, -0.4010396f } },
    .g_fl = 0.70795f * 0.9052783f,
    .g_fc = 0.76f * 0.9052783f,
    .g_sl = 0.70795f * 0.9052783f,
    .g_bl = 0.70795f * 0.9052783f,
    .g_tfl = 0.70795f * 0.9052783f,
    .lfe_default_db = 0.0f,
    .rt60_s = { 0.04f, 0.08f, 0.14f }, .damp = { 0.90f, 0.88f, 0.85f },
    .wet = { 0.035f, 0.06f, 0.10f }, .dry = { 1.000f, 0.995f, 0.980f },
};

// 2.0 studio monitors at 30 degrees, fitted to a flat centre and flat diffuse power
#define SP1_MONITOR_TAPS 6U
typedef struct {
    float shadow_b, far_hf, far_lf; // far ear over the near one: 650 hz head shadow, down to -16 db from -2 db
    float centre_send;              // share of the centre in the room, more would comb it by over 2 db
    float damp_b;                   // 6 khz wall damping
    float trim;
    sp1_biquad_f32_t side, pinna;   // -7.2 db at 1450 hz where the paths add up, -2.5 db ear notch at 8 khz
    uint16_t tap[SP1_MONITOR_TAPS]; // image sources: side wall, ceiling, front, far wall, back, back corner
    float tap_g[SP1_MONITOR_TAPS];
} sp1_monitor_cfg_t;

static const sp1_monitor_cfg_t K_MONITOR_30 = {
    .shadow_b = 0.0815656f, .far_hf = 0.1600000f, .far_lf = 0.6400000f,
    .centre_send = 0.45f,
    .damp_b = 0.5440619f,
    .trim = 1.0777053f,
    .side = { 0.9585882f, -1.8197372f, 0.8944270f, 1.8197372f, -0.8530152f },
    .pinna = { 0.9499760f, -0.7999887f, 0.6500014f, 0.7999887f, -0.5999774f },
    .tap = { 332U, 388U, 456U, 533U, 817U, 1040U },
    .tap_g = { 0.0698400f, 0.0631800f, 0.0567000f, 0.0507600f, 0.0367200f, 0.0180000f },
};

#endif
