#ifndef SP1_DATA_APPLE_H
#define SP1_DATA_APPLE_H

#include "../dsp/dsp.h"

// apple macos avaudioenvironmentnode hrtfhq 48khz fits (200hz-14khz, mean rmse 1.16db)
#define SP1_APPLE_HRTF_SAMPLE_RATE_HZ 48000U
#define SP1_APPLE_HRTF_NUM_BIQUADS    2U
#define SP1_APPLE_HRTF_NUM_GROUPS     5U

typedef enum {
    SP1_APPLE_HRTF_FC      = 0, /* az =   0 deg, el =  0 deg */
    SP1_APPLE_HRTF_FL_FR   = 1, /* az = ±30 deg, el =  0 deg */
    SP1_APPLE_HRTF_SL_SR   = 2, /* az = ±90 deg, el =  0 deg */
    SP1_APPLE_HRTF_BL_BR   = 3, /* az = ±135 deg, el = 0 deg */
    SP1_APPLE_HRTF_TFL_TFR = 4, /* az = ±30 deg, el = +35 deg */
} sp1_apple_hrtf_group_t;

typedef struct {
    float az_abs_deg;
    float el_deg;
    float itd_us;
    float itd_samples_f32; /* exact sub-sample cross-correlation delay @ 48 kHz */
    uint16_t itd_samples_i;/* integer sample delay for contralateral ear */
    float ipsi_rmse_db;
    float contra_rmse_db;
    sp1_biquad_f32_t ipsi[SP1_APPLE_HRTF_NUM_BIQUADS];
    sp1_biquad_f32_t contra[SP1_APPLE_HRTF_NUM_BIQUADS];
} sp1_apple_hrtf_pair_t;

static const sp1_apple_hrtf_pair_t SP1_APPLE_HRTF_PAIRS[SP1_APPLE_HRTF_NUM_GROUPS] = {
    [SP1_APPLE_HRTF_FC] = {
        .az_abs_deg      = 0.0f,
        .el_deg          = 0.0f,
        .itd_us          = 0.00f,
        .itd_samples_f32 = 0.000f,
        .itd_samples_i   = 0U,
        .ipsi_rmse_db    = 1.435f,
        .contra_rmse_db  = 1.231f,
        .ipsi = {
            { +0.66684347f, -0.06667100f, +0.00166711f, +1.42536754f, -0.73132524f },
            { +1.00000000f, -1.10465762f, +0.70262740f, -0.11752548f, -0.62970021f },
        },
        .contra = {
            { +0.65705804f, -0.77803312f, +0.42827500f, +1.45237300f, -0.78321368f },
            { +1.00000000f, -0.32119727f, +0.69024094f, -0.03279298f, -0.83825193f },
        },
    },
    [SP1_APPLE_HRTF_FL_FR] = {
        .az_abs_deg      = 30.0f,
        .el_deg          = 0.0f,
        .itd_us          = 237.17f,
        .itd_samples_f32 = 11.384f,
        .itd_samples_i   = 11U,
        .ipsi_rmse_db    = 0.948f,
        .contra_rmse_db  = 1.750f,
        .ipsi = {
            { +2.21207707f, -1.54501308f, +0.26988441f, +1.39695285f, -0.72985354f },
            { +1.00000000f, -0.92984563f, +0.65950179f, -1.13819321f, -0.32676490f },
        },
        .contra = {
            { +0.39585094f, -0.46503931f, +0.32442183f, +1.12867055f, -0.58688434f },
            { +1.00000000f, -0.32881016f, +0.88125539f, +0.19677861f, -0.84357785f },
        },
    },
    [SP1_APPLE_HRTF_SL_SR] = {
        .az_abs_deg      = 90.0f,
        .el_deg          = 0.0f,
        .itd_us          = 722.74f,
        .itd_samples_f32 = 34.691f,
        .itd_samples_i   = 35U,
        .ipsi_rmse_db    = 1.106f,
        .contra_rmse_db  = 0.524f,
        .ipsi = {
            { +0.76636484f, -0.55295517f, +0.55122976f, +1.05692527f, -0.78411746f },
            { +1.00000000f, -0.04943255f, +0.63291233f, +0.23586149f, -0.87450140f },
        },
        .contra = {
            { +0.08485823f, -0.09818034f, +0.06290756f, +1.41709842f, -0.50224286f },
            { +1.00000000f, +0.32914729f, +0.77046110f, -0.08250954f, -0.81118585f },
        },
    },
    [SP1_APPLE_HRTF_BL_BR] = {
        .az_abs_deg      = 135.0f,
        .el_deg          = 0.0f,
        .itd_us          = 358.70f,
        .itd_samples_f32 = 17.218f,
        .itd_samples_i   = 17U,
        .ipsi_rmse_db    = 1.098f,
        .contra_rmse_db  = 1.904f,
        .ipsi = {
            { +0.72408518f, -1.20301045f, +0.64921456f, +1.53992872f, -0.75544149f },
            { +1.00000000f, +0.48013398f, +0.81955527f, -0.08415205f, -0.79622342f },
        },
        .contra = {
            { +0.09579893f, -0.09394199f, +0.08240074f, +0.95838340f, -0.22971656f },
            { +1.00000000f, +0.27977499f, +0.72834737f, +0.35660226f, -0.71236396f },
        },
    },
    [SP1_APPLE_HRTF_TFL_TFR] = {
        .az_abs_deg      = 30.0f,
        .el_deg          = 35.0f,
        .itd_us          = 193.87f,
        .itd_samples_f32 = 9.306f,
        .itd_samples_i   = 9U,
        .ipsi_rmse_db    = 0.490f,
        .contra_rmse_db  = 1.122f,
        .ipsi = {
            { +1.15140036f, -2.07539561f, +0.94809676f, +1.62406667f, -0.65966197f },
            { +1.00000000f, -0.58964974f, +0.78083260f, +0.56632719f, -0.59686253f },
        },
        .contra = {
            { +0.33234396f, -0.64715571f, +0.31918314f, +1.90147718f, -0.91138318f },
            { +1.00000000f, -0.73313495f, +0.68186008f, +0.78366123f, -0.36494082f },
        },
    },
};

// 120hz 2nd-order butterworth lfe lpf @ 48khz
static const sp1_biquad_f32_t K_LFE_LPF = {
    0.0000610062f, 0.0001220124f, 0.0000610062f, +1.9777864838f, -0.9780305085f
};

// compact 1-bq ipsi fits (negated feedback)
static const sp1_biquad_f32_t K_FC_1BQ = {
    0.6949847f, -1.1254649f, 0.5653520f, 1.6775764f, -0.8786113f
};
static const sp1_biquad_f32_t K_FL_IPSI_1BQ = {
    1.2087524f, -0.3635703f, 0.7685680f, -0.0824301f, -0.6310706f
};
static const sp1_biquad_f32_t K_SL_IPSI_1BQ = {
    1.1040770f, -1.8375092f, 0.9159649f, 1.6481301f, -0.8245386f
};
static const sp1_biquad_f32_t K_BL_IPSI_1BQ = {
    0.8365095f, -1.4794515f, 0.7553492f, 1.7881239f, -0.9080399f
};
static const sp1_biquad_f32_t K_TFL_IPSI_1BQ = {
    0.8617904f, -0.8179683f, 0.1692310f, 1.1724136f, -0.4777877f
};

// compact 1-pole delta contra head-shadow fits
typedef struct {
    float g;
    float b;
    float hf;
} sp1_1pole_hs_t;

static const sp1_1pole_hs_t K_FL_CNT_1P  = { 0.5516648f, 0.3106730f, 0.3511290f };
static const sp1_1pole_hs_t K_SL_CNT_1P  = { 0.7592238f, 0.0936162f, 0.0054630f };
static const sp1_1pole_hs_t K_BL_CNT_1P  = { 0.5092159f, 0.1774235f, 0.0000000f };
static const sp1_1pole_hs_t K_TFL_CNT_1P = { 0.5147564f, 0.4248813f, 0.1248837f };

#endif
