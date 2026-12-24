#ifndef SP1_DATA_PRESETS_H
#define SP1_DATA_PRESETS_H

#include "../dsp.h"

#define SP1_NUM_DEFAULT_PRESETS 4U

// empty-nvs defaults are flat; user curves live in sp.fnl and are written with spcli apply
static const sp1_peq_profile_t g_sp1_default_presets[SP1_NUM_DEFAULT_PRESETS] = {
    { .preamp_db = 0.0f },
    { .preamp_db = 0.0f },
    { .preamp_db = 0.0f },
    { .preamp_db = 0.0f },
};

#endif
