#ifndef SP1_DATA_PRESETS_H
#define SP1_DATA_PRESETS_H

#include "../dsp.h"

#define SP1_NUM_DEFAULT_PRESETS 4U

static const char *const g_sp1_default_preset_names[SP1_NUM_DEFAULT_PRESETS] = {
#define SP1_PRESET_BEGIN(key, label, preamp) label,
#define SP1_PRESET_BAND(kind, freq, gain, q)
#define SP1_PRESET_END()
#include "presets.def"
#undef SP1_PRESET_BEGIN
#undef SP1_PRESET_BAND
#undef SP1_PRESET_END
};

static const sp1_peq_profile_t g_sp1_default_presets[SP1_NUM_DEFAULT_PRESETS] = {
#define SP1_PRESET_BEGIN(key, label, preamp) { .preamp_db = (float)(preamp), .bands = {
#define SP1_PRESET_BAND(kind, freq, gain, q) { SP1_PEQ_##kind, freq##.0f, gain##f, q##f, true },
#define SP1_PRESET_END() } },
#include "presets.def"
#undef SP1_PRESET_BEGIN
#undef SP1_PRESET_BAND
#undef SP1_PRESET_END
};

#endif
