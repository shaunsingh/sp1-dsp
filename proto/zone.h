#ifndef SP1_ZONE_H
#define SP1_ZONE_H

enum dyson_anc_mode {
	DYSON_ANC_NOISE_CANCELLING = 0,
	DYSON_ANC_CONVERSATION     = 1,
	DYSON_ANC_TRANSPARENCY     = 2,
	DYSON_ANC_OFF              = 3,
};

enum dyson_eq_mode {
	DYSON_EQ_ENHANCED   = 0,
	DYSON_EQ_BASS_BOOST = 1,
	DYSON_EQ_NEUTRAL    = 2,
};

enum dyson_fan_speed {
	DYSON_FAN_OFF      = 0,
	DYSON_FAN_REST     = 1,
	DYSON_FAN_LIGHT    = 2,
	DYSON_FAN_MODERATE = 3,
};

#endif
