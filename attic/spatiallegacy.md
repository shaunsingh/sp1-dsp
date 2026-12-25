# legacy 2.0 dolby spatial

status: retired. `dolby` in `2.0` was an adaptive mid/side upmixer with a presence peak. it is now a fixed pair of studio monitors at `±30°` (`process_monitor` in `dsp/spatial.c`). `apple` still uses the engine described here, and the surround bed keeps its own dolby profile.

## why it went

- the `3.7 kHz` ear gain sat on every source, the centre too: mono ripple `200 Hz - 4 kHz` was `6.61 dB`, on top of whatever the headphone eq had just made flat
- side gains widened the picture by level alone, a hard-panned source had no delay between the ears (`0 us`)
- the room was a feedback delay network `50 dB` under the music, compiled out of the firmware for its `8.6k` cycles a block, so nothing was left to put the sound outside the head

| | legacy | monitor |
| --- | --- | --- |
| mono ripple `200 Hz - 4 kHz` | `6.61 dB` | `1.58 dB` |
| `IACC` sub-bass | `0.907` | `0.952` |
| delay, hard-panned | `0 us` | `271 us` |
| reflections `5-25 ms` | none in the firmware | `-24.6 dB` |

## constants

```c
static const sp1_spatial_cfg_t SP1_CFG_DOLBY = {
    .side_gain  = { 1.92f, 1.24f, 1.44f },
    .mid_gain   = { 0.80f, 0.96f, 0.94f },
    .ap_g       = 0.30f,
    .er_wet     = 0.030f,
    .fdn_wet    = 0.042f,
    .fdn_g      = { 0.5f * 0.86f, 0.5f * 0.79f, 0.5f * 0.71f, 0.5f * 0.60f },
    .fdn_damp_b = 0.52f,
    .out_trim   = 0.968f,
    .pinna_g    = 0.9436939f,
    .sub_gain   = 1.15f,
    // 3.7 khz ear gain, then a q 3 air lift at 13.08 khz
    .pinna = {
        { 1.0f, -1.3491508f, 0.5594663f, 1.4992496f, -0.7104732f },
        { 1.0f, 0.2356979f, 0.6758705f, -0.2465716f, -0.7531855f },
    },
};
```

## logic

1. split at `160 Hz` (second order linkwitz-riley), then first order at `850 Hz` and `3.8 kHz`
2. below `160 Hz` both ears get the sum, scaled so the power of the bass stays the same, times `sub_gain`
3. per band, `mid_gain` on the sum and `side_gain` on the difference. a hard-panned band takes up to `30 %` off the extra side gain, width scales it from `0.4` to `1`
4. coherence and pan per band come from `40 ms` averages, read every eighth sample
5. a `37` sample allpass with opposite signs left and right, up to `ap_g` for uncorrelated input and a fifth of it for mono
6. two reflections at `2.85` and `4.73 ms` and a four line feedback delay network, only without `SP1_SPATIAL_NO_REVERB`
7. two ear biquads with `b0 == 1`, their gain folded into `pinna_g`

to run it again, add the block to `dsp/spatial.c`, select it in `process_spatial_engine` by mode, and send `SP1_SPATIAL_DOLBY` there from `process_wet`.
