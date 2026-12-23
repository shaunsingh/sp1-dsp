// stereo b0 == 1.0f df2t biquad, l/r interleaved
.macro BQ1_B0ONE_STEREO s_xl, s_xr, s_yl, s_yr, s_s1l, s_s2l, s_s1r, s_s2r, s_b1, s_b2, s_a1, s_a2, s_t0l, s_t0r, s_t1l, s_t1r
    vadd.f32 \s_yl,  \s_xl,  \s_s1l
    vadd.f32 \s_yr,  \s_xr,  \s_s1r
    vmul.f32 \s_t0l, \s_xl,  \s_b1
    vmul.f32 \s_t0r, \s_xr,  \s_b1
    vmul.f32 \s_t1l, \s_s1l, \s_a2
    vmul.f32 \s_t1r, \s_s1r, \s_a2
    vmul.f32 \s_s1l, \s_s1l, \s_a1
    vmul.f32 \s_s1r, \s_s1r, \s_a1
    vadd.f32 \s_s1l, \s_s1l, \s_t0l
    vadd.f32 \s_s1r, \s_s1r, \s_t0r
    vadd.f32 \s_s1l, \s_s1l, \s_s2l
    vadd.f32 \s_s1r, \s_s1r, \s_s2r
    vmul.f32 \s_t0l, \s_xl,  \s_b2
    vmul.f32 \s_t0r, \s_xr,  \s_b2
    vadd.f32 \s_s2l, \s_t1l, \s_t0l
    vadd.f32 \s_s2r, \s_t1r, \s_t0r
.endm
