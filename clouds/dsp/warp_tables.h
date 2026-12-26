// Lookup tables and oversampling filters for the Warp mode (see
// gen_warp_tables.py). The tables come from Mutable Instruments Warps.

#ifndef CLOUDS_DSP_WARP_TABLES_H_
#define CLOUDS_DSP_WARP_TABLES_H_

namespace clouds {

const int kWarpSrcTaps = 48;

// The sine table is the stock one (lut_sin in clouds/resources.h): the same 1281 values.
extern const float warp_lut_xfade_in[257];
extern const float warp_lut_xfade_out[257];
extern const float warp_lut_bipolar_fold[4097];
extern const float warp_lut_midi_to_f_high[256];
extern const float warp_lut_midi_to_f_low[256];

extern const float warp_src_up_2[kWarpSrcTaps];
extern const float warp_src_down_2[kWarpSrcTaps];
extern const float warp_src_up_4[kWarpSrcTaps];
extern const float warp_src_down_4[kWarpSrcTaps];
extern const float warp_src_up_6[kWarpSrcTaps];
extern const float warp_src_down_6[kWarpSrcTaps];

}  // namespace clouds

#endif  // CLOUDS_DSP_WARP_TABLES_H_
