#ifndef SP1_AACRAM_H
#define SP1_AACRAM_H

// forced into the helix sources: declares what every aac frame runs again, in ram
#include "coder.h"
#include "bitstream.h"

#define SP1_AACRAM __attribute__((section(".ramfunc.text")))

SP1_AACRAM unsigned int GetBits(BitStreamInfo *bsi, int nBits);
SP1_AACRAM void AdvanceBitstream(BitStreamInfo *bsi, int nBits);
SP1_AACRAM void DCT4(int tabidx, int *coef, int gb);
SP1_AACRAM void R4FFT(int tabidx, int *x);
SP1_AACRAM int DecodeNoiselessData(AACDecInfo *aacDecInfo, unsigned char **buf, int *bitOffset, int *bitsAvail,
				   int ch);
SP1_AACRAM int DecodeHuffmanScalar(const signed short *huffTab, const HuffInfo *huffTabInfo, unsigned int bitBuf,
				   signed int *val);

SP1_AACRAM static void R4Core(int *x, int bg, int gp, int *wtab);
SP1_AACRAM static void UnpackQuads(BitStreamInfo *bsi, int cb, int nVals, int *coef);
SP1_AACRAM static void UnpackPairsNoEsc(BitStreamInfo *bsi, int cb, int nVals, int *coef);
SP1_AACRAM static void UnpackPairsEsc(BitStreamInfo *bsi, int cb, int nVals, int *coef);

#endif
