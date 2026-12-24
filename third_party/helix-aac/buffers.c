/* ***** BEGIN LICENSE BLOCK *****
    Source last modified: $Id: buffers.c,v 1.1 2005/02/26 01:47:34 jrecker Exp $

    Portions Copyright (c) 1995-2005 RealNetworks, Inc. All Rights Reserved.

    The contents of this file, and the files included with this file,
    are subject to the current version of the RealNetworks Public
    Source License (the "RPSL") available at
    http://www.helixcommunity.org/content/rpsl unless you have licensed
    the file under the current version of the RealNetworks Community
    Source License (the "RCSL") available at
    http://www.helixcommunity.org/content/rcsl, in which case the RCSL
    will apply. You may also obtain the license terms directly from
    RealNetworks.  You may not use this file except in compliance with
    the RPSL or, if you have a valid RCSL with RealNetworks applicable
    to this file, the RCSL.  Please see the applicable RPSL or RCSL for
    the rights, obligations and limitations governing use of the
    contents of the file.

    This file is part of the Helix DNA Technology. RealNetworks is the
    developer of the Original Code and owns the copyrights in the
    portions it created.

    This file, and the files included with this file, is distributed
    and made available on an 'AS IS' basis, WITHOUT WARRANTY OF ANY
    KIND, EITHER EXPRESS OR IMPLIED, AND REALNETWORKS HEREBY DISCLAIMS
    ALL SUCH WARRANTIES, INCLUDING WITHOUT LIMITATION, ANY WARRANTIES
    OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, QUIET
    ENJOYMENT OR NON-INFRINGEMENT.

    Technology Compatibility Kit Test Suite(s) Location:
      http://www.helixcommunity.org/content/tck

    Contributor(s):

 * ***** END LICENSE BLOCK ***** */

/**************************************************************************************
    Fixed-point HE-AAC decoder
    Jon Recker (jrecker@real.com)
    February 2005

    buffers.c - allocation and deallocation of internal AAC decoder buffers
 **************************************************************************************/

/* modified: static arena allocation, zero heap usage */
#include <stddef.h>
#include <stdint.h>
#include "coder.h"

#define AAC_ALIGN8(n) (((n) + 7U) & ~7U)
#define AAC_STATIC_ARENA_BYTES (AAC_ALIGN8(sizeof(AACDecInfo)) + AAC_ALIGN8(sizeof(PSInfoBase)))

static unsigned char g_aac_static_arena[AAC_STATIC_ARENA_BYTES] __attribute__((aligned(8)));

/**************************************************************************************
    Function:    ClearBuffer

    Description: fill buffer with 0's

    Inputs:      pointer to buffer
                number of bytes to fill with 0

    Outputs:     cleared buffer

    Return:      none

    Notes:       slow, platform-independent equivalent to memset(buf, 0, nBytes)
 **************************************************************************************/
#include <string.h>
void ClearBuffer(void *buf, int nBytes) {
    /*	 int i;
    	unsigned char *cbuf = (unsigned char *)buf;

    	for (i = 0; i < nBytes; i++)
    		cbuf[i] = 0;

    	return;
    */
    memset(buf, 0, nBytes);
}

/**************************************************************************************
    Function:    AllocateBuffers

    Description: allocate all the memory needed for the AAC decoder

    Inputs:      none

    Outputs:     none

    Return:      pointer to AACDecInfo structure, cleared to all 0's (except for
                  pointer to platform-specific data structure)

    Notes:       if one or more allocations fail, function frees any buffers already
                  allocated before returning
 **************************************************************************************/
AACDecInfo *AllocateBuffersPre(void **ptr, int *sz) {
    AACDecInfo *aacDecInfo;
    size_t need_dec;
    size_t need_ps;
    size_t pad;
    uintptr_t addr;
    unsigned char *p;

    if (!ptr || !*ptr || !sz || *sz <= 0) {
        return 0;
    }

    addr = (uintptr_t)(*ptr);
    pad = (8U - (addr & 7U)) & 7U;
    need_dec = AAC_ALIGN8(sizeof(AACDecInfo));
    need_ps = AAC_ALIGN8(sizeof(PSInfoBase));
    if ((size_t)(*sz) < pad + need_dec + need_ps) {
        return 0;
    }

    p = (unsigned char *)(*ptr) + pad;
    aacDecInfo = (AACDecInfo *)(void *)p;
    p += need_dec;
    ClearBuffer(aacDecInfo, (int)sizeof(AACDecInfo));

    aacDecInfo->psInfoBase = (PSInfoBase *)(void *)p;
    p += need_ps;
    ClearBuffer(aacDecInfo->psInfoBase, (int)sizeof(PSInfoBase));

    *sz -= (int)(pad + need_dec + need_ps);
    *ptr = p;

    return aacDecInfo;
}

AACDecInfo *AllocateBuffers(void) {
    void *ptr = g_aac_static_arena;
    int sz = (int)sizeof(g_aac_static_arena);
    return AllocateBuffersPre(&ptr, &sz);
}

void FreeBuffers(AACDecInfo *aacDecInfo) {
    if (!aacDecInfo) {
        return;
    }
    if (aacDecInfo->psInfoBase) {
        ClearBuffer(aacDecInfo->psInfoBase, (int)sizeof(PSInfoBase));
    }
    ClearBuffer(aacDecInfo, (int)sizeof(AACDecInfo));
}
