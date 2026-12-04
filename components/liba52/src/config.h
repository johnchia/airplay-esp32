/* Written for the ESP-IDF build of liba52 0.7.4; replaces autoconf's
 * generated config.h. The targets are little-endian, the decoder's output
 * is float (sample_t), and plain malloc() is aligned well enough. */
#pragma once

#undef LIBA52_DJBFFT
#undef LIBA52_DOUBLE
#undef WORDS_BIGENDIAN
#undef HAVE_MEMALIGN
#define RETSIGTYPE void
