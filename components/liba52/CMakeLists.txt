# liba52 0.7.4 (GPL-2.0-or-later), the AC-3 decoder from a52dec, unmodified
# apart from src/config.h. See README.md.
idf_component_register(
    SRCS "src/bit_allocate.c" "src/bitstream.c" "src/downmix.c"
         "src/imdct.c" "src/parse.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src")

# Twenty-year-old C: silence it rather than edit it. -O2 because the decode
# load is one of the things the link test measures.
target_compile_options(${COMPONENT_LIB} PRIVATE -w -O2)
