// Added for Arches. SoftFloat's platform.h includes Spike's config.h, and the only
// setting SoftFloat reads from it is WORDS_BIGENDIAN. x86 is little-endian, so it
// stays undefined and this file is otherwise empty.
