// vclmul[h] on a hart with Zvbc32e and ELEN=32, which cannot implement Zvbc.
// See the "elen_32.json" config override.

#define ZVBC 0
#include "common/test_vclmul.h"
