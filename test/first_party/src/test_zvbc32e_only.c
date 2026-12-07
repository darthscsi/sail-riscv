// vclmul[h] on a hart with Zvbc32e but without Zvbc: SEW=64 is reserved.
// See the "zvbc32e_only.json" config override.

#define ZVBC 0
#include "common/test_vclmul.h"
