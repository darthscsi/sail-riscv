// vclmul[h] on a hart with Zvbc but without Zvbc32e: SEW=8, 16 and 32 are
// reserved. Zvbc32e is disabled because this test does not enable the
// experimental extensions.

#define ZVBC32E 0
#include "common/test_vclmul.h"
