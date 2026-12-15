#pragma once
#include <sal.h>
#ifndef __in_range
#define __in_range(lo, hi)
#endif
#ifndef __in_ecount
#define __in_ecount(n)
#endif
#ifndef __out_ecount
#define __out_ecount(n)
#endif
#ifndef __out_ecount_opt
#define __out_ecount_opt(n)
#endif
#ifdef __cplusplus
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cfloat>
#include <cmath>
#include <algorithm>
#include <math.h>
using std::min; using std::max; using std::fpclassify;
namespace std { using ::sinf; using ::asinf; using ::acosf; using ::atanf; using ::cosf; using ::sqrtf; using ::tanf; using ::atan2f; using ::fabsf; using ::powf; using ::floorf; using ::ceilf; using ::fmodf; using ::logf; using ::expf; }
#endif
