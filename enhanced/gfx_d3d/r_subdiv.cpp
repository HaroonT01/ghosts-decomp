// P0133. Prepare regular patch flags before the first subdivision buffer upload.
#include "gfx_d3d/r_xsurface.h"
#include "qcommon/dvar.h"
#include "simd/cpu.h"
#include <immintrin.h>

extern const dvar_t *r_loadForRenderer;

// P0148. Bits 8 and 9 select the byte to put in bits 16..23.
__attribute__((target("avx2")))
static inline __m256i R_ExpandPatchFlags(__m256i input)
{
	const __m256i v = _mm256_and_si256(input, _mm256_set1_epi32(0x3ff));
	const __m256i table = _mm256_set1_epi32(0x55441100);
	const __m256i expanded = _mm256_shuffle_epi8(table, _mm256_srli_epi32(v, 8));
	return _mm256_or_si256(v, _mm256_slli_epi32(expanded, 16));
}

__attribute__((target("avx2")))
static void R_ConvertPatchFlags(unsigned int *flags, unsigned int count)
{
	// Preload the last eight flags. For a partial block the overlapping
	// lanes then use identical input without reading past the allocation.
	unsigned int *last = flags + count - 8;
	const __m256i tail = _mm256_loadu_si256((const __m256i *)last);
	while (last - flags >= 32u)
	{
#pragma GCC unroll 4
		for (unsigned i = 0; i < 32; i += 8)
		{
			const __m256i v = _mm256_loadu_si256((const __m256i *)(flags + i));
			_mm256_storeu_si256((__m256i *)(flags + i), R_ExpandPatchFlags(v));
		}
		flags += 32;
	}
	while (flags < last)
	{
		const __m256i v = _mm256_loadu_si256((const __m256i *)flags);
		_mm256_storeu_si256((__m256i *)flags, R_ExpandPatchFlags(v));
		flags += 8;
	}
	_mm256_storeu_si256((__m256i *)last, R_ExpandPatchFlags(tail));
}

// Store 1401B3DC0. sub_1401B4100 converts flags only for the first
// level before setting the shared flag, then builds buffers for every level.
void sub_1401B3DC0(XSurfaceSubdivInfo **, XSurface *surf)
{
	XSurfaceSubdivInfo *info = surf->subdiv;
	if (surf->subdivLevelCount && r_loadForRenderer->current.enabled && !(info->flags & 4))
	{
		XSurfaceSubdivLevel *level = info->levels;
		if (level->regularPatchCount >= 16 && IW6_HasAVX2())
		{
			R_ConvertPatchFlags(level->regularPatchFlags, level->regularPatchCount);
			info->flags |= 4;
		}
	}
	sub_1401B4100(surf);
}
