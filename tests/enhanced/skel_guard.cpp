// P0143. Exercise four-bone fallback at the very end of a wide skeleton.
// Place each input and output at its own guard page, including partial masks.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include "guard_pages.h"
#include "enhanced/xanim/dobj_skel.cpp"

void Original(const XModel *, DSkel *, int, int *, const int *, const int *);

static unsigned bit(int i) { return 0x80000000u >> (i & 31); }

int main()
{
	if (!IW6_HasAVX2()) return 77;
	Guard<DObjAnimMat> actual(256);
	Guard<unsigned char> offsets(256);
	Guard<float> trans(3*256);
	Guard<int> calc(8), control(8), world(8);
	DObjAnimMat initial[256], ref[256];
	int refCalc[8], refControl[8], refWorld[8];
	std::mt19937 rng(143);
	unsigned cases = 0;
	const unsigned qnan = 0x7fc00143;
	for (int tail = 4; tail <= 7; ++tail)
	for (int prefix : {12,16,36,40})
	for (int shift = 0; shift <= 32; ++shift)
	for (int pattern = 0; pattern < 10; ++pattern)
	{
		const int n = prefix + tail;
		const int first = shift == 32 ? 256 - n : shift + 1;
		const int end = first + n, words = (end+31)/32, start = first + prefix;
		XModel model = {};
		model.numBones = n+1;
		model.numRootBones = 1;
		model.scale = 1.125f;
		offsets.writable(true);
		trans.writable(true);
		model.parentList = offsets.get(n);
		model.trans = trans.get(3*n);
		for (int j = 0; j < n; ++j)
		{
			model.parentList[j] = j+1;
			for (int k = 0; k < 3; ++k) model.trans[3*j+k] = int(rng()) * 0x1p-27f;
		}
		for (int j = 0; j < end; ++j)
		{
			auto &m = initial[j];
			float len = 0;
			for (float &v : m.quat) { v = int(rng()) * 0x1p-31f; len += v*v; }
			for (float &v : m.quat) v /= std::sqrt(len);
			for (float &v : m.trans) v = int(rng()) * 0x1p-27f;
			m.transWeight = 2;
		}
		// Interrupt an eight with one dependency in its upper half, reject a
		// batch on NaN, or force the tail to consume a pending parent's result.
		if (pattern < 4) model.parentList[prefix + pattern] = pattern + 1;
		else if (pattern == 4) std::memcpy(&initial[start-1].trans[2], &qnan, 4);
		else if (pattern == 5) std::memcpy(&initial[start-1].quat[2], &qnan, 4);
		else for (int j = 0; j < tail; ++j) model.parentList[prefix+j] = j+1;
		offsets.writable(false);
		trans.writable(false);
		if (SkelWidth(model.parentList, n) != 8) return 2;
		int *c = calc.poison(words), *ctrl = control.poison(words), *w = world.poison(words);
		DObjAnimMat *got = actual.poison(end);
		for (int kind = 0; kind < 5; ++kind)
		for (int mask = 0; mask < (1 << tail); ++mask)
		{
			std::fill_n(c, words, -1);
			std::fill_n(c, first/32, 0);
			c[first/32] &= ~0u >> (first & 31);
			std::fill_n(ctrl, words, 0);
			std::fill_n(w, words, 0);
			std::fill_n(model.noScalePartBits, 8, 0u);
			if (pattern == 6) ctrl[(start-1)/32] |= bit(start-1);
			if (pattern == 7) w[(start-1)/32] |= bit(start-1);
			if (pattern == 8) model.noScalePartBits[(start-1)/32] |= bit(start-1);
			if (pattern == 9) c[(start-1)/32] &= ~bit(start-1);
			for (int j = 0; j < tail; ++j)
			{
				if (!(mask & (1 << j))) continue;
				const int i = start+j, k = kind == 4 ? (j+mask)%4 : kind;
				if (k == 0) c[i/32] &= ~bit(i);
				if (k == 1) ctrl[i/32] |= bit(i);
				if (k == 2) w[i/32] |= bit(i);
				if (k == 3) model.noScalePartBits[i/32] |= bit(i);
			}
			std::copy_n(c, words, refCalc);
			std::copy_n(ctrl, words, refControl);
			std::copy_n(w, words, refWorld);
			std::copy_n(initial, end, got);
			std::copy_n(initial, end, ref);
			DSkel skel = {};
			skel.mat = ref;
			Original(&model, &skel, first, refCalc, refControl, refWorld);
			skel.mat = got;
			CalcSkelNonRootBones(&model, &skel, first, c, ctrl, w);
			if (!actual.matches(ref, end) || !calc.matches(refCalc, words) ||
			    !control.matches(refControl, words) || !world.matches(refWorld, words))
			{
				std::printf("n=%d tail=%d first=%d pattern=%d kind=%d mask=%x\n", n,tail,first,pattern,kind,mask);
				return 1;
			}
			++cases;
		}
	}
	std::printf("%u guarded skeleton comparisons passed\n", cases);
}
