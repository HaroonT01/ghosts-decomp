// Exercise the enhanced surface walks and CPU feature dispatch as compiled.
// Unicorn checks the original EXE against SSE. Here the single-bone path is
// the reference for the matrices and dual quaternions handed to the renderer.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>
#define __forceinline inline __attribute__((always_inline))
#include "axis.inl"
#include "../../enhanced/gfx_d3d/r_model_skin.cpp"

DxGlobals dx;
GfxBuffers gfxBuf;
struct GfxBackEndData
{
	unsigned char pad[0x150C48];
	GfxSkinBuffer *skin;
};
static GfxSkinBuffer upload, commands;
static GfxBackEndData frame;
GfxBackEndData *frontEndDataOut = &frame;

// A rigid surface with two children primes the range shared by two meshes.
struct Record { GfxModelSkinnedSurface surface; unsigned char pad[8]; };
static_assert(sizeof(Record) == 0x38);
static struct
{
	Record rigid;
	unsigned char children[2 * 0x20];
	Record meshes[3];
} stream;
static XSurface meshes[3];
static GfxPackedVertex verts[3], cache[3];
static DObjAnimMat base[2][128], pose[SKINNED_BONE_LIMIT];
static SkinXModelCmd cmd;
static GfxSkinSurface surfaces[3];
struct Bones
{
	DObjSkelMat m[128];
	DObjSkelDQ q[128];
};
alignas(16) static Bones expected[2], actual[2];
static int streamSize, drawn, allocated, requested, submitted, hair, lookedUp, finished;
enum Failure { None, BonesFull, CommandsFull, ListFull };
static Failure failure;

static bool active(int bone)
{
	return cmd.surfacePartBits[bone / 32] & (0x80000000u >> (bone % 32));
}

void R_SkinXSurfaceWeightDQB(const GfxPackedVertex *in, const XSurface *mesh, const DObjSkelMat *m,
                             const DObjSkelDQ *q, GfxPackedVertex *out)
{
	assert(drawn < 3 && mesh == meshes + drawn && in == verts + drawn && out == cache + drawn);
	const auto &range = stream.meshes[drawn].surface.base;
	const auto &ref = expected[drawn == 2];
	// The CPU stack arrays leave masked slots uninitialized.
	for (int i = 0; i < range.modelBoneCount; ++i)
		if (active(range.modelBoneIndex + i))
		{
			assert(!memcmp(m + i, ref.m + i, sizeof(*m)));
			assert(!memcmp(q + i, ref.q + i, sizeof(*q)));
		}
	++drawn;
}

void *sub_1401AC080(GfxSkinBuffer *buffer, int bytes, int alignment)
{
	assert(buffer == &upload && alignment == 16 && allocated < 2);
	const int model = allocated++;
	assert(bytes == int(sizeof(DObjSkelDQ)) * stream.meshes[2 * model].surface.base.modelBoneCount);
	return model && failure == BonesFull ? nullptr : actual[model].q;
}

int sub_1401AAE60() { return hair != 0; }

DObjSkelMat *sub_1401AFA60(unsigned short entity)
{
	assert(entity == 37 && lookedUp < 2);
	const int model = lookedUp++;
	return hair == 2 ? actual[model].m : nullptr;
}

void sub_1401AF310(unsigned short entity, int count)
{
	assert(entity == 37 && finished < lookedUp);
	assert(count == stream.meshes[2 * finished].surface.base.modelBoneCount);
	if (hair == 2)
		assert(!memcmp(actual[finished].m, expected[finished].m, sizeof(actual[0].m)));
	++finished;
}

void *sub_1401AC040(GfxSkinBuffer *buffer, int bytes)
{
	assert(buffer == &commands && bytes == sizeof(GfxSkinSurface) && requested < 3);
	const int i = requested++;
	return i == 1 && failure == CommandsFull ? nullptr : surfaces + i;
}

bool sub_1401ABF80(GfxSkinBuffer *buffer, int list, GfxSkinSurface *s)
{
	assert(buffer == &upload && !list && submitted < 3 && s == surfaces + submitted);
	const int i = submitted++, model = i == 2;
	assert(s->xsurf == meshes + i && s->skinnedCachedOffset == int(i * sizeof(GfxPackedVertex)));
	assert(s->boneCount == stream.meshes[i].surface.base.modelBoneCount && s->bones == actual[model].q);
	assert(!memcmp(s->bones, expected[model].q, sizeof(actual[0].q)));
	return i != 1 || failure != ListFull;
}

static void checkGPU(Failure fail)
{
	failure = fail;
	allocated = requested = submitted = lookedUp = finished = 0;
	memset(actual, 0xcd, sizeof actual);
	memset(surfaces, 0, sizeof surfaces);
	bool ok = sub_14063FB50(&upload, cmd.modelSurfs, streamSize, pose, cmd.surfacePartBits, cmd.surfCount, 37);
	assert(ok == (fail == None));
	assert(allocated == (ok || fail == BonesFull ? 2 : 1));
	assert(requested == (ok ? 3 : 2) && submitted == (ok ? 3 : fail == CommandsFull ? 1 : 2));
	assert(finished == lookedUp && finished == (hair ? (ok ? 2 : 1) : 0));
	Bones untouched;
	memset(&untouched, 0xcd, sizeof untouched);
	for (int j = 0; j < 2; ++j)
	{
		const auto &ref = !j || ok ? expected[j] : untouched;
		assert(!memcmp(actual[j].q, ref.q, sizeof ref.q));
		assert(!memcmp(actual[j].m, hair == 2 ? ref.m : untouched.m, sizeof ref.m));
	}
}

int main()
{
	frame.skin = &commands;
	gfxBuf.skinnedCacheLockAddr = reinterpret_cast<unsigned char *>(cache);
	cmd.mat = pose;
	std::mt19937 rng(123);
	const bool avx2 = IW6_HasAVX2();
	for (int k = 0; k < 256; ++k)
	{
		for (auto &p : pose)
		{
			float norm = 0;
			for (float &x : p.quat) { x = int(rng()) * 0x1p-31f; norm += x*x; }
			p.transWeight = 2 / norm;
			for (float &x : p.trans) x = int(rng()) * 0x1p-23f;
		}
		for (int &b : cmd.surfacePartBits)
			b = k % 4 == 0 ? -1 : k % 4 == 1 ? 0 : k % 4 == 2 ? 0x55555555 : int(rng());
		memset(expected, 0xcd, sizeof expected);
		for (int j = 0; j < 2; ++j)
		{
			// The CPU reuses the first range for a shorter prefix. The GPU
			// must allocate again when only the count changes.
			const bool prefixOnly = j && k >= 192;
			const int first = j && !prefixOnly ? 126 : k / 4 % 32;
			const int count = !j ? 1 + k / 4 : prefixOnly ? 16 : 128;
			for (int i = 0; i < count; ++i)
			{
				base[j][i] = pose[253 - i];
				if (active(first + i))
					R_SkinBone(&base[j][i], &pose[first+i], &expected[j].m[i], &expected[j].q[i]);
			}
			auto &range = stream.meshes[j * 2].surface.base;
			range.modelBasePoseMat = base[j];
			range.modelBoneIndex = first;
			range.modelBoneCount = count;
		}
		stream.meshes[1] = stream.meshes[0];
		for (int i = 0; i < 3; ++i)
		{
			auto &s = stream.meshes[i].surface;
			s.xsurf = meshes + i;
			meshes[i].verts0.packedVerts0 = verts + i;
			s.base.skinnedCachedOffset = i * sizeof(GfxPackedVertex);
		}
		stream.rigid = stream.meshes[0];
		stream.rigid.surface.base.skinnedCachedOffset = -5;
		// Make accidental recomputation of the shared range observable.
		stream.meshes[0].surface.base.modelBasePoseMat = pose;
		stream.meshes[1].surface.base.modelBasePoseMat = pose;

		// An odd number of four-byte markers misaligns the following header.
		// The trailing marker has no space for any additional fields.
		const int skip = -3, prefix = k % 3;
		streamSize = sizeof stream + (prefix + 1) * sizeof skip;
		std::vector<unsigned char> bytes(streamSize);
		for (int i = 0; i < prefix; ++i)
			memcpy(bytes.data() + i * sizeof skip, &skip, sizeof skip);
		memcpy(bytes.data() + prefix * sizeof skip, &stream, sizeof stream);
		memcpy(bytes.data() + streamSize - sizeof skip, &skip, sizeof skip);
		cmd.modelSurfs = bytes.data();
		cmd.surfCount = 5 + prefix;
		for (int path = 0; path <= int(avx2); ++path)
		{
			iw6Avx2State = path ? 0 : -1;
			drawn = 0;
			dx.deviceLost = true;
			R_SkinXModelCmd(&cmd);
			assert(!drawn);
			dx.deviceLost = false;
			R_SkinXModelCmd(&cmd);
			assert(drawn == 3 && iw6Avx2State == (path ? 1 : -1));
			iw6Avx2State = path ? 0 : -1;
			for (hair = 0; hair < 3; ++hair)
				for (auto fail : {None, BonesFull, CommandsFull, ListFull})
					checkGPU(fail);
			assert(iw6Avx2State == (path ? 1 : -1));
		}
	}
	printf("256 skinning streams per path, SSE%s, CPU and GPU commands passed\n", avx2 ? " + AVX2" : "");
}
