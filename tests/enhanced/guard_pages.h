// Linux native tests. End each array at an inaccessible page and check
// the 64 bytes before each output for stray stores.
#pragma once
#include <cstdlib>
#include <cstring>
#include <sys/mman.h>
#include <unistd.h>

template <typename T> struct Guard
{
	size_t page = sysconf(_SC_PAGESIZE);
	size_t size;
	unsigned char *region;
	Guard(size_t n) : size((n * sizeof(T) + 64 + page - 1) / page * page)
	{
		region = (unsigned char *)mmap(nullptr, size + 2 * page, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
		if (region == MAP_FAILED) std::abort();
		writable(true);
	}
	~Guard()
	{
		munmap(region, size + 2 * page);
	}
	void writable(bool on)
	{
		if (mprotect(region + page, size, on ? PROT_READ | PROT_WRITE : PROT_READ)) std::abort();
	}
	T *get(int n)
	{
		return reinterpret_cast<T *>(region + page + size - sizeof(T) * n);
	}
	T *poison(int n)
	{
		auto p = get(n);
		std::memset((unsigned char *)p - 64, 0xcd, sizeof(T) * n + 64);
		return p;
	}
	bool matches(const T *expected, int n)
	{
		if (std::memcmp(get(n), expected, n * sizeof(T))) return false;
		for (int i = 1; i <= 64; ++i)
			if (((unsigned char *)get(n))[-i] != 0xcd) return false;
		return true;
	}
};
