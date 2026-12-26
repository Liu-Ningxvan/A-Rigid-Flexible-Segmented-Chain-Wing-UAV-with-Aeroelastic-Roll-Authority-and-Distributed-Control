// [Chainwing Xin2] 兼容接口｜统一标量、定长容器和数学工具，使板端与主机使用一致的数据类型。
#pragma once

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <float.h>

// The NuttX target uses PX4's minimal C++ headers, without the STL.
namespace rsls
{
template<typename T, std::size_t N>
struct Array {
	T values[N];

	constexpr std::size_t size() const noexcept { return N; }
	constexpr T &operator[](std::size_t i) noexcept { return values[i]; }
	constexpr const T &operator[](std::size_t i) const noexcept { return values[i]; }
	constexpr T *data() noexcept { return values; }
	constexpr const T *data() const noexcept { return values; }
	constexpr T *begin() noexcept { return values; }
	constexpr const T *begin() const noexcept { return values; }
	constexpr T *end() noexcept { return values + N; }
	constexpr const T *end() const noexcept { return values + N; }
	constexpr T &back() noexcept { return values[N - 1]; }
	constexpr const T &back() const noexcept { return values[N - 1]; }

	constexpr T &front() noexcept { return values[0]; }
	constexpr const T &front() const noexcept { return values[0]; }

	constexpr void fill(const T &value) noexcept
	{
		for (auto &entry : values) { entry = value; }
	}

	bool operator==(const Array &other) const noexcept
	{
		for (std::size_t i = 0; i < N; ++i) {
			if (values[i] != other.values[i]) { return false; }
		}

		return true;
	}

	bool operator!=(const Array &other) const noexcept { return !(*this == other); }
};

template<typename T> void swapValues(T &a, T &b) noexcept
{
    T saved = a;
    a = b;
    b = saved;
}

template<typename T> constexpr T minValue(T a, T b) noexcept { return a < b ? a : b; }
template<typename T> constexpr T maxValue(T a, T b) noexcept { return a < b ? b : a; }
template<typename T> constexpr T clampValue(T value, T low, T high) noexcept
{
	return value < low ? low : (value > high ? high : value);
}

inline float remainderValue(float a, float b) noexcept { return ::remainderf(a, b); }
inline double remainderValue(double a, double b) noexcept { return ::remainder(a, b); }
inline float copySign(float a, float b) noexcept { return ::copysignf(a, b); }
inline double copySign(double a, double b) noexcept { return ::copysign(a, b); }
inline float expMinusOne(float a) noexcept { return ::expm1f(a); }
inline double expMinusOne(double a) noexcept { return ::expm1(a); }
inline float roundValue(float a) noexcept { return ::roundf(a); }
inline double roundValue(double a) noexcept { return ::round(a); }

template<typename In, typename Out>
void copyRange(In first, In last, Out output) noexcept
{
	for (; first != last; ++first, ++output) { *output = *first; }
}

template<typename T, std::size_t N>
void fillValues(T (&values)[N], T value) noexcept
{
	for (auto &entry : values) { entry = value; }
}
} // namespace rsls
