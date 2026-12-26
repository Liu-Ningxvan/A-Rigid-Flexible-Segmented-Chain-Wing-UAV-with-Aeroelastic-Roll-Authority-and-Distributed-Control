// [Chainwing Xin2] 仅正的、已发现且落在物理数组内的 1 基编号可以解引用。
#pragma once

namespace airspeed_selection
{
constexpr bool physical(int index, int detected, int capacity)
{
	return index >= 1 && index <= detected && index <= capacity;
}
} // namespace airspeed_selection
