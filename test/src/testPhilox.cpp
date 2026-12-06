// Copyright 2026 Robotec.AI
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <math/Philox.hpp>

// Known-answer vectors of Philox4x32-10 from the authors' reference test set (Random123, kat_vectors).
TEST(Philox, KnownAnswers)
{
	struct Vector
	{
		uint32_t counter[4];
		uint32_t key[2];
		uint32_t expected[4];
	};
	const Vector vectors[] = {
	    {	                                {0, 0, 0, 0},{0, 0},{0x6627e8d5, 0xe169c58d, 0xbc57ac4c, 0x9b00dbd8}        },
	    {{0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff},
	     {0xffffffff, 0xffffffff},
	     {0x408f276d, 0x41c83b0e, 0xa20bc7c6, 0x6d5451fd}},
	    {{0x243f6a88, 0x85a308d3, 0x13198a2e, 0x03707344},
	     {0xa4093822, 0x299f31d0},
	     {0xd16cfe09, 0x94fdcceb, 0x5001e420, 0x24126ea1}},
	};
	for (const auto& v : vectors) {
		uint32_t out[4];
		PhiloxState::generateBlock(v.counter, v.key, out);
		for (int i = 0; i < 4; ++i) {
			EXPECT_EQ(out[i], v.expected[i]) << "word " << i;
		}
	}
}

TEST(Philox, OffsetSkipsValues)
{
	PhiloxState stepped{}, skipped{};
	stepped.init(42, 3, 0);
	for (int i = 0; i < 9; ++i) {
		stepped.next();
	}
	skipped.init(42, 3, 9);
	for (int i = 0; i < 16; ++i) {
		EXPECT_EQ(stepped.next(), skipped.next()) << "value " << i;
	}
}

TEST(Philox, SubsequencesDiffer)
{
	PhiloxState a{}, b{};
	a.init(42, 0, 0);
	b.init(42, 1, 0);
	int equal = 0;
	for (int i = 0; i < 64; ++i) {
		equal += a.next() == b.next();
	}
	EXPECT_LT(equal, 2);
}

TEST(Philox, UniformAndNormalDistributions)
{
	constexpr int count = 1'000'000;
	PhiloxState state{};
	state.init(1234, 7, 0);

	double sum = 0.0, sumSquares = 0.0;
	float min = 2.0f, max = -1.0f;
	for (int i = 0; i < count; ++i) {
		const float u = state.uniform();
		min = std::min(min, u);
		max = std::max(max, u);
		sum += u;
	}
	EXPECT_GT(min, 0.0f);
	EXPECT_LE(max, 1.0f);
	EXPECT_NEAR(sum / count, 0.5, 0.002);

	sum = 0.0;
	for (int i = 0; i < count; ++i) {
		const double z = state.normal();
		sum += z;
		sumSquares += z * z;
	}
	const double mean = sum / count;
	const double stDev = std::sqrt(sumSquares / count - mean * mean);
	EXPECT_NEAR(mean, 0.0, 0.005);
	EXPECT_NEAR(stDev, 1.0, 0.005);
}
