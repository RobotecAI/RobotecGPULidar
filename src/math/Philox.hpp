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

#pragma once

#include <cmath>
#include <cstdint>

#include <macros/cuda.hpp>

// Philox4x32-10 counter-based random number generator, implemented from its publication:
// J. K. Salmon, M. A. Moraes, R. O. Dror, D. E. Shaw, "Parallel Random Numbers: As Easy as 1, 2, 3", SC'11.
//
// A state is set up in constant time for any (seed, subsequence, offset), so every GPU thread can own an
// independent subsequence without skip-ahead. Each subsequence holds 2^66 values.
//
// PhiloxState is trivially copyable (plain data) so it can live in device arrays.
struct PhiloxState
{
	uint32_t counter[4];
	uint32_t key[2];
	uint32_t output[4];
	uint32_t index;    // Next unused word of output; 4 = output used up
	uint32_t hasSpare; // Box-Muller produces normals in pairs; the second one is kept here
	float spare;

	static constexpr uint32_t ROUND_MULTIPLIER_0 = 0xD2511F53u;
	static constexpr uint32_t ROUND_MULTIPLIER_1 = 0xCD9E8D57u;
	static constexpr uint32_t KEY_INCREMENT_0 = 0x9E3779B9u; // Golden ratio
	static constexpr uint32_t KEY_INCREMENT_1 = 0xBB67AE85u; // sqrt(3) - 1
	static constexpr int ROUNDS = 10;

	// Philox4x32-10 bijection: 128-bit counter -> 128 random bits under a 64-bit key.
	static HostDevFn void generateBlock(const uint32_t inCounter[4], const uint32_t inKey[2], uint32_t out[4])
	{
		uint32_t c0 = inCounter[0], c1 = inCounter[1], c2 = inCounter[2], c3 = inCounter[3];
		uint32_t k0 = inKey[0], k1 = inKey[1];
		for (int round = 0; round < ROUNDS; ++round) {
			if (round > 0) {
				k0 += KEY_INCREMENT_0;
				k1 += KEY_INCREMENT_1;
			}
			const uint64_t product0 = static_cast<uint64_t>(ROUND_MULTIPLIER_0) * c0;
			const uint64_t product1 = static_cast<uint64_t>(ROUND_MULTIPLIER_1) * c2;
			const uint32_t hi0 = static_cast<uint32_t>(product0 >> 32), lo0 = static_cast<uint32_t>(product0);
			const uint32_t hi1 = static_cast<uint32_t>(product1 >> 32), lo1 = static_cast<uint32_t>(product1);
			c0 = hi1 ^ c1 ^ k0;
			c1 = lo1;
			c2 = hi0 ^ c3 ^ k1;
			c3 = lo0;
		}
		out[0] = c0;
		out[1] = c1;
		out[2] = c2;
		out[3] = c3;
	}

	// Same seed + different subsequence = independent streams; offset skips that many 32-bit values.
	HostDevFn void init(uint64_t seed, uint64_t subsequence, uint64_t offset)
	{
		key[0] = static_cast<uint32_t>(seed);
		key[1] = static_cast<uint32_t>(seed >> 32);
		const uint64_t block = offset / 4;
		counter[0] = static_cast<uint32_t>(block);
		counter[1] = static_cast<uint32_t>(block >> 32);
		counter[2] = static_cast<uint32_t>(subsequence);
		counter[3] = static_cast<uint32_t>(subsequence >> 32);
		generateBlock(counter, key, output);
		index = static_cast<uint32_t>(offset % 4);
		hasSpare = 0;
		spare = 0.0f;
	}

	// Uniformly distributed 32-bit value.
	HostDevFn uint32_t next()
	{
		if (index >= 4) {
			// Increment the low 64 bits of the counter; the high 64 bits hold the subsequence.
			if (++counter[0] == 0) {
				++counter[1];
			}
			generateBlock(counter, key, output);
			index = 0;
		}
		return output[index++];
	}

	// Uniformly distributed float in (0, 1]: never 0, so it is safe for log().
	HostDevFn float uniform() { return (static_cast<float>(next()) + 1.0f) * 2.3283064365386963e-10f; } // 2^-32

	// Standard normal N(0, 1) by the Box-Muller transform.
	HostDevFn float normal()
	{
		if (hasSpare) {
			hasSpare = 0;
			return spare;
		}
		const float radius = sqrtf(-2.0f * logf(uniform()));
		const float angle = 6.2831853071795865f * uniform(); // 2 * pi
		spare = radius * sinf(angle);
		hasSpare = 1;
		return radius * cosf(angle);
	}
};
