// Copyright 2023 Robotec.AI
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

#include <cuda.h>
#include <math/Philox.hpp>
#include <gpu/kernelUtils.hpp>
#include <gpu/helpersKernels.hpp>

// Philox4x32-10 is counter-based: a state for any subsequence is set up in constant time,
// so one subsequence per thread costs no skip-ahead, unlike XORWOW.
__global__ void kSetupRandomNumberGenerator(size_t pointCount, unsigned int seed, PhiloxState* states)
{
	LIMIT(pointCount);
	/* Each thread gets same seed, a different sequence number, no offset */
	states[tid].init(seed, tid, 0);
}

void gpuSetupRandomNumberGenerator(cudaStream_t stream, size_t elementsCount, unsigned int seed, PhiloxState* outPHILOXStates)
{
	run(kSetupRandomNumberGenerator, stream, elementsCount, seed, outPHILOXStates);
}
