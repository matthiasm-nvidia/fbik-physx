// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: LicenseRef-NvidiaProprietary
//
// NVIDIA CORPORATION, its affiliates and licensors retain all intellectual
// property and proprietary rights in and to this material, related
// documentation and any modifications thereto. Any use, reproduction,
// disclosure or distribution of this material and related documentation
// without an express license agreement from NVIDIA CORPORATION or
// its affiliates is strictly prohibited.

#pragma once
#include "Fbik.h"
namespace viewer {
// Skeleton topology and bindings are fixed for this scene; only sampled values are read per tick.
class AnimationPlayer {
  public:
    AnimationPlayer();
    ~AnimationPlayer();
    void init(ovstage_instance_t *stage, ovstage_ordinal_t ordinal, const std::vector<fbik::Character> &characters);
    std::vector<fbik::Pose> sample(ovstage_ordinal_t &ordinal, double seconds);
  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
// Samples USD and evaluates FK; physics output is never used as animation input.
std::vector<fbik::Pose> sampleAnimation(ovstage_instance_t *stage, ovstage_ordinal_t &ordinal,
                                      double seconds, const std::vector<fbik::Character> &characters);
}
