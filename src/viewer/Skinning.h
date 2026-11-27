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
// Viewer-owned CPU linear skinning for the native renderer. Never modifies source assets.
class Skinning {
public:
    Skinning(); ~Skinning();
    void init(ovstage_instance_t *, ovstage_ordinal_t, const std::vector<fbik::Character> &);
    void update(const std::vector<fbik::Pose> &, ovstage_ordinal_t &);
private:
    struct Impl; std::unique_ptr<Impl> impl;
};
}
