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
#include "Camera.h"
#include "StageData.h"
#include <optional>

namespace viewer
{
inline constexpr const char *cameraAttributeNames[] = {"projection",
                                                       "focalLength",
                                                       "horizontalAperture",
                                                       "verticalAperture",
                                                       "horizontalApertureOffset",
                                                       "verticalApertureOffset",
                                                       "clippingRange"};

struct StageCamera
{
    std::string path;
    Camera camera;
};
// Called before the viewer adds its own camera. First usable camera by USD path wins.
std::optional<StageCamera> readStageCamera(ovstage_instance_t *stage, ovstage_ordinal_t ordinal);
std::optional<StageCamera> readStageCamera(const stage::Snapshot &snapshot);
} // namespace viewer
