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
#include "SkeletonPose.h"

namespace fbik::joints
{
using namespace MeshTools;
using viewer::skeleton::Matrix;
using viewer::skeleton::Skeleton;

struct CharacterFrame { Vec3 right, forward, up; };
enum class Kind { Fixed, Hinge, Ball };
struct Limits
{
    Kind kind = Kind::Fixed;
    float lower = 0, upper = 0, swing = 0; // Degrees; swing is the cone half-angle.
};
struct Setup
{
    Limits limits;
    Mat33 parentFrame, childFrame; // Character-space orientations in the rest pose.
};

std::string boneName(const std::string &path);
std::vector<Matrix> restPose(const Skeleton &sk);
CharacterFrame characterFrame(const Skeleton &sk, const std::vector<Matrix> &rest,
                              const std::vector<Vec3> &skin, const Matrix &characterWorld);
Setup setup(const Skeleton &sk, const std::vector<Matrix> &rest, const CharacterFrame &frame, size_t joint);
} // namespace fbik::joints
