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
#include "Fbik.h"
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace viewer
{
class RtxView
{
  public:
    RtxView();
    ~RtxView();
    RtxView(const RtxView &) = delete;
    RtxView &operator=(const RtxView &) = delete;

    void initialize(const std::string &executableDirectory);
    // A failed load preserves the previously loaded scene whenever the SDK permits recovery.
    void load(const std::string &path, int width, int height);
    void render(const Camera &camera, int width, int height);
    void startAnimation();
    void stopAnimation();
    bool animating() const;
    double animationStart() const;
    double animationEnd() const;
    double animationTime() const;
    void seekAnimation(double seconds);
    void setAnimationLoop(bool loop);
    void setCharacterMode(const std::string &characterPath, fbik::Mode mode,
                          fbik::VelocityPolicy velocity = fbik::VelocityPolicy::Reset);
    fbik::Mode characterMode(const std::string &characterPath) const;
    bool hasAnimatedCharacters() const;
    fbik::FollowSettings followSettings() const;
    void setFollowSettings(const fbik::FollowSettings &settings);
    // Configurable SkelRoots with generated physics bodies; excludes bodyless skeletons.
    const std::vector<std::string> &characterPaths() const;
    // nullopt uses scene FollowSettings; overrides survive Reset and physics recreation.
    std::optional<fbik::PoseResponse> characterResponse(const std::string &characterPath) const;
    void setCharacterResponse(const std::string &characterPath, const fbik::PoseResponse &response);
    void clearCharacterResponse(const std::string &characterPath);
    size_t characterJointCount() const;
    Vec3 characterCenter() const;
    float characterRadius() const;
    void startSimulation();
    void stopSimulation();
    void stepSimulation();
    bool simulating() const;
    // A successful pick also prepares physics when stopped, without starting animation.
    bool beginDrag(const Camera::Ray &ray);
    // Launches from camera.pos toward the cursor's closest collision hit.
    // A miss uses cursorRay.direction. Prepares physics without starting animation.
    bool shoot(const Camera &camera, const Camera::Ray &cursorRay);
    void moveDrag(const Camera::Ray &ray);
    void endDrag();
    bool dragging() const;
    size_t boneColliderCount() const;
    const std::vector<fbik::CollisionExclusion> &collisionExclusions() const;
    size_t boneJointCount() const;
    bool boneCollidersVisible() const;
    void showBoneColliders(bool visible);
    bool loaded() const;
    const std::vector<uint8_t> &pixels() const;
    int width() const;
    int height() const;
    Vec3 center() const;
    float radius() const;
    bool zUp() const;
    const Camera *initialCamera() const;
    const std::string &path() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
} // namespace viewer
