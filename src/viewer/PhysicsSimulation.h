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
#include "StageData.h"
#include "Fbik.h"
#include "CameraMath.h"
#include <memory>
#include <optional>

namespace viewer
{
// Process runtime must outlive all simulations and be initialized before USD population.
class PhysicsRuntime
{
  public:
    PhysicsRuntime();
    ~PhysicsRuntime();
    PhysicsRuntime(const PhysicsRuntime &) = delete;
    PhysicsRuntime &operator=(const PhysicsRuntime &) = delete;
};

class PhysicsSimulation
{
  public:
    PhysicsSimulation(ovstage_instance_t *stage, ovstage_ordinal_t ordinal);
    ~PhysicsSimulation();
    PhysicsSimulation(const PhysicsSimulation &) = delete;
    PhysicsSimulation &operator=(const PhysicsSimulation &) = delete;
    void setKinematicTargets(const std::vector<fbik::BodyTarget> &targets, ovstage_ordinal_t &ordinal);
    // Updates spring goals only; never writes simulated body transforms.
    void setFollowTargets(const std::vector<fbik::BodyTarget> &targets, bool discontinuity = false);
    // Scene fallback; characters with explicit responses retain their own gains.
    void setFollowSettings(const fbik::FollowSettings &settings);
    // Applies on the next step without changing poses, velocity, targets or mode.
    // Unknown/bodyless character paths and invalid parameters throw without changing settings.
    void setCharacterResponse(const std::string &characterPath, const fbik::PoseResponse &response);
    void clearCharacterResponse(const std::string &characterPath);
    // Consume only a dedicated, sealed input ordinal (e.g. Module::setCharacterMode).
    void applyControlChanges(ovstage_ordinal_t ordinal);
    // Advances 1/60 s; active Follow drives use four internal constraint/contact steps.
    // A viewer may defer output across catch-up ticks, then publish once before rendering/control changes.
    void step(ovstage_ordinal_t &ordinal, bool publishOutput = true);
    void publish(ovstage_ordinal_t &ordinal);
    // After external hierarchy edits, restore native world poses at the next publication.
    void invalidatePublishedPoses();
    struct Contact { std::string body0, body1; };
    // Contact starts from the last completed step; storage is replaced on the next step.
    const std::vector<Contact> &contacts() const;
    bool isProjectile(const std::string &bodyPath) const;
    void stop(ovstage_ordinal_t &ordinal);
    // Creates a temporary dynamic sphere at origin, launched along direction.
    // Returns its stage path. Defaults: radius 0.15 m, mass 5 kg, speed 20 m/s.
    // stop() removes all shots; positions and directions use world/stage coordinates.
    std::string shoot(Vec3 origin, Vec3 direction, ovstage_ordinal_t &ordinal);
    // Closest collision surface, including static objects. Does not start or end a drag.
    std::optional<Vec3> pickPoint(Vec3 origin, Vec3 direction);
    bool beginDrag(Vec3 origin, Vec3 direction, ovstage_ordinal_t &ordinal);
    void moveDrag(Vec3 origin, Vec3 direction, ovstage_ordinal_t &ordinal);
    void endDrag(ovstage_ordinal_t &ordinal);
    bool dragging() const;
    static constexpr float timeStep = 1.0f / 60.0f;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
} // namespace viewer
