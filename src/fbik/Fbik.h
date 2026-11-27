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
#include <ovstage/ovstage.h>
#include <cstddef>
#include <memory>
#include <array>
#include <string>
#include <vector>

namespace fbik
{
struct InitResult
{
    size_t characters = 0, skeletons = 0, capsules = 0, leaves = 0, degenerate = 0;
    size_t joints = 0;
    size_t collapsedBones = 0; // Descendants absorbed into hand/head bodies (including leaves).
    size_t hinges = 0, fixed = 0; // Remaining connections are D6 ball joints with swing/twist limits.
    size_t connectedExclusions = 0, overlapExclusions = 0;
};

enum class VelocityPolicy { Reset, Preserve };
enum class Mode { Kinematic, Follow, Ragdoll, QuasiStatic };
inline bool usesAnimation(Mode mode) { return mode==Mode::Kinematic || mode==Mode::Follow; }
struct FollowSettings {
    // Acceleration-drive gains, shared by linear and angular tracking (1/s^2 and 1/s).
    float stiffness = 400, damping = 40;
};
// Per-character animation response. Zero stiffness disables restoring/damping drives;
// character mode, gravity and skeletal constraints are unchanged.
struct PoseResponse {
    float stiffness = 400, dampingRatio = 1;
    // Damping = 2 * dampingRatio * sqrt(stiffness); ratio 1 is nominal critical damping.
    // Throws std::runtime_error for negative/nonfinite inputs or damping overflow.
    FollowSettings driveSettings() const;
};
enum class ExclusionReason { Connected, RestOverlap };
struct CollisionExclusion {
    std::string body0, body1, bone0, bone1;
    ExclusionReason reason;
};

using Matrix4 = std::array<double,16>; // USD row-vector convention; translation in 12..14.
struct Character { std::string skeletonPath, characterPath; std::vector<std::string> joints; };
struct Pose {
    std::string skeletonPath;
    Matrix4 characterWorld;
    std::vector<Matrix4> bones; // Character-space transforms, in Character::joints order.
};
struct BodyTarget { std::string path; Matrix4 local, world; };

// Owns only generated, in-memory USD content. The caller owns the stage and
// ordinal; initialize before attaching it to physics. Shapes and joints are built
// once. updateTargets maps animation to bodies; readPoses maps physics back to bones.
class Module
{
  public:
    Module();
    ~Module();
    Module(const Module &) = delete;
    Module &operator=(const Module &) = delete;
    // Starts in Kinematic mode. Only weights strictly above minSkinWeight contribute to a shape.
    // Hands/wrists and heads absorb descendant skin and omit descendant physics joints.
    // Internal connections are fixed; named hips, shoulders, head, knees and elbows articulate.
    // Joint frames/limits use the rest pose; the physics wrapper applies fbik:swingLimit cones.
    // Each SkelRoot may author bool fbik:jointLimitsEnabled (default true), sampled
    // only during init. False frees angular ranges; anchors, hinge axes, fixed joints
    // and damping remain active. Changing this bake setting requires reinitialization.
    // Connected bodies and capsules overlapping in the rest pose are filtered once at init.
    // jointDamping is an angular velocity decay rate in 1/s; zero disables damping.
    InitResult init(ovstage_instance_t *scene, ovstage_ordinal_t &ordinal, float minSkinWeight = 0.3f,
                    float jointDamping = 5.0f);
    const std::vector<Character> &characters() const;
    const std::vector<CollisionExclusion> &collisionExclusions() const;
    std::vector<BodyTarget> updateTargets(const std::vector<Pose> &poses) const;
    // Authors a sealed control ordinal; the caller must submit it to physics before stepping.
    // A repeated mode is a no-op. Transitions release bodies awake; Preserve retains impact velocity.
    // Follow enables world-target spring joints and disables character gravity.
    // QuasiStatic disables gravity; the physics wrapper clears velocities each tick
    // on bodies tagged fbik:quasiStatic while leaving contacts and joints active.
    void setCharacterMode(const std::string &characterPath, Mode mode, ovstage_ordinal_t &ordinal,
                          VelocityPolicy velocity = VelocityPolicy::Reset);
    Mode characterMode(const std::string &characterPath) const;
    // Empty for paths that are not generated character bodies.
    std::string characterForBody(const std::string &bodyPath) const;
    // Read after physics publishes its poses. Reference poses preserve character placement
    // and local transforms of bones without bodies; update them from animation in Follow,
    // or capture them on entering Ragdoll/QuasiStatic.
    std::vector<Pose> readPoses(const std::vector<Pose> &referencePoses, ovstage_ordinal_t ordinal) const;
    void showColliders(bool visible, ovstage_ordinal_t &ordinal);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
} // namespace fbik
