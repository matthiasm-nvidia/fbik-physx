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
