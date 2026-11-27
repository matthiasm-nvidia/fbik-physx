// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: LicenseRef-NvidiaProprietary
//
// NVIDIA CORPORATION, its affiliates and licensors retain all intellectual
// property and proprietary rights in and to this material, related
// documentation and any modifications thereto. Any use, reproduction,
// disclosure or distribution of this material and related documentation
// without an express license agreement from NVIDIA CORPORATION or
// its affiliates is strictly prohibited.

#include "Fbik.h"
#include "StageData.h"
#include "SkeletonPose.h"
#include "JointSetup.h"
#include "CollisionFiltering.h"
#include <ovx/path_dictionary/path_dictionary_utils.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace fbik
{
namespace
{
namespace st = viewer::stage;
using namespace MeshTools;
using namespace viewer::skeleton;
void populationWait(ovstage_instance_t *stage, ovstage_population_enqueue_result_t op)
{
    st::check(op.status);
    ovstage_population_op_wait_result_t result{};
    const auto status = ovstage_population_wait_op(stage, op.op_index, OVSTAGE_TIMEOUT_INFINITE, &result);
    if (result.error_op_id_count)
    {
        const auto error = ovstage_population_get_last_op_error(result.error_op_ids[0]);
        throw std::runtime_error("FBIK USD: " + std::string(error.ptr, error.length));
    }
    st::check(status);
}
std::string quote(const std::string &s)
{
    std::string result = "\"";
    for (char c : s) { if (c == '"' || c == '\\') result += '\\'; result += c; }
    return result + '"';
}
void vector(std::ostream &out, const Vec3 &v) { out << '(' << v.x << ',' << v.y << ',' << v.z << ')'; }
void pose(std::ostream &out, const Vec3 &p, const Quat &q)
{
    out << "double3 xformOp:translate = "; vector(out, p);
    out << "\nquatf xformOp:orient = (" << q.w << ',' << q.x << ',' << q.y << ',' << q.z << ")\n";
}
Vec3 boneDirection(const Skeleton &sk, size_t joint, float epsilon)
{
    const auto bone=sk.toCharacter*sk.jointPose[joint];
    Vec3 direction(Zero);
    for (int child:sk.children[joint])
        direction+=sk.toCharacter.transform(sk.jointPose[child].b)-bone.b;
    if (!sk.children[joint].empty()) direction/=float(sk.children[joint].size());
    // Terminal hands/heads and coincident joints still need a frame for their skin.
    for (int p=sk.parents[joint];direction.magnitudeSquared()<epsilon*epsilon && p>=0;p=sk.parents[p])
        direction=bone.b-sk.toCharacter.transform(sk.jointPose[p].b);
    if (direction.magnitudeSquared()<epsilon*epsilon) direction=bone.A.column0;
    if (direction.magnitudeSquared()<epsilon*epsilon) direction=Vec3(1,0,0);
    return direction.normalized();
}
struct CollisionTopology
{
    std::vector<size_t> owners;
    std::vector<bool> collapsedRoots;
};
CollisionTopology collisionTopology(const Skeleton &sk)
{
    std::vector<bool> arm, hand, head;
    for (const auto &path : sk.names)
    {
        const auto name=joints::boneName(path);
        arm.push_back(name.find("arm")!=std::string::npos);
        hand.push_back(name.find("hand")!=std::string::npos || name.find("wrist")!=std::string::npos);
        head.push_back(name.find("head")!=std::string::npos);
    }
    // Prefer a named hand/wrist, even beyond an intervening helper. In that arm's
    // subtree the arm-to-non-arm fallback must not swallow helpers or side branches.
    auto hasHand=hand;
    for (size_t j=sk.names.size();j-->0;)
        if (sk.parents[j]>=0 && hasHand[j]) hasHand[sk.parents[j]]=true;
    CollisionTopology topology;
    for (size_t j=0;j<sk.names.size();++j)
    {
        const int p=sk.parents[j];
        const bool inherited=p>=0 && topology.collapsedRoots[topology.owners[p]];
        const bool fallback=p>=0 && arm[p] && !arm[j] && !hasHand[p];
        topology.owners.push_back(inherited ? topology.owners[p] : j);
        topology.collapsedRoots.push_back(!inherited && (hand[j] || head[j] || fallback));
    }
    return topology;
}
void collectSkin(const st::Snapshot &data, const std::string &path, Skeleton &sk,
                 const std::vector<size_t> &owners, float minSkinWeight,
                 const std::vector<Matrix> &rest, std::vector<Vec3> &restSkin)
{
    const auto &prim = data.at(path);
    const auto &iv = inherited(data,path,"primvars:skel:jointIndices").numbers;
    const auto &wv = inherited(data,path,"primvars:skel:jointWeights").numbers;
    if (iv.empty() && wv.empty()) return; // Hierarchy fallback handles a skeleton without skin.
    require(!iv.empty() && !wv.empty(), "Incomplete skin weights: " + path);
    require(sk.inverseBind.size()==sk.names.size(), "Skinned skeleton requires bind transforms: " + sk.path);
    const auto &method = inherited(data,path,"primvars:skel:skinningMethod").token;
    require(method.empty() || method=="classicLinear", "Only classicLinear skinning is supported: " + path);
    require(get(prim,"skel:blendShapeTargets").paths.empty(), "Blend shapes are not supported yet: " + path);
    const auto &points = get(prim,"points").numbers;
    require(points.size()%3==0, "Invalid mesh points: " + path);
    size_t ni=0,nw=0;
    const auto indices = influences(data,path,"primvars:skel:jointIndices",points.size()/3,ni);
    const auto weights = influences(data,path,"primvars:skel:jointWeights",points.size()/3,nw);
    require(ni==nw, "Joint index/weight element sizes differ: " + path);
    auto order = inherited(data,path,"skel:joints").tokens;
    if (order.empty()) order = sk.names;
    std::vector<size_t> remap;
    for (const auto &name : order)
    {
        auto it = std::find(sk.names.begin(),sk.names.end(),name);
        require(it!=sk.names.end(), "Skin joint not in skeleton: " + name);
        remap.push_back(size_t(it-sk.names.begin()));
    }
    const auto &geom = inherited(data,path,"primvars:skel:geomBindTransform").numbers;
    const Matrix geomBind = geom.empty() ? Matrix(Identity) : matrix(geom);
    std::vector<Matrix> skinning,restSkinning;
    for (size_t i=0; i<sk.names.size(); ++i) {
        skinning.push_back(sk.toCharacter * sk.jointPose[i] * sk.inverseBind[i] * geomBind);
        restSkinning.push_back(rest[i]*sk.inverseBind[i]*geomBind);
    }
    for (size_t v=0; v<points.size()/3; ++v)
    {
        Vec3 p{float(points[3*v]),float(points[3*v+1]),float(points[3*v+2])};
        Vec3 posed(Zero),restPoint(Zero);
        require(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z), "Non-finite skin vertex.");
        std::set<size_t> bones;
        double total=0;
        for (size_t k=0; k<ni; ++k)
        {
            const size_t offset=v*ni+k;
            const double w=weights[offset];
            require(std::isfinite(w) && w>=0, "Invalid skin weight.");
            if (w==0) continue;
            const size_t index=size_t(integer(indices[offset]));
            require(index<remap.size(), "Joint index out of range.");
            const size_t joint=remap[index];
            posed += skinning[joint].transform(p)*float(w);
            restPoint += restSkinning[joint].transform(p)*float(w);
            total += w;
            // Evaluate the complete skinned position, but filter shape membership only.
            // Deduplicate after mapping: a vertex shared by several fingers is
            // included only once in the hand shape. Keep the per-influence threshold.
            if (w > minSkinWeight) bones.insert(owners[joint]);
        }
        if (total==0) continue;
        require(std::abs(total-1)<0.002, "Skin weights must sum to one: " + path);
        restSkin.push_back(restPoint);
        for (size_t joint : bones) sk.points[joint].push_back(posed);
    }
}
void openPath(std::ostream &out, const std::string &path)
{
    size_t offset=1;
    while (offset<path.size())
    {
        const auto end=path.find('/',offset);
        out << "over " << quote(path.substr(offset,end-offset)) << "\n{\n";
        if (end==std::string::npos) break;
        offset=end+1;
    }
}
void closePath(std::ostream &out, const std::string &path)
{
    for (char c : path) if (c=='/') out << "}\n";
}
const std::vector<std::string> attributes = {
    "usd-prim-type", "omni:fabric:worldMatrix", "usd-metadata:metersPerUnit", "joints", "bindTransforms", "restTransforms",
    "translations", "rotations", "scales", "skel:skeleton", "skel:animationSource", "skel:joints", "points", "fbik:jointLimitsEnabled",
    "primvars:skel:geomBindTransform", "primvars:skel:skinningMethod", "skel:blendShapeTargets",
    "primvars:skel:jointIndices", "primvars:skel:jointWeights", "primvars:skel:jointIndices:indices", "primvars:skel:jointWeights:indices",
    "primvars:skel:jointIndices:usd-metadata:elementSize", "primvars:skel:jointWeights:usd-metadata:elementSize",
    "primvars:skel:jointIndices:usd-metadata:interpolation", "primvars:skel:jointWeights:usd-metadata:interpolation"};
} // namespace

FollowSettings PoseResponse::driveSettings() const
{
    require(std::isfinite(stiffness) && stiffness>=0 && std::isfinite(dampingRatio) && dampingRatio>=0,
            "Pose response must be finite and nonnegative.");
    const double damping=2.0*double(dampingRatio)*std::sqrt(double(stiffness));
    require(damping<=std::numeric_limits<float>::max(),"Pose-response damping exceeds the supported range.");
    return {stiffness,float(damping)};
}

struct Module::Impl
{
    ovstage_instance_t *stage=nullptr;
    ovstage_population_usd_reference_handle_t layer{};
    bool hasLayer=false;
    std::vector<std::string> roots;
    std::vector<Character> characters;
    struct Body { std::string path, skeleton; size_t joint; Matrix inBone; };
    std::vector<Body> bodies;
    std::vector<CollisionExclusion> exclusions;
    st::Query poseQuery;
    std::vector<std::string> joints, followJoints;
    std::map<std::string,std::vector<int>> parents;
    std::map<std::string,CollisionTopology> collisionTopologies;
    std::map<std::string, Mode> modes;
    std::map<std::string, std::string> bodyOwners, jointOwners;
    std::map<std::string,const Pose*> poseLookup(const std::vector<Pose> &poses) const
    {
        std::map<std::string,const Pose*> lookup;
        for (const auto &p:poses) {
            require(!lookup.count(p.skeletonPath),"Duplicate skeleton pose.");
            lookup[p.skeletonPath]=&p;
        }
        require(lookup.size()==characters.size(),"Expected one pose for each skeleton.");
        for (const auto &c:characters)
            require(lookup.count(c.skeletonPath) && lookup.at(c.skeletonPath)->bones.size()==c.joints.size(),
                    "Pose joint count/order must match init.");
        return lookup;
    }
};
Module::Module() : impl(std::make_unique<Impl>()) {}
Module::~Module() = default;
InitResult Module::init(ovstage_instance_t *scene, ovstage_ordinal_t &ordinal, float minSkinWeight, float jointDamping)
{
    require(std::isfinite(minSkinWeight) && minSkinWeight >= 0 && minSkinWeight <= 1, "Minimum skin weight must be between zero and one.");
    require(std::isfinite(jointDamping) && jointDamping>=0,"Joint damping must be finite and nonnegative.");
    require(scene != nullptr, "init needs a populated stage.");
    require(!impl->stage || impl->stage==scene, "Use one module per stage.");
    impl->stage=scene;
    impl->poseQuery.clear();
    if (impl->hasLayer)
    {
        populationWait(scene,ovstage_population_remove_usd_reference(scene,impl->layer));
        impl->hasLayer=false;
        populationWait(scene,ovstage_population_apply_usd_changes(scene,++ordinal));
        st::seal(scene,ordinal); st::hierarchy(scene,ordinal);
    }
    impl->roots.clear();
    impl->characters.clear();
    impl->bodies.clear();
    impl->exclusions.clear();
    impl->joints.clear();
    impl->followJoints.clear();
    impl->parents.clear();
    impl->collisionTopologies.clear();
    impl->modes.clear(); impl->bodyOwners.clear(); impl->jointOwners.clear();
    const auto data=st::read(scene,ordinal,attributes);
    InitResult result;
    std::map<std::string,std::vector<Skeleton>> characters;
    std::map<std::string,std::vector<Matrix>> restPoses;
    std::map<std::string,std::vector<Vec3>> restSkins;
    for (const auto &[path,prim] : data)
    {
        if (get(prim,"usd-prim-type").token!="Skeleton") continue;
        std::string root=parent(path);
        while (root!="/" && (!data.count(root) || get(data.at(root),"usd-prim-type").token!="SkelRoot")) root=parent(root);
        if (root=="/") continue;
        characters[root].push_back(readSkeleton(data,path,root));
    }
    double units=0.01;
    if (data.count("/"))
    {
        const auto &v=get(data.at("/"),"usd-metadata:metersPerUnit").numbers;
        if (!v.empty()) units=v[0];
    }
    require(std::isfinite(units) && units>0,"Invalid stage units.");
    std::ostringstream usd; usd.imbue(std::locale::classic()); usd << std::setprecision(9) << "#usda 1.0\n";
    std::string openRoot;
    std::vector<collision::Capsule> restCapsules;
    std::vector<std::string> bodyNames;
    for (auto &[root,skeletons] : characters)
    {
        bool jointLimitsEnabled=true;
        if (const auto it=data.at(root).find("fbik:jointLimitsEnabled");it!=data.at(root).end()) {
            const auto &values=it->second.numbers;
            require(values.size()==1 && (values[0]==0 || values[0]==1),"Expected boolean fbik:jointLimitsEnabled on "+root);
            jointLimitsEnabled=values[0]!=0;
        }
        const size_t firstBody=impl->bodies.size();
        ++result.characters;
        impl->modes.emplace(root, Mode::Kinematic);
        for (auto &sk : skeletons)
        {
            ++result.skeletons;
            impl->characters.push_back({sk.path, sk.character, sk.names});
            impl->parents.emplace(sk.path,sk.parents);
            const auto &topology=impl->collisionTopologies.emplace(sk.path,collisionTopology(sk)).first->second;
            const auto &rest=restPoses.emplace(sk.path,joints::restPose(sk)).first->second;
            for (const auto &[path,prim] : data)
            {
                if (get(prim,"usd-prim-type").token!="Mesh" || path.rfind(root+"/",0)!=0) continue;
                const auto &binding=inherited(data,path,"skel:skeleton").paths;
                if (binding.size()==1 && binding[0]==sk.path)
                    collectSkin(data,path,sk,topology.owners,minSkinWeight,rest,restSkins[sk.path]);
            }
        }
        std::string name="__FbikBoneColliders";
        while (data.count(root+"/"+name)) name+="_";
        impl->roots.push_back(root+"/"+name);
        // Keep shared ancestors open: USDA cannot redeclare /World for each character.
        std::string common = openRoot;
        while (!common.empty() && root != common && root.rfind(common + "/", 0) != 0)
            common = parent(common) == "/" ? "" : parent(common);
        for (size_t i = common.size(); i < openRoot.size(); ++i)
            if (openRoot[i] == '/') usd << "}\n";
        openPath(usd, root.substr(common.size()));
        openRoot = root;
        usd << "def Xform " << quote(name) << "\n{\nuniform token visibility = \"invisible\"\n";
        const auto rootWorld=world(data.at(root));
        const float scale=std::max({rootWorld.A.column0.magnitude(),rootWorld.A.column1.magnitude(),rootWorld.A.column2.magnitude()});
        require(scale>0,"Character has zero scale.");
        const float minSize=float(0.001/units)/scale; // Minimum full capsule thickness: 1 mm in world space.
        for (size_t si=0; si<skeletons.size(); ++si)
        {
            auto &sk=skeletons[si];
            const auto &topology=impl->collisionTopologies.at(sk.path);
            const auto &rest=restPoses.at(sk.path);
            const auto characterFrame=joints::characterFrame(sk,rest,restSkins[sk.path],rootWorld);
            const std::string skeletonRoot=root+"/"+name+"/Skeleton_"+std::to_string(si);
            std::map<size_t,size_t> bodyIndices;
            std::map<size_t,Matrix> bodyPoses;
            usd << "def Scope \"Skeleton_" << si << "\"\n{\n";
            for (size_t j=0; j<sk.names.size(); ++j)
            {
                if (topology.owners[j]!=j) { ++result.collapsedBones; continue; }
                // A named terminal hand/head can still have enough skin for a capsule.
                if (sk.children[j].empty() && (!topology.collapsedRoots[j] || sk.points[j].empty()))
                { ++result.leaves; continue; }
                Vec3 center(Zero); Quat rotation(Identity); float length=0, radius=0;
                if (!sk.points[j].empty())
                {
                    const auto origin=sk.toCharacter.transform(sk.jointPose[j].b);
                    const Vec3 x=boneDirection(sk,j,minSize*0.001f),y=x.perp();
                    const Mat33 frame(x,y,x.cross(y));
                    const auto toLocal=frame.getTranspose();
                    Bounds3 bounds(Empty);
                    for (const auto &point:sk.points[j]) bounds.include(toLocal*(point-origin));
                    const auto size=bounds.getDimensions();
                    center=origin+frame*bounds.getCenter(); rotation=Quat(frame);
                    radius=std::max(std::min(size.y,size.z)*0.5f,minSize*0.5f);
                    length=std::max(0.0f,size.x-2*radius);
                    ++result.capsules;
                }
                else
                {
                    const Vec3 a=sk.toCharacter.transform(sk.jointPose[j].b);
                    Vec3 b(Zero);
                    for (int child : sk.children[j]) b+=sk.toCharacter.transform(sk.jointPose[child].b);
                    b/=float(sk.children[j].size());
                    const Vec3 delta=b-a; length=delta.magnitude();
                    if (length<minSize*0.001f) { ++result.degenerate; continue; }
                    const Vec3 x=delta/length,y=x.perp();
                    rotation=Quat(Mat33(x,y,x.cross(y))); center=(a+b)*0.5f; radius=length*0.1f;
                    ++result.capsules;
                }
                const Mat33 axes(rotation);
                const auto inBone=inverse(sk.toCharacter*sk.jointPose[j])*Matrix(axes,center);
                const auto capsule=collision::restCapsule(rootWorld*rest[j]*inBone,length,radius);
                int parent=sk.parents[j];
                while (parent>=0 && !bodyIndices.count(size_t(parent))) parent=sk.parents[parent];
                const std::string bodyPath=skeletonRoot+"/Joint_"+std::to_string(j);
                std::vector<size_t> filtered;
                for (size_t k=firstBody;k<impl->bodies.size();++k) {
                    const bool connected=parent>=0 && k==bodyIndices.at(size_t(parent));
                    if (!connected && !collision::overlaps(capsule,restCapsules[k])) continue;
                    filtered.push_back(k);
                    impl->exclusions.push_back({impl->bodies[k].path,bodyPath,bodyNames[k],sk.names[j],
                        connected ? ExclusionReason::Connected : ExclusionReason::RestOverlap});
                    if (connected) ++result.connectedExclusions;else ++result.overlapExclusions;
                }
                bodyIndices[j]=impl->bodies.size();
                bodyPoses.emplace(j,Matrix(axes,center));
                impl->bodies.push_back({bodyPath,sk.path,j,inBone});
                impl->bodyOwners.emplace(bodyPath, root);
                restCapsules.push_back(capsule);bodyNames.push_back(sk.names[j]);
                usd << "def Capsule \"Joint_" << j << "\" (prepend apiSchemas = [\"PhysicsCollisionAPI\", \"PhysicsRigidBodyAPI\", \"PhysxRigidBodyAPI\""
                    << (filtered.empty() ? "" : ", \"PhysicsFilteredPairsAPI\"")
                    << "])\n{\n"
                    << "custom token fbik:joint = " << quote(sk.names[j]) << "\ncustom rel fbik:skeleton = <" << sk.path << ">\n"
                    << "bool physics:rigidBodyEnabled = true\nbool physics:kinematicEnabled = true\n"
                    << "bool physxRigidBody:disableGravity = false\ncustom bool fbik:quasiStatic = false\n"
                    // Fixed helper chains under competing animation/contact loads need extra
                    // iterations; the hanging-box regression checks the resulting joint errors.
                    << "int physxRigidBody:solverPositionIterationCount = 255\nint physxRigidBody:solverVelocityIterationCount = 4\n"
                    << "bool physics:collisionEnabled = true\ncolor3f[] primvars:displayColor = [(0.95,0.65,0.1)]\n";
                // USD pair filters are symmetric; author each pair on its later body only.
                if (!filtered.empty()) {
                    usd << "rel physics:filteredPairs = [";
                    for (size_t k=0;k<filtered.size();++k)
                        usd << (k ? "," : "") << '<' << impl->bodies[filtered[k]].path << '>';
                    usd << "]\n";
                }
                pose(usd,center,rotation);
                const Vec3 extent(length*0.5f+radius,radius,radius);
                usd << "double height = " << length << "\ndouble radius = " << radius
                    << "\nuniform token axis = \"X\"\nfloat3[] extent = [";
                vector(usd,-extent);usd << ',';vector(usd,extent);
                usd << "]\nuniform token[] xformOpOrder = [\"xformOp:translate\",\"xformOp:orient\"]\n";
                usd << "}\n";
                // A world-space spring target, separate from the skeletal attachment.
                // Native D6 drives are configured by the physics wrapper when Follow is active.
                const auto driveName="Follow_"+std::to_string(j);
                const auto worldBody=rootWorld*Matrix(axes,center);
                const Quat worldRotation(Mat33(worldBody.A.column0.normalized(),worldBody.A.column1.normalized(),worldBody.A.column2.normalized()));
                impl->followJoints.push_back(skeletonRoot+"/"+driveName);
                impl->jointOwners.emplace(impl->followJoints.back(), root);
                usd << "def PhysicsJoint " << quote(driveName)
                    << " (prepend apiSchemas = [\"PhysicsDriveAPI:transX\",\"PhysicsDriveAPI:transY\",\"PhysicsDriveAPI:transZ\"])\n{\n"
                    << "custom rel fbik:followBody = <" << bodyPath << ">\n"
                    << "custom rel fbik:followCharacter = <" << root << ">\n"
                    << "rel physics:body1 = <" << bodyPath << ">\n"
                    << "point3f physics:localPos0 = ";
                vector(usd,worldBody.b);
                usd << "\nquatf physics:localRot0 = (" << worldRotation.w << ',' << worldRotation.x << ',' << worldRotation.y << ',' << worldRotation.z << ")\n"
                    << "bool physics:jointEnabled = false\nbool physics:excludeFromArticulation = true\n}\n";
            }
            for (const auto &[j,index] : bodyIndices)
            {
                int p=sk.parents[j];
                while (p>=0 && !bodyIndices.count(size_t(p))) p=sk.parents[p];
                if (p<0) continue; // A root body is free, never attached to the world.
                const auto anchor=sk.toCharacter.transform(sk.jointPose[j].b);
                const auto jointName="Attachment_"+std::to_string(j);
                impl->joints.push_back(skeletonRoot+"/"+jointName);
                impl->jointOwners.emplace(impl->joints.back(), root);
                ++result.joints;
                const auto setup=joints::setup(sk,rest,characterFrame,j);
                const auto &limits=setup.limits;
                const bool hinge=limits.kind==joints::Kind::Hinge, fixed=limits.kind==joints::Kind::Fixed;
                const auto &parentBody=impl->bodies[bodyIndices.at(size_t(p))];
                const auto &childBody=impl->bodies[index];
                const Quat local0(inverse(rest[p]*parentBody.inBone).A*setup.parentFrame);
                const Quat local1(inverse(rest[j]*childBody.inBone).A*setup.childFrame);
                const std::vector<const char*> driveAxes=fixed ? std::vector<const char*>{}
                    : hinge ? std::vector<const char*>{"angular"} : std::vector<const char*>{"rotX","rotY","rotZ"};
                usd << "def " << (fixed ? "PhysicsFixedJoint " : hinge ? "PhysicsRevoluteJoint " : "PhysicsJoint ")
                    << quote(jointName);
                if (!fixed) {
                    usd << " (prepend apiSchemas = [";
                    for (size_t axis=0;axis<driveAxes.size();++axis)
                        usd << (axis ? "," : "") << "\"PhysicsDriveAPI:" << driveAxes[axis] << '"';
                    if (!hinge)
                        usd << ",\"PhysicsLimitAPI:transX\",\"PhysicsLimitAPI:transY\",\"PhysicsLimitAPI:transZ\","
                               "\"PhysicsLimitAPI:rotX\",\"PhysicsLimitAPI:rotY\",\"PhysicsLimitAPI:rotZ\"";
                    usd << "])";
                }
                usd << "\n{\nrel physics:body0 = <" << parentBody.path << ">\n"
                    << "rel physics:body1 = <" << impl->bodies[index].path << ">\n"
                    << "point3f physics:localPos0 = ";
                vector(usd,inverse(bodyPoses.at(size_t(p))).transform(anchor));
                usd << "\npoint3f physics:localPos1 = ";
                vector(usd,inverse(bodyPoses.at(j)).transform(anchor));
                usd << "\nquatf physics:localRot0 = (" << local0.w << ',' << local0.x << ',' << local0.y << ',' << local0.z << ")\n"
                    << "quatf physics:localRot1 = (" << local1.w << ',' << local1.x << ',' << local1.y << ',' << local1.z << ")\n"
                    << "bool physics:jointEnabled = false\nbool physics:collisionEnabled = false\n"
                    << "bool physics:excludeFromArticulation = true\n";
                // Acceleration drives damp relative rotation independently of body inertia.
                // The USD importer multiplies angular gains by 180/pi; author its inverse
                // so PhysX receives the requested decay rate. Zero stiffness adds no pose spring.
                for (const auto *axis:driveAxes)
                    usd << "uniform token drive:" << axis << ":physics:type = \"acceleration\"\n"
                        << "float drive:" << axis << ":physics:stiffness = 0\n"
                        << "float drive:" << axis << ":physics:damping = " << jointDamping*(Pi/180) << '\n'
                        << "float drive:" << axis << ":physics:targetVelocity = 0\n";
                if (fixed) ++result.fixed;
                else if (hinge) {
                    ++result.hinges;
                    usd << "uniform token physics:axis = \"X\"\n";
                    if (jointLimitsEnabled)
                        usd << "float physics:lowerLimit = " << limits.lower
                            << "\nfloat physics:upperLimit = " << limits.upper << '\n';
                    else
                        usd << "float physics:lowerLimit = -inf\nfloat physics:upperLimit = inf\n";
                }
                else {
                    for (const char *axis:{"transX","transY","transZ"})
                        usd << "float limit:" << axis << ":physics:low = 1\nfloat limit:" << axis << ":physics:high = -1\n";
                    if (jointLimitsEnabled) {
                        usd << "float limit:rotX:physics:low = " << limits.lower
                            << "\nfloat limit:rotX:physics:high = " << limits.upper << '\n';
                        for (const char *axis:{"rotY","rotZ"})
                            usd << "float limit:" << axis << ":physics:low = " << -limits.swing
                                << "\nfloat limit:" << axis << ":physics:high = " << limits.swing << '\n';
                        // USD's D6 swing limits form a pyramid. The physics wrapper adds
                        // the native circular cone before normal simulation steps.
                        usd << "custom float fbik:swingLimit = " << limits.swing << '\n';
                    }
                    else {
                        // Explicit free bounds and a cone value block also override
                        // limits inherited from another character through USD references.
                        for (const char *axis:{"rotX","rotY","rotZ"})
                            usd << "float limit:" << axis << ":physics:low = -inf\nfloat limit:" << axis << ":physics:high = inf\n";
                        usd << "custom float fbik:swingLimit = None\n";
                    }
                }
                usd << "}\n";
            }
            usd << "}\n";
        }
        usd << "}\n";
    }
    closePath(usd, openRoot);
    if (!characters.empty())
    {
        const auto content=usd.str();
        populationWait(scene,ovstage_population_add_usd_reference_from_string(scene,st::str(content.c_str()),st::str("/"),&impl->layer));
        impl->hasLayer=true;
        populationWait(scene,ovstage_population_apply_usd_changes(scene,++ordinal));
        st::seal(scene,ordinal); st::hierarchy(scene,ordinal);
    }
    std::vector<std::string> bodyPaths;
    for (const auto &body : impl->bodies) bodyPaths.push_back(body.path);
    impl->poseQuery.init(scene, bodyPaths, {"omni:fabric:worldMatrix"});
    return result;
}
const std::vector<Character> &Module::characters() const { return impl->characters; }
const std::vector<CollisionExclusion> &Module::collisionExclusions() const { return impl->exclusions; }
std::vector<BodyTarget> Module::updateTargets(const std::vector<Pose> &poses) const
{
    const auto lookup=impl->poseLookup(poses);
    std::vector<BodyTarget> targets;
    for (const auto &b : impl->bodies) {
        const auto &p=*lookup.at(b.skeleton);
        const auto local=unpacked(p.bones[b.joint])*b.inBone;
        targets.push_back({b.path,packed(local),packed(unpacked(p.characterWorld)*local)});
    }
    return targets;
}
Mode Module::characterMode(const std::string &character) const
{
    const auto it = impl->modes.find(character);
    require(it != impl->modes.end(), "Unknown character mode path.");
    return it->second;
}
std::string Module::characterForBody(const std::string &body) const
{
    const auto it = impl->bodyOwners.find(body);
    return it == impl->bodyOwners.end() ? std::string{} : it->second;
}
void Module::setCharacterMode(const std::string &character, Mode mode, ovstage_ordinal_t &ordinal,
                              VelocityPolicy velocity)
{
    require(impl->stage!=nullptr,"setCharacterMode requires init.");
    require(usesAnimation(mode) || mode==Mode::Ragdoll || mode==Mode::QuasiStatic,"Invalid character mode.");
    require(velocity == VelocityPolicy::Reset || velocity == VelocityPolicy::Preserve, "Invalid velocity policy.");
    if (mode==characterMode(character)) return;
    std::vector<Impl::Body> bodies;
    std::vector<std::string> joints, followJoints;
    for (const auto &body : impl->bodies)
        if (impl->bodyOwners.at(body.path) == character) bodies.push_back(body);
    for (const auto &joint : impl->joints)
        if (impl->jointOwners.at(joint) == character) joints.push_back(joint);
    for (const auto &joint : impl->followJoints)
        if (impl->jointOwners.at(joint) == character) followJoints.push_back(joint);
    auto *s=impl->stage;
    std::vector<ovstage_query_handle_t> queries;
    // Resolve queries before opening the control ordinal.
    const auto query=[&](const std::string &path) {
        auto value=st::str(path.c_str());
        ovstage_predicate_t predicate{};predicate.attribute.string=st::str("usd-path");
        predicate.op=OVSTAGE_FILTER_OP_IN;predicate.values=&value;predicate.value_count=1;
        ovstage_filter_t filter{&predicate,1};ovstage_query_handle_t handle{};
        st::wait(s,ovstage_query(s,&filter,nullptr,0,&handle));queries.push_back(handle);
    };
    bool writing=false;
    try
    {
        for (const auto &body:bodies) query(body.path);
        for (const auto &joint:joints) query(joint);
        for (const auto &joint:followJoints) query(joint);
        ++ordinal;writing=true;
        const auto write=[&](size_t i,const char *name,void *value,DLDataType dtype) {
            int64_t shape=1;DLTensor tensor{};tensor.data=value;tensor.device={kDLCPU,0};
            tensor.ndim=1;tensor.shape=&shape;tensor.dtype=dtype;
            ovstage_write_data_t data{};data.tensors=&tensor;data.tensor_count=1;
            ovx_string_or_token_t attribute{};attribute.string=st::str(name);
            st::wait(s,ovstage_write_attribute(s,queries[i],attribute,ordinal,data,OVSTAGE_PRIM_MODE_UPSERT));
        };
        uint8_t kinematic=mode==Mode::Kinematic,enabled=mode!=Mode::Kinematic,quasiStatic=mode==Mode::QuasiStatic,asleep=0;
        uint8_t follow=mode==Mode::Follow,disableGravity=quasiStatic || follow;
        float zero[3]={0,0,0};
        for (size_t i=0;i<bodies.size();++i) {
            write(i,"physics:kinematicEnabled",&kinematic,{kDLBool,8,1});
            write(i,"physxRigidBody:disableGravity",&disableGravity,{kDLBool,8,1});
            write(i,"fbik:quasiStatic",&quasiStatic,{kDLBool,8,1});
            if (velocity == VelocityPolicy::Reset) {
                write(i,"physics:velocity",zero,{kDLFloat,32,3});
                write(i,"physics:angularVelocity",zero,{kDLFloat,32,3});
            }
            write(i,"physics:startsAsleep",&asleep,{kDLBool,8,1});
        }
        for (size_t i=0;i<joints.size();++i)
            write(bodies.size()+i,"physics:jointEnabled",&enabled,{kDLBool,8,1});
        for (size_t i=0;i<followJoints.size();++i)
            write(bodies.size()+joints.size()+i,"physics:jointEnabled",&follow,{kDLBool,8,1});
        st::seal(s,ordinal);writing=false;
    }
    catch (...) {
        if (writing) { try { st::seal(s,ordinal); } catch (...) {} }
        for (auto q:queries) ovstage_release_query(s,q);
        throw;
    }
    for (auto q:queries) st::wait(s,ovstage_release_query(s,q));
    impl->modes.at(character)=mode;
}
std::vector<Pose> Module::readPoses(const std::vector<Pose> &referencePoses,ovstage_ordinal_t ordinal) const
{
    require(impl->stage!=nullptr,"readPoses requires init.");
    impl->poseLookup(referencePoses);
    const auto data=impl->poseQuery.read(ordinal);
    auto poses=referencePoses;
    for (auto &pose:poses)
    {
        const auto reference=pose.bones;
        const auto toCharacter=inverse(unpacked(pose.characterWorld));
        std::map<size_t,const Impl::Body*> bodies;
        for (const auto &body:impl->bodies)
            if (body.skeleton==pose.skeletonPath) bodies.emplace(body.joint,&body);
        const auto &parents=impl->parents.at(pose.skeletonPath);
        const auto &owners=impl->collisionTopologies.at(pose.skeletonPath).owners;
        for (size_t j=0;j<pose.bones.size();++j)
        {
            if (const auto it=bodies.find(j);it!=bodies.end()) {
                const auto &body=*it->second;
                require(data.count(body.path) && get(data.at(body.path),"omni:fabric:worldMatrix").numbers.size()==16,
                        "Missing simulated body pose: "+body.path);
                pose.bones[j]=packed(toCharacter*world(data.at(body.path))*inverse(body.inBone));
            }
            else if (parents[j]>=0) {
                // Collapsed descendants follow their hand/head while retaining
                // all reference local angles, including across multiple levels.
                const size_t p=owners[j]!=j ? owners[j] : size_t(parents[j]);
                pose.bones[j]=packed(unpacked(pose.bones[p])*inverse(unpacked(reference[p]))*unpacked(reference[j]));
            }
        }
    }
    return poses;
}
void Module::showColliders(bool visible, ovstage_ordinal_t &ordinal)
{
    if (impl->roots.empty()) return;
    auto *s=impl->stage;
    const auto name=st::str(visible ? "inherited" : "invisible");
    ovx_token_t token{};
    auto *dict=ovstage_get_path_dictionary(s);
    auto status=path_dictionary_create_tokens_from_strings(dict,&name,1,&token);
    if (status.status!=OVX_API_SUCCESS)
    {
        path_dictionary_release_error(dict,status.error);
        throw std::runtime_error("FBIK: cannot create visibility token.");
    }
    ++ordinal;
    for (const auto &path : impl->roots)
    {
        const auto value=st::str(path.c_str());
        ovstage_predicate_t predicate{}; predicate.attribute.string=st::str("usd-path");
        predicate.op=OVSTAGE_FILTER_OP_IN; predicate.values=&value; predicate.value_count=1;
        ovstage_filter_t filter{&predicate,1}; ovstage_query_handle_t query{};
        st::wait(s,ovstage_query(s,&filter,nullptr,0,&query));
        try
        {
            int64_t shape=1; DLTensor tensor{}; tensor.data=&token; tensor.device={kDLCPU,0};
            tensor.ndim=1; tensor.shape=&shape; tensor.dtype={kDLUInt,64,1};
            ovstage_write_data_t payload{}; payload.tensors=&tensor; payload.tensor_count=1; payload.semantic=OVSTAGE_SEMANTIC_TOKEN_ID;
            ovx_string_or_token_t attribute{}; attribute.string=st::str("visibility");
            st::wait(s,ovstage_write_attribute(s,query,attribute,ordinal,payload,OVSTAGE_PRIM_MODE_UPSERT));
        }
        catch (...) { ovstage_release_query(s,query); throw; }
        st::wait(s,ovstage_release_query(s,query));
    }
    st::seal(s,ordinal);
}
} // namespace fbik
