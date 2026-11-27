// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: LicenseRef-NvidiaProprietary
//
// NVIDIA CORPORATION, its affiliates and licensors retain all intellectual
// property and proprietary rights in and to this material, related
// documentation and any modifications thereto. Any use, reproduction,
// disclosure or distribution of this material and related documentation
// without an express license agreement from NVIDIA CORPORATION or
// its affiliates is strictly prohibited.

#include "PhysicsSimulation.h"
#include "Camera.h"
#include <ovstage/ovstage_config.h>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <stdexcept>

void require(bool value, const char *message)
{
    if (!value) throw std::runtime_error(message);
}
int main(int argc, char **argv)
{
    ovstage_instance_t *stage = nullptr;
    bool initialized = false;
    int result = 0;
    try
    {
        require(argc == 2, "Expected project root");
        viewer::Camera camera;
        camera.init();
        camera.look_at({0, 0, 6}, {0, 0, 0});
        const auto centerRay = camera.screenRay(400, 300, 800, 600);
        require((centerRay.direction - camera.forward).magnitude() < 1e-6f, "Perspective center ray mismatch");
        const auto corner = camera.screenRay(800, 0, 800, 600);
        require(corner.direction.dot(camera.right) > 0 && corner.direction.dot(camera.up) > 0, "Picking axes inverted");
        camera.orthographic = true;
        camera.orthographicHeight = 6;
        const auto ortho = camera.screenRay(800, 0, 800, 600);
        require((ortho.direction - camera.forward).magnitude() < 1e-6f &&
                std::abs((ortho.origin-camera.pos).dot(camera.right)-4) < 1e-6f &&
                std::abs((ortho.origin-camera.pos).dot(camera.up)-3) < 1e-6f, "Orthographic picking ray mismatch");
        const auto root = std::filesystem::absolute(argv[1]);
        const auto binaries = (root / "deps/ovstage/bin").u8string();
        auto entry = ovstage_config_entry_binary_package_root_path(viewer::stage::str(binaries.c_str()));
        ovstage_config_t config{&entry, 1};
        viewer::stage::check(ovstage_initialize(&config));
        initialized = true;
        viewer::PhysicsRuntime physics;
        ovstage_instance_desc_t desc{};
        desc.name = "gravity-test";
        viewer::stage::check(ovstage_create_instance(&desc, &stage));
        const auto path = (root / "tests/data/gravity.usda").u8string();
        auto op = ovstage_population_open_usd_from_file(stage, viewer::stage::str(path.c_str()), 1, 0,
                                                       OVSTAGE_POPULATION_DOMAIN_ALL);
        viewer::stage::check(op.status);
        ovstage_population_op_wait_result_t wait{};
        viewer::stage::check(ovstage_population_wait_op(stage, op.op_index, OVSTAGE_TIMEOUT_INFINITE, &wait));
        require(wait.error_op_id_count == 0, "USD population failed");
        ovstage_ordinal_t ordinal = 1;
        viewer::stage::seal(stage, ordinal);
        viewer::stage::hierarchy(stage, ordinal);
        const auto pose = [&] {
            return viewer::stage::read(stage, ordinal, {"omni:xform", "omni:fabric:worldMatrix"});
        };
        const auto initial = pose();
        require(std::abs(initial.at("/World/Box").at("omni:fabric:worldMatrix").numbers[13] - 1) < 1e-8, "Initial height");
        {
            viewer::PhysicsSimulation simulation(stage, ordinal);
            const auto point = simulation.pickPoint({0,1,6}, {0,0,-2});
            require(point && std::abs(point->x)<1e-5 && std::abs(point->y-1)<1e-5 && std::abs(point->z-.05f)<1e-4,
                    "Aim ray did not select the nearest dynamic surface before stepping");
            const auto floor = simulation.pickPoint({2,2,0}, {0,-1,0});
            require(floor && std::abs(floor->x-2)<1e-5 && std::abs(floor->y)<1e-4,
                    "Aim ray must also target static surfaces");
            require(!simulation.pickPoint({10,10,10},{0,1,0}), "Aim ray miss returned a target");
            require(simulation.beginDrag({0, 1, 6}, {0, 0, -1}, ordinal), "Could not pick before the first physics step");
            require(simulation.pickPoint({2,2,0},{0,-1,0}) && simulation.dragging(),
                    "Aiming ended the active object drag");
            require(pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers ==
                    initial.at("/World/Box").at("omni:fabric:worldMatrix").numbers, "Picking advanced the visible pose");
            simulation.stop(ordinal);
        }
        std::vector<double> trajectory;
        for (int run = 0; run < 2; ++run)
        {
            viewer::PhysicsSimulation simulation(stage, ordinal);
            for (int i = 0; i < 180; ++i)
            {
                simulation.step(ordinal);
                const auto state = pose();
                const auto height = state.at("/World/Box").at("omni:fabric:worldMatrix").numbers[13];
                if (!run) trajectory.push_back(height);
                else require(std::abs(height - trajectory[i]) < 1e-5, "Restart trajectory differs: stale velocity/contact state");
                require(std::abs(state.at("/World/Box/Geometry").at("omni:fabric:worldMatrix").numbers[13] - height) < 1e-8,
                        "Child geometry did not follow the rigid body");
                require(state.at("/World/Ground").at("omni:fabric:worldMatrix").numbers ==
                        initial.at("/World/Ground").at("omni:fabric:worldMatrix").numbers, "Static ground moved");
                if (i == 20) require(height < 0.5 && height > 0.2, "Box did not fall under gravity");
                if (i == 179)
                {
                    std::cout << "Resting height: " << height << '\n';
                    require(std::abs(height - 0.05) < 0.01, "Box did not settle on ground");
                }
            }
            simulation.stop(ordinal);
            const auto restored = pose();
            for (const auto &[path, prim] : initial)
                for (const auto &[name, value] : prim)
                    require(restored.at(path).at(name).numbers == value.numbers, "Stop did not restore original transform");
        }
        {
            viewer::PhysicsSimulation simulation(stage, ordinal);
            for (int i = 0; i < 180; ++i) {
                simulation.step(ordinal, false);
                if (i % 6 == 5) {
                    simulation.publish(ordinal);
                    require(std::abs(pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers[13]-trajectory[i])<1e-5,
                            "Deferred publication changed the simulated trajectory");
                    const auto published=ordinal;
                    simulation.publish(ordinal);
                    require(ordinal==published,"Publishing unchanged physics rewrote the stage");
                }
            }
            require(!simulation.beginDrag({0.3f, 3, 0}, {0, -1, 0}, ordinal), "Static ground was draggable");
            require(!simulation.beginDrag({20, 3, 0}, {0, 1, 0}, ordinal), "Empty ray picked a body");
            require(simulation.beginDrag({0, 0.05f, 6}, {0, 0, -1}, ordinal), "Could not pick resting box");
            simulation.moveDrag({0, -3, 6}, {0, 0, -1}, ordinal);
            for (int i = 0; i < 60; ++i) simulation.step(ordinal);
            require(pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers[13] > 0.02,
                    "Dragging bypassed ground collision");
            simulation.moveDrag({0, 3.5f, 6}, {0, 0, -1}, ordinal);
            for (int i = 0; i < 180; ++i) simulation.step(ordinal);
            const auto raised = pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers;
            std::cout << "Dragged height: " << raised[13] << '\n';
            require(raised[13] > 2, "Mouse joint did not lift the box");
            simulation.endDrag(ordinal);
            require(!simulation.dragging(), "Release did not end drag");
            for (int i = 0; i < 180; ++i) simulation.step(ordinal);
            require(std::abs(pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers[13] - 0.05) < 0.03,
                    "Released box did not settle on ground");
            const auto resting = pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers;
            require(simulation.beginDrag({float(resting[12]), float(resting[13]), 6}, {0, 0, -1}, ordinal), "Second grab failed");
            simulation.stop(ordinal);
            const auto prims = viewer::stage::read(stage, ordinal, {"usd-prim-type"});
            require(!prims.count("/__FbikMouseJoint"), "Stop retained temporary USD joint");
            require(!simulation.dragging(), "Stop retained mouse joint");
            require(pose().at("/World/Box").at("omni:xform").numbers == initial.at("/World/Box").at("omni:xform").numbers,
                    "Stop after dragging did not restore pose");
        }
        {
            viewer::PhysicsSimulation simulation(stage,ordinal);
            const auto before=ordinal;
            for(const auto &ray:std::vector<viewer::Camera::Ray>{
                    {{0,3,2},{0,0,0}},{{std::numeric_limits<float>::quiet_NaN(),0,0},{1,0,0}},
                    {{0,3,2},{0,0,std::numeric_limits<float>::infinity()}}}) {
                bool rejected=false;
                try { simulation.shoot(ray.origin,ray.direction,ordinal); }
                catch(const std::runtime_error &) { rejected=true; }
                require(rejected && ordinal==before,"Invalid shot changed the stage");
                rejected=false;
                try { simulation.pickPoint(ray.origin,ray.direction); }
                catch(const std::runtime_error &) { rejected=true; }
                require(rejected && ordinal==before,"Invalid aiming ray changed the stage");
            }
            const auto shot=simulation.shoot({0,3,2},{3,0,-4},ordinal);
            auto state=viewer::stage::read(stage,ordinal,{"usd-prim-type","radius","physics:mass",
                "physics:velocity","omni:fabric:worldMatrix"});
            require(state.at(shot).at("usd-prim-type").token=="Sphere","Shot is not a sphere");
            require(std::abs(state.at(shot).at("radius").numbers[0]-.15)<1e-6 &&
                    std::abs(state.at(shot).at("physics:mass").numbers[0]-5)<1e-6,"Wrong projectile dimensions/mass");
            const auto &velocity=state.at(shot).at("physics:velocity").numbers;
            require(std::abs(velocity[0]-12)<1e-5 && velocity[1]==0 && std::abs(velocity[2]+16)<1e-5,
                    "Shot velocity does not follow the normalized view direction");
            const auto &spawn=state.at(shot).at("omni:fabric:worldMatrix").numbers;
            require(std::abs(spawn[12])<1e-6 && std::abs(spawn[13]-3)<1e-6 && std::abs(spawn[14]-2)<1e-6,
                    "Shot did not spawn at camera origin");
            for(int i=0;i<3;++i) simulation.step(ordinal,false);
            // Shooting publishes pending output before population edits.
            const auto second=simulation.shoot({3,3,0},{0,0,1},ordinal);
            require(second!=shot,"Repeated firing reused a live projectile");
            const auto atSecond=pose();
            const auto &firstPose=atSecond.at(shot).at("omni:fabric:worldMatrix").numbers;
            require(std::abs(firstPose[12]-.6)<.01 && std::abs(firstPose[14]-1.2)<.01 && firstPose[13]<3,
                    "Projectile did not move ballistically or another shot rewound it");
            require(std::abs(atSecond.at("/World/Box").at("omni:fabric:worldMatrix").numbers[13]-trajectory[2])<1e-5,
                    "Shooting rewound an existing dynamic body");
            simulation.step(ordinal);
            const auto advanced=pose();
            require(std::abs(advanced.at(shot).at("omni:fabric:worldMatrix").numbers[12]-.8)<.01,
                    "Another shot reset the first projectile's velocity");
            require(advanced.at(second).at("omni:fabric:worldMatrix").numbers[14]>.3,
                    "Second projectile was not simulated/published");
            const auto &p=advanced.at(second).at("omni:fabric:worldMatrix").numbers;
            require(simulation.beginDrag({float(p[12]),float(p[13]),float(p[14])+2},{0,0,-1},ordinal),
                    "A fired sphere could not be picked");
            simulation.stop(ordinal);
            const auto reset=viewer::stage::read(stage,ordinal,{"usd-prim-type","omni:xform"});
            require(!reset.count(shot) && !reset.count(second),"Reset retained projectile prims");
            require(reset.at("/World/Box").at("omni:xform").numbers==initial.at("/World/Box").at("omni:xform").numbers,
                    "Reset after shooting failed to restore the original scene");
        }
        {
            viewer::PhysicsSimulation simulation(stage,ordinal);
            for(int i=0;i<180;++i) simulation.step(ordinal);
            simulation.shoot({-1,.15f,0},{1,0,0},ordinal);
            for(int i=0;i<30;++i) simulation.step(ordinal);
            require(pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers[12]>.2,
                    "Fired sphere did not transfer momentum to the dynamic box");
            simulation.stop(ordinal);
        }
        {
            viewer::PhysicsSimulation simulation(stage,ordinal);
            require(simulation.beginDrag({0,1,6},{0,0,-1},ordinal),"Could not grab before shooting");
            simulation.moveDrag({0,3,6},{0,0,-1},ordinal);
            simulation.shoot({3,3,3},{1,0,0},ordinal);
            const auto active=viewer::stage::read(stage,ordinal,{"physics:localPos0","physics:jointEnabled"}).at("/__FbikMouseJoint");
            require(simulation.dragging() && active.at("physics:jointEnabled").numbers[0]!=0 &&
                    std::abs(active.at("physics:localPos0").numbers[1]-3)<1e-5,
                    "Firing changed the active drag target/state");
            for(int i=0;i<90;++i) simulation.step(ordinal);
            require(pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers[13]>2,
                    "Firing interrupted the active mouse constraint");
            simulation.endDrag(ordinal);
            simulation.shoot({3,3,3},{1,0,0},ordinal);
            const auto ended=viewer::stage::read(stage,ordinal,{"physics:jointEnabled"}).at("/__FbikMouseJoint");
            require(!simulation.dragging() && ended.at("physics:jointEnabled").numbers[0]==0,
                    "Firing reenabled a released mouse joint");
            for(int i=0;i<120;++i) simulation.step(ordinal);
            require(pose().at("/World/Box").at("omni:fabric:worldMatrix").numbers[13]<.1,
                    "Released body remained attached after firing");
            simulation.stop(ordinal);
        }
        std::cout << "Shooting: origin, normalized velocity, repeated fire, deferred publication, collisions, picking and reset passed.\n";
        viewer::stage::check(ovstage_destroy_instance(stage));
        stage = nullptr;
        viewer::stage::check(ovstage_create_instance(&desc,&stage));
        const auto scaledPath=(root/"tests/data/shooting.usda").u8string();
        op=ovstage_population_open_usd_from_file(stage,viewer::stage::str(scaledPath.c_str()),1,0,
                                               OVSTAGE_POPULATION_DOMAIN_ALL);
        viewer::stage::check(op.status);
        viewer::stage::check(ovstage_population_wait_op(stage,op.op_index,OVSTAGE_TIMEOUT_INFINITE,&wait));
        require(wait.error_op_id_count==0,"Shooting fixture population failed");
        ordinal=1;viewer::stage::seal(stage,ordinal);viewer::stage::hierarchy(stage,ordinal);
        {
            viewer::PhysicsSimulation simulation(stage,ordinal);
            const auto shot=simulation.shoot({0,0,0},{7,0,0},ordinal);
            require(shot!="/__FbikProjectile_0","Shooting overwrote an existing scene object");
            const auto spawn=viewer::stage::read(stage,ordinal,{"radius","physics:velocity","physics:mass"}).at(shot);
            require(std::abs(spawn.at("radius").numbers[0]-15)<1e-5 &&
                    std::abs(spawn.at("physics:velocity").numbers[0]-2000)<1e-4 &&
                    std::abs(spawn.at("physics:mass").numbers[0]-500)<1e-4,
                    "Stage units changed the projectile's physical size/speed/mass");
            for(int i=0;i<6;++i) simulation.step(ordinal);
            const double x=pose().at(shot).at("omni:fabric:worldMatrix").numbers[12];
            require(x>0 && x<35,"Fast sphere tunneled through the thin wall");
            simulation.stop(ordinal);
            const auto reset=viewer::stage::read(stage,ordinal,{"usd-prim-type"});
            require(!reset.count(shot) && reset.count("/__FbikProjectile_0"),
                    "Projectile cleanup removed a user-authored object");
        }
        viewer::stage::check(ovstage_destroy_instance(stage));stage=nullptr;
        std::cout << "Shooting in a static centimeter/Z-up scene: scaled launch, thin-wall CCD and authored-object preservation passed.\n";
        std::cout << "Gravity, contact, child transforms, exact reset and repeatability passed.\n";
    }
    catch (const std::exception &e) { std::cerr << e.what() << '\n'; result = 1; }
    if (stage) ovstage_destroy_instance(stage);
    if (initialized) ovstage_shutdown();
    return result;
}
