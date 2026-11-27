// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: LicenseRef-NvidiaProprietary
//
// NVIDIA CORPORATION, its affiliates and licensors retain all intellectual
// property and proprietary rights in and to this material, related
// documentation and any modifications thereto. Any use, reproduction,
// disclosure or distribution of this material and related documentation
// without an express license agreement from NVIDIA CORPORATION or
// its affiliates is strictly prohibited.

#include "RtxView.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "viewer_imgui_theme.h"
#include <GLFW/glfw3.h>
#include <filesystem>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>

void require(bool value, const char *message)
{
    if (!value)
    {
        std::cerr << "Assertion failed: " << message << std::endl;
        throw std::runtime_error(message);
    }
}
void setAllModes(viewer::RtxView &rtx, fbik::Mode mode)
{
    for (const auto &path : rtx.characterPaths()) rtx.setCharacterMode(path, mode);
}
bool allInMode(const viewer::RtxView &rtx, fbik::Mode mode)
{
    return std::all_of(rtx.characterPaths().begin(), rtx.characterPaths().end(),
        [&](const auto &path) { return rtx.characterMode(path) == mode; });
}
int main(int argc, char **argv)
{
    GLFWwindow *window = nullptr;
    ImGuiContext *context = nullptr;
    int result = 0;
    try
    {
        std::cout << std::unitbuf;
        require(argc == 2, "Expected project root");
        const auto root = std::filesystem::absolute(argv[1]);
        require(glfwInit() != 0, "GLFW initialization failed");
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
        window = glfwCreateWindow(640, 480, "Viewer smoke test", nullptr, nullptr);
        require(window != nullptr, "OpenGL window creation failed");
        glfwMakeContextCurrent(window);
        context = ImGui::CreateContext();
        ImGui::GetIO().IniFilename = nullptr;
        viewer::imgui_theme::init_ui_scale();
        viewer::imgui_theme::apply_kit_dark_style();
        require(viewer::imgui_theme::load_ui_font(window), "Bundled UI font missing");
        ImGui_ImplGLFW_Init(window, false);
        {
            viewer::RtxView rtx;
            rtx.initialize(std::filesystem::absolute(argv[0]).parent_path().u8string());
            const auto file = (root / "tests/data/viewer.usda").u8string();
            rtx.load(file, 640, 480);
            require(rtx.loaded() && rtx.radius() > 1, "Stage failed to load or frame");
            viewer::Camera camera;
            camera.init();
            camera.look_at(viewer::Vec3(5, 3, 5), rtx.center());
            require(!rtx.beginDrag(camera.screenRay(320, 240, 640, 480)) && !rtx.simulating(),
                    "Picking a stage without rigid bodies started physics");
            for (int i = 0; i < 4; ++i)
                rtx.render(camera, 640, 480);
            require(rtx.width() == 640 && rtx.height() == 480, "Initial image size mismatch");
            const auto &pixels = rtx.pixels();
            size_t varied = 0;
            for (size_t i = 4; i < pixels.size(); i += 4)
                varied += pixels[i] != pixels[0] || pixels[i+1] != pixels[1] || pixels[i+2] != pixels[2];
            require(varied > 1000, "Rendered image is uniform");
            std::ofstream image(root / "build/viewer-smoke.ppm", std::ios::binary);
            image << "P6\n640 480\n255\n";
            for (size_t i = 0; i < pixels.size(); i += 4)
                image.write(reinterpret_cast<const char *>(pixels.data() + i), 3);
            image.close();
            rtx.render(camera, 800, 450);
            require(rtx.width() == 800 && rtx.height() == 450, "Resize did not reach RTX");
            bool failed = false;
            try { rtx.load((root / "build/missing.usda").u8string(), 800, 450); }
            catch (const std::exception &) { failed = true; }
            require(failed && rtx.loaded() && rtx.path() == file, "Missing-file load lost previous stage");
            const auto invalid = root / "build/invalid.usda";
            { std::ofstream bad(invalid); bad << "This is not a USD stage.\n"; }
            failed = false;
            try { rtx.load(invalid.u8string(), 800, 450); }
            catch (const std::exception &) { failed = true; }
            require(failed && rtx.loaded() && rtx.path() == file, "Malformed-file load lost previous stage");
            rtx.render(camera, 800, 450);
            rtx.load(file, 640, 480);
            rtx.render(camera, 640, 480);
            // Firing must work even when the loaded scene starts with no rigid bodies.
            viewer::Camera firingCamera;firingCamera.init();
            firingCamera.look_at({2.5f,2,4},{2.5f,2,0});
            camera.look_at({6,3,6},{1,1,0});
            const auto projectilePixels=[&] {
                for(int i=0;i<3;++i) rtx.render(camera,640,480);
                viewer::Vec3 sum(0,0,0);
                const auto &rgba=rtx.pixels();
                for(int y=0;y<480;++y) for(int x=0;x<640;++x) {
                    const size_t pixel=(size_t(y)*640+x)*4;
                    const int r=rgba[pixel],g=rgba[pixel+1],b=rgba[pixel+2];
                    if(r>60 && b>40 && r>2*g && b>2*g) { sum.x+=x;sum.y+=y;++sum.z; }
                }
                if(sum.z) { sum.x/=sum.z;sum.y/=sum.z; }
                return sum;
            };
            require(projectilePixels().z<5,"Projectile color detector matched the static scene");
            require(rtx.shoot(firingCamera, {firingCamera.pos, firingCamera.forward}) && rtx.simulating() && !rtx.animating(),
                    "Firing did not start physics independently of animation");
            for(int i=0;i<6;++i) rtx.stepSimulation();
            const auto launched=projectilePixels();
            require(launched.z>20,"Launched sphere is missing from RTX output");
            {
                std::ofstream shotImage(root/"build/shooting.ppm",std::ios::binary);
                shotImage << "P6\n640 480\n255\n";
                const auto &rgba=rtx.pixels();
                for(size_t i=0;i<rgba.size();i+=4) shotImage.write(reinterpret_cast<const char*>(rgba.data()+i),3);
            }
            for(int i=0;i<6;++i) rtx.stepSimulation();
            const auto moved=projectilePixels();
            require(moved.z>20 && std::hypot(moved.x-launched.x,moved.y-launched.y)>4,
                    "Rendered projectile did not move along its trajectory");
            require(rtx.shoot(firingCamera, {firingCamera.pos, firingCamera.forward}),"Repeated firing failed");
            rtx.stopSimulation();
            require(!rtx.simulating() && projectilePixels().z<5,"Reset retained rendered projectiles");
            require(rtx.shoot(firingCamera, {firingCamera.pos, firingCamera.forward}),"Could not shoot after Reset");
            rtx.stepSimulation();
            rtx.load(file,640,480);
            require(!rtx.simulating() && projectilePixels().z<5,"Scene replacement retained a fired sphere");
            std::cout << "Shooting: visible motion, repeat fire, Reset and scene replacement passed.\n";
            rtx.load((root / "resources/scenes/basic_walk.usda").u8string(), 640, 480);
            require(rtx.characterJointCount() > 0 && rtx.characterRadius() > 0,
                    "Character framing data is missing");
            require(rtx.collisionExclusions().size()>=22,
                    "Viewer did not expose the initialized collision exclusions");
            require(std::abs(rtx.animationStart()) < 1e-6 && std::abs(rtx.animationEnd() - 8) < 1e-6,
                    "Timeline did not read the USD time range in seconds");
            const auto initialCharacter = rtx.characterCenter();
            rtx.seekAnimation(4);
            require(!rtx.simulating() && std::abs(rtx.animationTime() - 4) < 1e-6,
                    "Scrubbing started physics or failed to update time");
            require((rtx.characterCenter() - initialCharacter).magnitude() > 1,
                    "Scrubbing did not update character framing/follow position");
            rtx.showBoneColliders(true);
            rtx.render(camera, 640, 480);
            require(std::abs(rtx.animationTime() - 4) < 1e-6, "Rendering advanced a paused timeline");
            rtx.stopSimulation();
            require(std::abs(rtx.animationTime()) < 1e-6 &&
                    (rtx.characterCenter() - initialCharacter).magnitude() < 1e-4,
                    "Reset did not restore a scrubbed character without physics");
            rtx.showBoneColliders(false);
            require(rtx.initialCamera() != nullptr, "Walk scene camera is missing");
            camera = *rtx.initialCamera();
            viewer::Vec3 boxPixel{0, 0, 0};
            const auto boxHeightInImage = [&] {
                for (int i = 0; i < 4; ++i) rtx.render(camera, 640, 480);
                double sum = 0, sumX = 0, count = 0;
                const auto &rgba = rtx.pixels();
                for (int y = 0; y < 480; ++y)
                    for (int x = 0; x < 640; ++x)
                    {
                        const size_t pixel = (y * 640 + x) * 4;
                        if (rgba[pixel] > 80 && rgba[pixel] > 1.35 * rgba[pixel+1] && rgba[pixel] > 1.35 * rgba[pixel+2])
                        { sum += y; sumX += x; ++count; }
                    }
                require(count > 50, "Dynamic box is not visible in RTX image");
                boxPixel = {float(sumX/count + 0.5), float(sum/count + 0.5), 0};
                std::cout << "Box image centroid: " << sum/count << " pixels=" << count << std::endl;
                return sum / count;
            };
            const auto startY = boxHeightInImage();
            require(!rtx.beginDrag({{20, 3, 0}, {0, 1, 0}}) && !rtx.simulating(),
                    "Missing a body started simulation");
            require(rtx.beginDrag(camera.screenRay(boxPixel.x, boxPixel.y, 640, 480)),
                    "Could not pick the rendered box before starting simulation");
            require(rtx.simulating() && !rtx.animating() && std::abs(rtx.animationTime()) < 1e-6,
                    "Picking started animation");
            require(std::abs(boxHeightInImage() - startY) < 3, "Picking moved the initial box");
            rtx.endDrag();
            rtx.stopSimulation();
            rtx.startSimulation();
            require(rtx.simulating(), "Start did not enter simulation");
            for (int i = 0; i < 180; ++i)
            {
                rtx.stepSimulation();
                if (i % 10 == 0) rtx.render(camera, 640, 480);
            }
            const auto endY = boxHeightInImage();
            require(!rtx.animating() && std::abs(rtx.animationTime()) < 1e-6 &&
                    (rtx.characterCenter() - initialCharacter).magnitude() < 1e-4,
                    "Starting physics also started animation");
            require(std::abs(endY - startY) > 30, "RTX did not show the falling box motion");
            camera.pos.x += 0.01f; // Camera hierarchy updates must preserve the simulated pose.
            require(std::abs(boxHeightInImage() - endY) < 3, "Camera movement reset simulated geometry");
            require(rtx.beginDrag(camera.screenRay(boxPixel.x, boxPixel.y, 640, 480)),
                    "Rendered resting box could not be picked");
            rtx.moveDrag(camera.screenRay(boxPixel.x, boxPixel.y - 100, 640, 480));
            for (int i = 0; i < 120; ++i)
            {
                rtx.stepSimulation();
                if (i % 10 == 0) rtx.render(camera, 640, 480);
            }
            const auto liftedY = boxHeightInImage();
            require(endY - liftedY > 30, "RTX did not display mouse-joint motion");
            rtx.endDrag();
            require(!rtx.dragging(), "Mouse release retained joint");
            for (int i = 0; i < 180; ++i) rtx.stepSimulation();
            require(boxHeightInImage() - liftedY > 30, "Released box did not fall after dragging");
            rtx.stopSimulation();
            require(!rtx.simulating(), "Stop did not leave simulation");
            require(std::abs(boxHeightInImage() - startY) < 3, "RTX did not show restored pose");
            const auto boxX = [&] {
                boxHeightInImage();
                double sum=0,count=0;
                const auto &rgba=rtx.pixels();
                for (int y=0;y<480;++y) for (int x=0;x<640;++x) {
                    const auto i=(y*640+x)*4;
                    if (rgba[i]>80 && rgba[i]>1.35*rgba[i+1] && rgba[i]>1.35*rgba[i+2]) {sum+=x;++count;}
                }
                require(count>50,"Animated test cube is not visible");
                return sum/count;
            };
            const auto saveFrame = [&](const char *name) {
                std::ofstream out(root/"build"/name,std::ios::binary);
                out << "P6\n640 480\n255\n";
                const auto &rgba=rtx.pixels();
                for(size_t i=0;i<rgba.size();i+=4) out.write(reinterpret_cast<const char*>(rgba.data()+i),3);
            };
            rtx.startAnimation();
            require(!rtx.animating() && !rtx.simulating(),"Animation started physics while stopped");
            rtx.startSimulation();
            rtx.startAnimation();
            require(rtx.animating() && rtx.simulating(),"Animation did not start during simulation");
            for(int i=0;i<20;++i) rtx.stepSimulation();
            const double fallingBeforePause=boxHeightInImage();
            rtx.stopAnimation();
            require(!rtx.animating() && rtx.simulating(),"Stopping animation stopped physics");
            for(int i=0;i<30;++i) rtx.stepSimulation();
            require(std::abs(boxHeightInImage()-fallingBeforePause)>10,"Physics did not continue while animation was stopped");
            rtx.startAnimation();
            for(int i=20;i<75;++i) rtx.stepSimulation();
            const double beforePush=boxX();saveFrame("walk-before.ppm");
            for(int i=75;i<420;++i) {
                rtx.stepSimulation();
                if(i%20==0) rtx.render(camera,640,480);
                if(i==180) saveFrame("walk-middle.ppm");
            }
            const double afterPush=boxX();saveFrame("walk-after.ppm");
            require(std::abs(afterPush-beforePush)>25,"RTX did not show the character pushing the cube");
            rtx.stopAnimation();
            require(!rtx.animating() && rtx.simulating(),"Stop animation did not leave physics running");
            require(std::abs(boxX()-afterPush)<3,"Stop animation reset the cube");
            rtx.startAnimation();rtx.stepSimulation();
            require(std::abs(boxX()-afterPush)<3,"Resuming animation reset the scene");
            rtx.stopSimulation();
            require(std::abs(boxHeightInImage()-startY)<3,"Stop simulation did not reset the scene");
            require(!rtx.animating(),"Stopping physics left animation active");
            std::cout << "Checking timeline loop and final-pose hold.\n" << std::flush;
            rtx.startSimulation();
            rtx.setAnimationLoop(true);
            rtx.seekAnimation(rtx.animationEnd() - 0.005);
            rtx.startAnimation();
            rtx.stepSimulation();
            require(rtx.animating() && rtx.animationTime() < 0.02, "Loop did not wrap to the clip start");
            rtx.setAnimationLoop(false);
            rtx.seekAnimation(rtx.animationEnd() - 0.005);
            rtx.stepSimulation();
            require(!rtx.animating() && std::abs(rtx.animationTime() - rtx.animationEnd()) < 1e-6,
                    "Non-looping playback did not hold its final pose");
            rtx.stopSimulation();
            std::cout << "Timeline loop and final-pose hold passed.\n" << std::flush;
            rtx.seekAnimation(.5);
            const auto releaseCenter=rtx.characterCenter();
            setAllModes(rtx, fbik::Mode::Ragdoll);
            require(!rtx.simulating() && rtx.boneJointCount()==22,
                    "Selecting ragdoll started simulation or lost joints");
            require((rtx.characterCenter()-releaseCenter).magnitude()<.001,"Selecting ragdoll changed the held pose");
            rtx.startSimulation();
            rtx.startAnimation();
            rtx.seekAnimation(4);
            require(!rtx.animating() && std::abs(rtx.animationTime()-.5)<1e-6,"Animation changed the ragdoll pose/time");
            for(int i=0;i<180;++i) {
                rtx.stepSimulation();
                if(i%20==0) rtx.render(camera,640,480);
            }
            std::cout << "Ragdoll center: " << releaseCenter.y << " -> " << rtx.characterCenter().y << '\n';
            require(rtx.characterCenter().y<releaseCenter.y-.3f,"Ragdoll framing did not follow the falling skeleton");
            rtx.render(camera,640,480);saveFrame("ragdoll.ppm");
            const auto heldCenter=rtx.characterCenter();
            camera.pos.x+=.01f;
            rtx.showBoneColliders(true);
            rtx.render(camera,640,480);
            require((rtx.characterCenter()-heldCenter).magnitude()<.001,"Rendering moved the paused ragdoll");
            setAllModes(rtx, fbik::Mode::Kinematic);
            require((rtx.characterCenter()-releaseCenter).magnitude()<.001,"Kinematic did not restore the held animation pose");
            rtx.stepSimulation();
            rtx.seekAnimation(.75); // Release a paused target that has not had a physics step yet.
            const auto scrubbedCenter=rtx.characterCenter();
            setAllModes(rtx, fbik::Mode::Ragdoll);
            rtx.stepSimulation();
            require((rtx.characterCenter()-scrubbedCenter).magnitude()<.03,"Ragdoll released an old physics pose after scrubbing");
            rtx.stopSimulation();
            require(allInMode(rtx, fbik::Mode::Ragdoll) && std::abs(rtx.animationTime())<1e-6 &&
                    (rtx.characterCenter()-initialCharacter).magnitude()<.001,"Reset did not restore the ragdoll start pose");
            rtx.startSimulation();rtx.stepSimulation();
            setAllModes(rtx, fbik::Mode::Kinematic);
            rtx.stopSimulation();rtx.showBoneColliders(false);
            std::cout << "Ragdoll playback, paused transitions, rendering and reset passed.\n" << std::flush;
            setAllModes(rtx, fbik::Mode::QuasiStatic);
            require(!rtx.simulating(),"Selecting quasi static started simulation");
            rtx.startSimulation();rtx.startAnimation();rtx.seekAnimation(4);
            require(!rtx.animating() && std::abs(rtx.animationTime())<1e-6,"Animation changed the quasi static pose/time");
            for(int i=0;i<60;++i) rtx.stepSimulation();
            rtx.render(camera,640,480);
            require((rtx.characterCenter()-initialCharacter).magnitude()<.1,"Quasi static character fell or acquired momentum");
            rtx.stopSimulation();
            require(allInMode(rtx, fbik::Mode::QuasiStatic) &&
                    (rtx.characterCenter()-initialCharacter).magnitude()<.001,"Reset lost quasi static mode or the start pose");
            rtx.startSimulation();rtx.stepSimulation();setAllModes(rtx, fbik::Mode::Kinematic);
            rtx.stopSimulation();
            std::cout << "Quasi static playback, rendering and reset passed.\n" << std::flush;
            setAllModes(rtx, fbik::Mode::Follow);
            require(!rtx.simulating(),"Selecting Follow started simulation");
            const auto followInitial=rtx.characterCenter();
            rtx.seekAnimation(.5);
            require(!rtx.simulating() && (rtx.characterCenter()-followInitial).magnitude()<.001,
                    "Seeking Follow before simulation moved the held pose");
            rtx.seekAnimation(0);
            rtx.setFollowSettings({400,40});
            rtx.startSimulation();
            for(int i=0;i<30;++i) rtx.stepSimulation();
            rtx.render(camera,640,480);
            const auto followBefore=rtx.pixels();
            rtx.startAnimation();
            for(int i=0;i<60;++i) rtx.stepSimulation();
            require(rtx.animating() && std::abs(rtx.animationTime()-1)<1e-6,"Follow did not advance animation");
            rtx.render(camera,640,480);saveFrame("follow-walk.ppm");
            size_t followChanged=0;
            for(size_t i=0;i<followBefore.size();++i)
                if(std::abs(int(followBefore[i])-int(rtx.pixels()[i]))>20) ++followChanged;
            require(followChanged>500,"Follow did not animate the rendered skin");
            rtx.stopAnimation();
            for(int i=0;i<60;++i) rtx.stepSimulation();
            require(std::abs(rtx.animationTime()-1)<1e-6 && rtx.simulating(),"Held Follow pose advanced animation or stopped physics");
            const auto followHeld=rtx.characterCenter();
            rtx.seekAnimation(3);
            require((rtx.characterCenter()-followHeld).magnitude()<.001,"Seeking Follow teleported the displayed body");
            for(int i=0;i<90;++i) rtx.stepSimulation();
            require((rtx.characterCenter()-followHeld).magnitude()>.2,"Follow did not approach the scrubbed target");
            const auto followPaused=rtx.characterCenter();
            rtx.render(camera,640,480);rtx.render(camera,640,480);
            require((rtx.characterCenter()-followPaused).magnitude()<.001,"Rendering advanced Follow physics");
            setAllModes(rtx, fbik::Mode::Ragdoll);
            require((rtx.characterCenter()-followPaused).magnitude()<.001,"Follow-to-ragdoll snapped the pose");
            setAllModes(rtx, fbik::Mode::Follow);
            rtx.stopSimulation();
            require(allInMode(rtx, fbik::Mode::Follow) && std::abs(rtx.animationTime())<1e-6 &&
                    (rtx.characterCenter()-initialCharacter).magnitude()<.001,"Follow reset lost mode, pose or time");
            rtx.startSimulation();rtx.stepSimulation();
            setAllModes(rtx, fbik::Mode::Kinematic);rtx.stopSimulation();
            std::cout << "Follow animation, skinning, held targets, seeking, mode transitions and restart passed.\n";
            std::cout << "Restarting simulation before scene replacement.\n";
            rtx.startSimulation();
            std::cout << "Stepping before scene replacement.\n";
            rtx.stepSimulation();
            std::cout << "Picking before scene replacement.\n";
            require(rtx.beginDrag({{0, 4, 6}, {0, 0, -1}}), "Grab before scene replacement failed");
            std::cout << "Replacing scene.\n";
            rtx.load((root / "tests/data/gravity.usda").u8string(), 640, 480);
            require(!rtx.dragging(), "Scene replacement retained drag state");
            require(!rtx.simulating(), "Loading a new stage retained the old simulation");
            require(rtx.characterJointCount() == 0 && rtx.boneColliderCount() == 0,
                    "Gravity fixture retained a character after replacing the walk scene");
            rtx.render(camera, 640, 480);
            rtx.load((root / "tests/data/capsules.usda").u8string(), 640, 480);
            require(rtx.boneColliderCount()==3,
                    "Viewer did not initialize the capsule fixture with capsules");
            require(rtx.collisionExclusions().size()==1,
                    "Reload did not replace the collision exclusion report");
            camera.init();camera.look_at({25,20,30},{8,8,4});
            const auto orangePixels=[&] {
                for (int i=0;i<6;++i) rtx.render(camera,640,480);
                size_t count=0;const auto &rgba=rtx.pixels();
                for (size_t i=0;i<rgba.size();i+=4)
                    count+=rgba[i]>70 && rgba[i]>rgba[i+1]*1.1 && rgba[i+1]>rgba[i+2]*1.3;
                return count;
            };
            const auto hiddenCapsules=orangePixels();
            rtx.showBoneColliders(true);
            require(orangePixels()>hiddenCapsules+100,"Show bone colliders did not render the capsules");
            saveFrame("capsules.ppm");
            rtx.showBoneColliders(false);
            require(orangePixels()<hiddenCapsules+50,"Hide bone colliders retained visible capsules");
            std::cout << "Capsule initialization and RTX visibility passed.\n";
            rtx.load((root / "resources/scenes/hanging_boxes.usda").u8string(), 640, 480);
            require(rtx.characterJointCount() > 0 && std::abs(rtx.animationEnd() - 16) < 1e-6,
                    "Hanging demo did not load its character and extended walk");
            require(rtx.initialCamera() != nullptr, "Hanging demo camera is missing");
            camera = *rtx.initialCamera();
            const auto hangingStart = rtx.characterCenter();
            const auto cyanCenter = [&] {
                for (int i = 0; i < 6; ++i) rtx.render(camera, 640, 480);
                size_t blue = 0, cyan = 0;
                double xSum = 0, ySum = 0;
                const auto &rgba = rtx.pixels();
                for (int y = 0; y < 480; ++y) for (int x = 0; x < 640; ++x) {
                    const size_t i = size_t(y * 640 + x) * 4;
                    const auto r = rgba[i], g = rgba[i + 1], b = rgba[i + 2];
                    blue += b > 70 && b > 1.6 * g && b > 1.6 * r;
                    // Reject the blue box's lighter top face when locating cyan.
                    if (g > 50 && g > 1.5 * r && b > 1.5 * r && g > .8 * b) {
                        ++cyan; xSum += x; ySum += y;
                    }
                }
                require(blue > 50 && cyan > 20, "Both hanging boxes must be visible in RTX");
                return viewer::Vec3(float(xSum / cyan), float(ySum / cyan), 0);
            };
            const auto hangingBefore = cyanCenter();
            saveFrame("hanging-before.ppm");
            require(rtx.beginDrag({{6, 2.06f, 3.535f}, {-1, 0, 0}}), "Viewer could not pick the hanging box");
            rtx.moveDrag({{6, 2.06f, 4.135f}, {-1, 0, 0}});
            for (int i = 0; i < 120; ++i) rtx.stepSimulation();
            require((cyanCenter() - hangingBefore).magnitude() > 3, "RTX did not display the suspended box swinging");
            saveFrame("hanging-drag.ppm");
            rtx.endDrag();
            rtx.stopSimulation();
            const auto hangingReset = cyanCenter();
            saveFrame("hanging-reset.ppm");
            std::cout << "Hanging cyan centroid before/reset: " << hangingBefore.x << "," << hangingBefore.y
                      << " / " << hangingReset.x << "," << hangingReset.y << std::endl;
            require((hangingReset - hangingBefore).magnitude() < 3, "RTX did not reset the hanging box");
            setAllModes(rtx, fbik::Mode::Follow);
            rtx.setAnimationLoop(false);
            rtx.startSimulation();
            rtx.startAnimation();
            for (int i = 0; i < 480; ++i) {
                rtx.stepSimulation();
                if(i==300) {
                    const auto before=rtx.characterCenter();
                    const double time=rtx.animationTime();
                    firingCamera.look_at({3,1.4f,-1},{0,1.4f,-1});
                    require(rtx.shoot(firingCamera, {firingCamera.pos, firingCamera.forward}),"Could not shoot during animated Follow");
                    require(rtx.animating() && rtx.animationTime()==time &&
                            (rtx.characterCenter()-before).magnitude()<1e-4,
                            "Firing interrupted or rewound the animated character");
                    rtx.render(camera,640,480);
                }
                if(i==284) {
                    viewer::Camera contactCamera;contactCamera.init();
                    contactCamera.look_at({3,1.6f,-.7f},{0,1.2f,-.7f});
                    rtx.render(contactCamera,640,480);
                    saveFrame("hanging-contact.ppm");
                }
            }
            rtx.render(camera, 640, 480);
            require((rtx.characterCenter() - hangingStart).magnitude() > 1,
                    "Hanging demo's SOMA did not walk through the scene");
            saveFrame("hanging-walk.ppm");
            rtx.stopSimulation();
            require(std::abs(rtx.animationTime()) < 1e-6 &&
                    (rtx.characterCenter() - hangingStart).magnitude() < .001,
                    "Hanging demo reset did not restore the character and timeline");
            std::cout << "Hanging boxes: rendering, swing, reset and SOMA playback passed.\n";

            // Exercise the comparison scene through the same API used by the viewer controls.
            const auto comparison=(root/"resources/scenes/three_characters.usda").u8string();
            rtx.load(comparison,640,480);
            const std::vector<std::string> characters={"/World/Character/Soma","/World/Character2/Soma","/World/Character3/Soma"};
            require(rtx.characterPaths()==characters && rtx.boneColliderCount()==69 && rtx.boneJointCount()==66,
                    "Three-character scene did not initialize independent skeletons and bodies");
            const float stiffness[]={25,400,1600};
            for(size_t i=0;i<characters.size();++i) {
                const auto response=rtx.characterResponse(characters[i]);
                require(response && response->stiffness==stiffness[i] && response->dampingRatio==1,
                        "Authored character response did not reach the viewer");
            }
            require(!rtx.simulating() && !rtx.animating(),"Comparison scene started playback on load");
            setAllModes(rtx, fbik::Mode::Follow); // Same default as the application's scene loader.
            camera=*rtx.initialCamera();
            for(int i=0;i<4;++i) rtx.render(camera,640,480);
            saveFrame("three-characters.ppm");
            const auto comparisonStart=rtx.characterCenter();
            // Check the viewer-to-physics wiring as well as retained UI values.
            float comparisonDeflection[2]={};
            for(int trial=0;trial<2;++trial) {
                if(trial) rtx.startSimulation(); // Second override changes a running simulation.
                rtx.setCharacterResponse(characters[0],{trial ? 1600.f : 25.f,1});
                // Projectiles now release a character. Use a sustained drag to compare Follow gains.
                require(rtx.beginDrag({{4,1.3f,0},{-1,0,0}}),"Comparison drag did not acquire the character");
                rtx.moveDrag({{4.6f,1.3f,0},{-1,0,0}});
                for(int i=0;i<90;++i) {
                    rtx.stepSimulation();
                    comparisonDeflection[trial]=std::max(comparisonDeflection[trial],
                        (rtx.characterCenter()-comparisonStart).magnitude());
                }
                rtx.endDrag();
                rtx.stopSimulation();
            }
            std::cout << "Viewer drag deflection (25/1600): " << comparisonDeflection[0]
                      << ", " << comparisonDeflection[1] << " m\n";
            require(comparisonDeflection[0]>.02f && comparisonDeflection[0]>comparisonDeflection[1]*1.3f,
                    "Viewer response controls did not change the simulated drag response");
            rtx.startSimulation();
            rtx.startAnimation();
            for(int i=0;i<120;++i) rtx.stepSimulation();
            const double responseTime=rtx.animationTime();
            const auto responsePose=rtx.characterCenter();
            rtx.setCharacterResponse(characters[0],{100,.7f});
            require(rtx.simulating() && rtx.animating() && rtx.animationTime()==responseTime &&
                    (rtx.characterCenter()-responsePose).magnitude()<1e-5,
                    "Live response change disturbed playback or teleported the character");
            require(rtx.characterResponse(characters[1])->stiffness==400 && rtx.characterResponse(characters[2])->stiffness==1600,
                    "Changing one response changed another character");
            bool invalidResponse=false;
            try { rtx.setCharacterResponse(characters[0],{-1,1}); }
            catch(const std::runtime_error &) { invalidResponse=true; }
            require(invalidResponse && rtx.characterResponse(characters[0])->stiffness==100,
                    "Invalid response replaced the last valid setting");
            bool unknownResponse=false;
            try { rtx.setCharacterResponse("/World/Unknown",{}); }
            catch(const std::runtime_error &) { unknownResponse=true; }
            require(unknownResponse,"Unknown character response was accepted by the viewer");
            rtx.clearCharacterResponse(characters[1]);
            rtx.setFollowSettings({625,50});
            rtx.stopSimulation();
            require(allInMode(rtx, fbik::Mode::Follow) && rtx.animationTime()==0 &&
                    (rtx.characterCenter()-comparisonStart).magnitude()<.001,
                    "Comparison Reset failed to restore the pose, time and mode");
            require(rtx.characterResponse(characters[0])->stiffness==100 &&
                    rtx.characterResponse(characters[0])->dampingRatio==.7f &&
                    !rtx.characterResponse(characters[1]) && rtx.followSettings().stiffness==625,
                    "Reset discarded response overrides or scene fallback");
            rtx.startSimulation();
            for(int i=0;i<30;++i) rtx.stepSimulation();
            setAllModes(rtx, fbik::Mode::Ragdoll);
            rtx.setCharacterResponse(characters[2],{800,1});
            require(allInMode(rtx, fbik::Mode::Ragdoll),"Response change switched character mode");
            setAllModes(rtx, fbik::Mode::Follow);
            rtx.stepSimulation();
            require(rtx.characterResponse(characters[2])->stiffness==800,"Mode transition discarded a response");
            rtx.stopSimulation();
            // Invalid scene metadata must preserve the currently loaded scene and user overrides.
            const auto badResponse=root/"build/invalid-response.usda";
            {
                std::ofstream bad(badResponse);
                bad << "#usda 1.0\n( subLayers = [@" << comparison << "@] )\n"
                       "over \"World\" { over \"Character\" { over \"Soma\" {\n"
                       "custom float fbik:poseStiffness = -1\n} } }\n";
            }
            bool badScene=false;
            try { rtx.load(badResponse.u8string(),640,480); }
            catch(const std::runtime_error &) { badScene=true; }
            require(badScene && rtx.path()==comparison && rtx.characterResponse(characters[0])->stiffness==100,
                    "Invalid authored response replaced the previous scene");
            rtx.load(comparison,640,480);
            require(rtx.characterResponse(characters[0])->stiffness==25 &&
                    rtx.characterResponse(characters[1])->stiffness==400 && rtx.characterResponse(characters[2])->stiffness==1600,
                    "Reload failed to restore authored responses");
            rtx.load((root/"resources/scenes/basic_walk.usda").u8string(),640,480);
            require(rtx.characterPaths().size()==1 && !rtx.characterResponse(characters[0]),
                    "Scene replacement leaked comparison responses into the basic walk");
            // Bodyless skeletons are valid assets, but cannot have physics response controls.
            rtx.load((root/"tests/data/pose_response.usda").u8string(),640,480);
            require(rtx.characterPaths()==std::vector<std::string>{"/World/Medium","/World/Soft","/World/Stiff"},
                    "Viewer listed a bodyless character as configurable");
            for(int running=0;running<2;++running) {
                if(running) rtx.startSimulation();
                bool emptyRejected=false;
                try { rtx.setCharacterResponse("/World/Empty",{}); }
                catch(const std::runtime_error &) { emptyRejected=true; }
                require(emptyRejected,"Bodyless response validation changed across simulation start");
                rtx.setCharacterResponse("/World/Soft",{100,1});
            }
            rtx.stepSimulation();rtx.stopSimulation();
            std::cout << "Three characters: authored responses, live edits, Reset, mode transitions and reload passed.\n";

            rtx.load((root/"tests/data/projectile_characters.usda").u8string(),640,480);
            setAllModes(rtx, fbik::Mode::Follow);
            rtx.startSimulation();
            rtx.startAnimation();
            firingCamera.look_at({-1,5,3},{0,5,3});
            require(rtx.shoot(firingCamera, {firingCamera.pos, firingCamera.forward}), "Could not launch non-character projectile");
            for(int i=0;i<10;++i) rtx.stepSimulation();
            require(allInMode(rtx,fbik::Mode::Follow), "A projectile hitting a scene prop changed character modes");
            // An offset cursor ray must select the target; neither camera forward nor the
            // cursor's parallel direction from the camera would hit this character.
            firingCamera.look_at({-1,2.5f,2},{-1,2.5f,0});
            require(rtx.shoot(firingCamera, {{-1,2.5f,3},{1,0,0}}), "Could not launch cursor-targeted projectile");
            for (int i=0; i<30 && rtx.characterMode("/World/Medium")!=fbik::Mode::Ragdoll; ++i)
                rtx.stepSimulation();
            require(rtx.characterMode("/World/Medium")==fbik::Mode::Ragdoll,
                    "Projectile hit did not ragdoll the struck character");
            require(rtx.characterMode("/World/Soft")==fbik::Mode::Follow &&
                    rtx.characterMode("/World/Stiff")==fbik::Mode::Follow && rtx.animating(),
                    "Projectile changed an unhit character or stopped its animation");
            const auto hitTime=rtx.animationTime();
            for(int i=0;i<12;++i) rtx.stepSimulation();
            require(rtx.animationTime()>hitTime && rtx.animating(), "Unhit characters stopped advancing");
            rtx.stopAnimation();
            rtx.setCharacterMode("/World/Soft",fbik::Mode::Kinematic);
            rtx.setCharacterMode("/World/Stiff",fbik::Mode::Kinematic);
            const auto heldRagdoll=rtx.characterCenter();
            rtx.seekAnimation(1.5);
            require((rtx.characterCenter()-heldRagdoll).magnitude()<.001,
                    "Mixed-mode seek moved a paused ragdoll with its animated parent");
            rtx.showBoneColliders(true);
            camera.look_at({-5,5,10},{0,2.5f,3});
            rtx.render(camera,640,480);
            saveFrame("projectile-mixed-modes.ppm");
            require(rtx.characterMode("/World/Medium")==fbik::Mode::Ragdoll,
                    "Repeated contacts or rendering replaced the ragdoll mode");
            bool invalidMode=false;
            try { rtx.setCharacterMode("/World/Medium",static_cast<fbik::Mode>(99)); }
            catch(const std::runtime_error &) { invalidMode=true; }
            require(invalidMode && (rtx.characterCenter()-heldRagdoll).magnitude()<.001,
                    "Invalid mode changed the current character state");
            setAllModes(rtx,fbik::Mode::Ragdoll);
            const auto allHeld=rtx.characterCenter();
            rtx.seekAnimation(.25); // A bodyless rig remains animated, but there are no animation body targets.
            require((rtx.characterCenter()-allHeld).magnitude()<.001,
                    "Bodyless animation moved a paused ragdoll when all body targets were empty");
            setAllModes(rtx,fbik::Mode::Follow);
            require(allInMode(rtx,fbik::Mode::Follow), "Caller loop failed to restore all character modes");
            rtx.stopSimulation();
            rtx.load((root/"tests/data/projectile_characters.usda").u8string(),640,480);
            require(allInMode(rtx,fbik::Mode::Kinematic), "Reload retained a projectile ragdoll override");
            setAllModes(rtx,fbik::Mode::Follow);
            firingCamera.look_at({-1,2.5f,3},{-1,2.5f,0});
            require(rtx.shoot(firingCamera,{{-1,8,3},{1,0,0}}), "A cursor ray miss prevented firing");
            for(int i=0;i<20 && rtx.characterMode("/World/Medium")!=fbik::Mode::Ragdoll;++i)
                rtx.stepSimulation();
            require(rtx.characterMode("/World/Medium")==fbik::Mode::Ragdoll,
                    "A missed cursor ray did not fire from the camera along its direction");
            rtx.stopSimulation();
            std::cout << "Projectile-selected ragdoll, mixed-mode animation, seeking and reload passed.\n";

            rtx.load((root/"resources/scenes/joint_limits.usda").u8string(),640,480);
            require(rtx.characterPaths().size()==2 && rtx.boneJointCount()==44,
                    "Joint limits comparison did not load both complete characters");
            require(rtx.initialCamera()!=nullptr,"Joint limits comparison needs its authored camera");
            camera=*rtx.initialCamera();
            for(int i=0;i<4;++i) rtx.render(camera,640,480);
            saveFrame("joint-limits-before.ppm");
            const auto comparisonCenter=rtx.characterCenter();
            setAllModes(rtx,fbik::Mode::Ragdoll);
            rtx.startSimulation();
            for(int i=0;i<180;++i) rtx.stepSimulation();
            require(rtx.characterCenter().y<comparisonCenter.y-.5f,"Joint limits demo ragdoll did not fall");
            for(int i=0;i<4;++i) rtx.render(camera,640,480);
            saveFrame("joint-limits-ragdoll.ppm");
            rtx.stopSimulation();
            require((rtx.characterCenter()-comparisonCenter).magnitude()<.001f,
                    "Reset did not restore the joint limits comparison pose");
            rtx.startSimulation();rtx.stepSimulation();rtx.stopSimulation();
            std::cout << "Joint limits comparison rendering, ragdoll and Reset passed.\n";

            glViewport(0, 0, 640, 480);
            glClear(GL_COLOR_BUFFER_BIT);
            ImGui_ImplGLFW_NewFrame();
            ImGui::Begin("USD Viewer");
            ImGui::Button("Load USD...");
            ImGui::End();
            ImGui::Render();
            ImGui_ImplGLFW_RenderDrawData(ImGui::GetDrawData());
            require(glGetError() == GL_NO_ERROR, "ImGui/OpenGL rendering failed");
            std::cout << "RTX rendering, framing, resize, reload, failed-load recovery and ImGui passed.\n";
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        result = 1;
    }
    if (context)
    {
        ImGui_ImplGLFW_Shutdown();
        ImGui::DestroyContext(context);
    }
    if (window)
        glfwDestroyWindow(window);
    glfwTerminate();
    return result;
}
