# FBIK with PhysX

The FBIK module turns a USD skeleton and its skinned meshes into a physical character automatically. The idea is to let animation provide the desired pose while PhysX resolves contacts, joint constraints, and motion: characters can follow animation, yield to obstacles, or become ragdolls. The module builds collision bodies and joints, maps animation to physics targets, and reconstructs the skeleton from simulated bodies. PhysX is the solver; there is no separate custom IK solver.

## Viewer and quick start

The viewer demonstrates the module with walking, three-character, hanging-box, and joint-limit comparison scenes. It handles animation, skinning, RTX rendering, and interaction. Build on Windows x64 with Visual Studio's C++ tools and bundled CMake/Ninja, plus an RTX-capable NVIDIA GPU and a driver compatible with the bundled ovrtx SDK. Run from this repository directory:

```bat
setup_deps.bat
build.bat
run.bat
```

Setup downloads the pinned SDKs; the build produces Debug and Release executables. To open another asset, use **Load USD...** or `run.bat --scene "D:\assets\scene.usd"`. Physics starts on scene load; **Play animation** starts the character animation. **Mode** selects character behavior, **Scene** adjusts stiffness, and **View** exposes colliders, framing, camera following, and movie recording (requires FFmpeg on PATH). Shift-drag moves dynamic objects; Space shoots toward the surface under the cursor and turns a struck character into a ragdoll. P pauses physics; Reload restores the scene.

Choose **Joint limits** from the scene selector, then select **Ragdoll**. The left character has normal angular limits; the right has unrestricted hinge rotation, swing and twist. Both use the same rig, starting pose, height and damping. Joint anchors, hinge axes and fixed connections remain intact.

For an unattended render, run the following after building. It exits after eight frames and writes an image without opening the viewer window:

```bat
build\Release\fbik_viewer.exe --scene resources\scenes\hanging_boxes.usda --frames 8 --screenshot build\hanging-boxes.ppm
```

## Module API

[`fbik::Module`](src/fbik/Fbik.h) is a standalone C++ API. The caller owns the stage, animation sampling, and simulation clock; the module owns generated in-memory USD content. Source assets are never modified.

| Method | Purpose |
| --- | --- |
| `init(stage, ordinal, minSkinWeight, jointDamping)` | Discover skeletons and build bodies, joints, and collision filters before physics attaches. Return creation statistics. |
| `characters()` | Get skeleton paths, owning character paths, and bone order. |
| `updateTargets(poses)` | Map animation poses to local/world body targets. |
| `readPoses(referencePoses, ordinal)` | Reconstruct bone poses after physics publishes body transforms. |
| `setCharacterMode(path, mode, ordinal, velocityPolicy)` | Change one character's mode. |
| `characterMode(path)` | Read a character's mode. |
| `characterForBody(path)` | Resolve a collision body to its character; empty for unknown bodies. |
| `collisionExclusions()` / `showColliders(...)` | Inspect collision filtering / toggle generated collider visibility. |

A `Pose` contains the skeleton path, character-world transform, and character-space bone transforms in `Character::joints` order. Matrices use USD's row-vector convention, with translation in elements 12-14.

The frame flow is **animation poses -> body targets -> physics -> reconstructed bone poses -> skinning**. Fixed bone-to-body offsets connect the two representations. Bones without bodies retain their reference local transforms, so fingers and facial bones follow their simulated hand or head. Refresh reference poses from animation in Follow; capture them when entering Ragdoll or QuasiStatic. Simulation output is not resubmitted as control input.

Mode changes seal a control ordinal that the caller submits through `PhysicsSimulation::applyControlChanges()` before stepping. Repeating a mode is a no-op. `VelocityPolicy::Reset` is the default; `Preserve` keeps impact momentum. To control all characters, loop over unique character paths and submit each change. Contact detection and projectile-to-ragdoll policy belong to the caller.

## Modes and animation response

| Mode | Behavior |
| --- | --- |
| Kinematic | Animation positions bodies exactly; skeletal constraints are disabled. |
| Follow | Dynamic bodies track animation through springs, with contacts and joint limits active; character gravity is off. |
| Ragdoll | Animation tracking stops; gravity, contacts, and joint constraints drive the character. |
| QuasiStatic | Gravity is off and the physics wrapper clears velocities each tick; contacts and joints still correct positions. |

The module initializes in Kinematic; the viewer selects Follow on load. QuasiStatic is an approximation, not an equilibrium solver.

Follow uses four internal physics steps per 60 Hz animation tick to keep skeletal constraints accurate under contact loads. Follow adds world-to-body D6 joints with linear and quaternion SLERP acceleration drives. Every body, including the root and feet, can yield; there is no foot pinning or balance controller. Contacts and limits can prevent exact animation tracking.

`fbik::PoseResponse` controls stiffness (default 400/s^2) and damping ratio (default 1). Damping is `2 * dampingRatio * sqrt(stiffness)`, giving 40/s by default. Apply a per-character response through the physics integration:

```cpp
physics.setCharacterResponse(characterPath, fbik::PoseResponse{25, 1});
```

Zero stiffness disables animation spring and damping forces without changing mode, gravity, or skeletal constraints. Scene authors can set `fbik:poseStiffness` and `fbik:poseDampingRatio` on a SkelRoot; the viewer reads them on load.

## Automatic colliders and connections

Initialization fits capsules to skinned vertices in the initial evaluated pose. Only individual skin weights strictly above `minSkinWeight` (default 0.3) select vertices; full weights still determine vertex positions. Capsules follow the bone direction, with their dimensions fitted to the selected points.

Hands/wrists and heads absorb descendant skin into one body. Other terminal leaves are omitted. Without qualifying skin, a capsule spans the bone to its average child position; degenerate segments are skipped. The source skeleton remains intact.

Each body connects to its nearest ancestor with a body, anchored at the child's bone position. Root bodies have no skeletal attachment to the world. Connected pairs and capsules overlapping in the rest pose are excluded from self-collision. These filters remain fixed; other body pairs, characters, and scene objects can collide.

## Joint orientation and limits

[`JointSetup.cpp`](src/fbik/JointSetup.cpp) derives joint frames from the **rest pose**, independently of the initial animation and collider rotations. It infers character up from head-to-feet separation along positive global Y or Z, and forward from foot-to-toe directions. Missing landmarks fall back to left/right pairs and bounds. This assumes an upright humanoid; classification uses case-insensitive bone-name heuristics, so unusual rigs may need adjusted presets.

Knees and elbows become hinges. Their X axis follows the rest-pose bend-plane normal; near-straight limbs use character-right for knees and character-up for elbows, projected perpendicular to the limb. Parent and child frames preserve an existing bend while defining a straight limb as zero. Ball-joint X follows the limb (the incoming segment for the head) and defines twist, with rest pose as zero. All frames are stored in body-local coordinates; all joint translations are locked.

| Connection | Type | X rotation (degrees) | Swing half-angle |
| --- | --- | --- | --- |
| Knee / shin / calf / lower leg | Hinge | -60 to 0 | Locked |
| Left elbow / forearm / lower arm | Hinge | -120 to 0 | Locked |
| Right elbow / forearm / lower arm | Hinge | 0 to 120 | Locked |
| Shoulder: arm with non-arm parent | Ball (D6) | -60 to 60 | 100 degrees |
| Hip: leg with non-leg parent | Ball (D6) | -30 to 30 | 60 degrees |
| Head | Ball (D6) | -20 to 20 | 30 degrees |
| Other connections | Fixed | Locked | Locked |

Joint limits are a per-character bake setting. Author this on the character's **SkelRoot** (the `Soma` prim in the bundled scenes):

```usda
custom bool fbik:jointLimitsEnabled = false
```

The default is `true`. `Module::init()` reads the setting once and builds unrestricted angular ranges when it is false. Edit the scene and **Reload** to rebuild the joints; Reset and mode changes retain the baked configuration. See [`joint_limits.usda`](resources/scenes/joint_limits.usda) for two characters with opposite settings. There is no runtime setter or checkbox.

The physics wrapper applies `fbik:swingLimit` as a native circular PhysX cone; USD D6 per-axis swing bounds alone form a pyramid. Passive angular damping is separate from animation tracking: `init()`'s `jointDamping` defaults to 5/s and can be set to zero.

The current integration supports classic linear skinning, not blend shapes or dual-quaternion skinning. See [animation assets](resources/animations/README.md) and [source provenance](third_party/PROVENANCE.md) for asset origins and licenses.

## Verification

Run the standalone tests in both build configurations:

```bat
ctest --test-dir build -C Debug --output-on-failure
ctest --test-dir build -C Release --output-on-failure
```

To include the hidden-window RTX viewer test, configure with `build.bat -DVIEWER_TEST_RTX=ON` first. It requires a working GPU session. Movie recorder tests require FFmpeg on PATH.

The suites cover character generation, per-character modes and response, baked joint limits, Follow constraints, hanging-box dynamics, shooting and impact ragdolls, picking, reset, and rendered scene playback.
