# FBIK with ovphysx

## Purpose

Build a full-body pose correction system for animated characters using ovphysx for most of the physics simulation. The character should follow its animation while responding to environment collisions, self-collisions, and joint limits.

Scene objects and character bones will participate in the same PhysX simulation. PhysX will handle their collision detection and physical interaction. The first implementation will use PhysX joints for the character's constraints and animation tracking. A custom IK solver will be considered only if this approach cannot provide sufficient stability or the desired behavior.

Status: the standalone viewer, automatic capsule bodies and joints, USD animation playback, skinning, and native PhysX Follow drives are implemented. Characters have independent modes, stiffness and damping response, and baked angular-limit settings. The viewer includes walking, three-character, hanging-box and joint-limit comparison scenes, cursor-targeted shooting, and impact-triggered ragdolls. See [README.md](README.md) for current behavior and API details. A custom IK solver remains future work.

## Standalone viewer foundation

The initial viewer was derived from the existing FBIK repository, retaining
OpenGL/GLFW presentation, ImGui styling and fonts, ovrtx rendering, ovstage USD
loading, and standalone Debug/Release build scripts. Native USD file selection
and persistent recent files are implemented. Animation, skinning, physics,
recording, and interaction extend that foundation through the milestones below.

## Agreed direction

- Use ovphysx as the integration layer for PhysX simulation.
- Simulate the environment and its dynamic objects with PhysX.
- Represent character bones as PhysX bodies with collision shapes and mass properties.
- Use PhysX joints first to connect the bones, constrain their motion, and support tracking of the animation pose.
- Let character bodies interact with scene objects through the shared simulation.
- Support character self-collision, with collision filtering for connected or intentionally overlapping bodies.
- Evaluate the native joint approach before deciding whether a custom IK solver is necessary.
- Retain PhysX scene simulation and collision handling if custom IK is introduced.

## Reference project

The existing project at `D:\git\fbik` is the reference for character setup, animation integration, and expected behavior.

Relevant components include:

- Humanoid recognition and mapping between animation joints and physics bodies.
- The reference character physics asset, including body shapes, joint frames, limits, mass, and inertia.
- USD skeleton and animation loading, corrected-pose writeback, CPU skinning, and the RTX viewer.
- Animation tracking, contact response, ragdoll behavior, and diagnostics.
- Test scenes and recorded investigations of unstable contact behavior.

The reference includes a quasi-static rotation-based animation solver with decaying pose corrections and a separate custom rigid-body simulation. Its coupled animation drives are still proposed. This project uses the reference behavior to guide integration while assigning dynamics and compliant animation tracking to ovphysx.

## Intended architecture

### Scene simulation

ovphysx will own the shared simulation containing static environment geometry, dynamic scene objects, and character bodies. Collision filtering and physical properties must be configured so contacts produce the intended interaction between them.

The concrete ovphysx interfaces for creating bodies, shapes, joints, and drives must be checked during implementation planning. This document does not assume that every underlying PhysX feature is exposed through ovphysx.

### Character representation

Each simulated bone will have a rigid body and collision geometry. A mapping will relate its physics transform to the corresponding animation joint, including any offset between the joint and body frames. Bones used only for rendering will retain their relationship to the corrected skeleton.

Connected bodies will use joints with appropriate attachment frames and angular limits. Mass and inertia should allow character bodies and scene objects to respond to each other. Policies for the root and feet must be explicit because fixed targets can conflict with collision constraints.

### Animation tracking and IK

The original animation supplies the desired pose. The first approach will use PhysX joints and the available drive mechanisms to pull the character toward that pose while contacts and limits constrain the result.

Here, IK means correcting an animated pose through the jointed physical character. A separate end-effector IK API is not an initial requirement.

Original animation targets and simulated output must remain separate. Corrected output must not become the next animation target unintentionally.

### Frame flow

1. Sample the original animation and character placement.
2. Convert animation transforms into physics body or joint targets.
3. Advance the shared PhysX simulation, resolving character constraints and scene contacts.
4. Read the resulting character body transforms.
5. Reconstruct the corrected skeleton pose and skin the character for rendering.

Simulation must have a clearly defined timestep and a single owner of time advancement. Target updates, substeps, paused animation, and paused simulation must have explicit behavior.

### Custom IK fallback

If the native joint approach remains unstable or cannot meet the required behavior, introduce a custom solver for the character constraints or pose correction that need it.

Before implementing that fallback, define when it runs relative to PhysX simulation, how it consumes contact information, and how its corrections affect body poses and velocities. Its output must cooperate with PhysX contact resolution and preserve meaningful interaction with dynamic objects.

The decision should follow reproducible failures of the native approach and measured attempts to address them through setup, timestep, drives, and solver settings.

## Behavior to establish

- In free space, the character tracks its animated pose with acceptable error.
- Static obstacles cause the body to yield while respecting the configured joint limits.
- Dynamic objects can displace movable character bodies, and the character can move those objects.
- Self-collisions prevent unwanted overlap without forcing adjacent bodies apart at their joints.
- After contact ends, the character returns toward the animation without sustained oscillation or abrupt snapping.
- Holding the animation pose still allows physics interaction and recovery while simulation continues.
- Pausing simulation freezes the simulated state.
- Different rendering rates produce comparable behavior at the same physics timestep.
- Conflicting targets or constraints produce visible diagnostics rather than being treated as a successful solve.

## Implementation milestones

### 1. Verify ovphysx integration — implemented

The standalone project uses pinned ovphysx 0.6.4, ovstage 0.2.1, and ovrtx 0.5.0
SDKs. Physics and rendering share the stage after PhysX schema registration.
Dedicated control ordinals keep simulation output separate from new input.
Physics starts on scene load; P pauses it, and Reset restores the initial state.
Shift-drag uses a temporary driven joint. Initial query setup preserves body
poses and velocities. Space launches a cursor-targeted projectile; Reset and
scene replacement remove projectiles and drag joints.

`tests/data/gravity.usda` retains the original falling-box regression fixture.
The hanging-box demo compares suspended bodies with different masses and tests
contacts, joint anchors, dragging, and physically predicted impulse response.

### 2. Build the physical character — implemented

`fbik::Module` discovers characters, fits capsules to weighted skin vertices,
collapses hand/head descendants, and derives joint frames from the rest pose.
SOMA has 23 bodies and 22 connections: 13 fixed, five ball joints, and four
hinges. Connected bodies and overlapping rest-pose capsules are excluded from
self-collision; other pairs and separate characters can collide. Character
bodies use 255 position and four velocity solver iterations.

Per-character modes are Kinematic, Follow, Ragdoll, and QuasiStatic. Transitions
can reset or preserve velocity; projectile impacts ragdoll only the struck
character while retaining momentum. Physics-to-skeleton reconstruction preserves
local reference poses for bones without bodies. Each SkelRoot can author
`fbik:jointLimitsEnabled`, read once at initialization; disabling it frees angular
ranges while keeping anchors, hinge axes, fixed joints, and passive damping.

### 2a. Animate and skin characters — implemented

The viewer owns animation sampling, skeletal forward kinematics, skinning, and
the shared physics clock. `updateTargets(poses)` maps animation to body targets;
`readPoses(referencePoses, ordinal)` reconstructs the simulated skeleton.
Kinematic mode follows animation exactly. Follow mode provides two-way contact
response. Paused animation holds its target while physics can continue.

The walking demo uses the bundled Quaternius motion retargeted onto SOMA and
includes a box pile. The three-character scene compares stiffness values
25, 400, and 1600. The hanging-box scene uses a separate 16-second walk.
The joint-limit comparison scene shows otherwise identical limited and
unrestricted ragdolls. All scenes share the same standalone viewer and SDKs.

### 3. Track animation with native joints — implemented

Follow uses world-space D6 acceleration drives with linear springs and quaternion
SLERP orientation tracking. Contacts and skeletal limits remain active, character
gravity is disabled, and every bone can yield. `PoseResponse` supplies independent
stiffness and damping ratio per character; defaults are 400/s² and 1, with damping
computed as `2 * dampingRatio * sqrt(stiffness)`. USD-authored settings and viewer
overrides persist across Reset. Zero stiffness disables restoring and damping
drives without changing mode or skeletal constraints.

Each 60 Hz tick uses four internal steps when Follow drives are active. Kinematic
target interpolation preserves contact velocity in mixed-mode scenes, and contact
starts from all substeps remain available for impact handling. Other modes retain
a single step when no Follow drives are active. Tests cover tracking, sustained
contact, constraint accuracy, stiffness response, momentum preservation, picking,
reset, and RTX playback. There is no hard foot pinning or balance controller.

### 4. Evaluate coupled interaction

Test static obstacles, self-contact, sustained loads, and impacts from dynamic objects. Compare stiffness, damping, timestep, and solver settings using repeatable scenes. Include cases with conflicting root or foot targets once their policy is chosen.

### 5. Decide whether custom IK is needed

Document the remaining failures and the limits of the native approach. Continue with PhysX joints if they meet the requirements. Otherwise, define and test a narrowly scoped custom solver integration while retaining PhysX simulation for the scene.

## Validation and diagnostics

Use small controlled tests alongside the animated humanoid scene. Measure animation tracking error, joint attachment error, joint-limit violations, penetration, pose changes between frames, and unexpected velocity spikes. Record the timestep and solver settings with each comparison.

Initial test cases should include a free-space animated chain, a limb against a static obstacle, character self-contact, a dynamic object pressing against a held pose, an impact followed by recovery, and a walking character encountering obstacles.

Set numerical acceptance thresholds after establishing scene scale and a baseline. Visual inspection alone is insufficient to establish stability, and low penetration alone is insufficient if the pose visibly oscillates.

## Open decisions

- Which measured failures would justify adding a custom IK solver?
- How should root placement and foot targets constrain the physical character?
- Should a future limit policy expand angular ranges from source animation?
- If custom IK becomes necessary, how should it cooperate with native contacts,
  body velocities, and the existing simulation clock?

The priority remains validating the PhysX-joint approach. Whole-character
locomotion planning, automatic foot placement, and get-up behavior are outside
the initial scope.
