// The list of tests, in the order they run. KE_TEST=<substring> runs only the matching ones.
#include "devices/StereoMatcher.h"
#include "TestRunner.h"
#include "Tests.h"

#include <set>
#include <string>

#include "scene/PhysicsSettings.h"

int main() {
    run("math: vectors, matrices, quaternions, N x N solvers", testMath);
    run("math: mesh primitives are closed and have their volumes", testPrimitives);
    run("math: a model's own texture coordinates come with its faces", testMeshUv);
    run("math: a model's materials - its library's colours and pictures, a material a face", testMeshMaterials);
    run("math: BVH queries against brute force", testBVH);
    run("math: toEuler undoes fromEuler - yaw, pitch, roll; straight up the roll 0", testEulerBack);
    run("json: numbers - the shortest text, the borders where the text turns to an exponent, locale-proof", testJsonNumbers);
    run("json: text - escapes, UTF-8 repair as QString::fromUtf8 does it, surrogate pairs", testJsonText);
    run("json: the writer - keys in byte order, whole numbers, null for what is not a number", testJsonWriter);
    run("json: the reader - the whole-number rule, sorted members, the last duplicate, depth 200", testJsonReader);
    run("json: errors name what and the byte", testJsonErrors);
    run("args: the schema of every operation's line of help equals the recorded one", testArgsSchemaOfEveryOperation);
    run("args: the refusals equal the frozen fixture", testArgsRefusalsFrozenFixture);
    run("args: the grammar, one case per rule", testArgsGrammarCases);
    run("args: numbers in a refusal are %g whatever the locale", testArgsNumbersWithoutTheLocale);
    run("document: the history keeps 100 steps, forgets and counts the oldest, and has its edges", testHistoryLimitAndEdges);
    run("document: a failed change restores the graph to the bit, a good one is a step", testDocumentTransact);
    run("document: an id is never given twice - not after a new scene, a load or an undo", testDocumentIds);
    run("document: a shape made on a face stands by its normal; scene_add turns it", testFaceFrame);
    run("document: the next shape guessed - the mirrors of a table's leg, the step of a row; scene_suggest", testSuggestNext);
    run("document: a load and a new scene are one step each", testDocumentLoadAndNewScene);
    run("document: the floor is the text the window gave", testFloorSceneIsTheWindowsFloor);
    run("document: the answer of an undo against the recorded ones", testHistoryAnswers);
    run("document: Play remembers the scene, Stop brings it back and cuts the steps, a kept edit stays", testDocumentPlayBookkeeping);
    run("live edit: what a built world takes and what it needs a new world for", testLiveEditClassifier);
    run("scene api: the window's recorded answers, line by line, through a Scene with no window", testSceneApiTranscript);
    run("scene api: the C facade (kinetica.h) answers as the host does, byte for byte; a mistake is an answer", testSceneApiCFacade);
    run("scene api: ops_list is the window's entries for its own operations and no others", testSceneApiOperationsList);
    run("scene api: hyper-operations - a batch building a robot by references, an assembly in one call", testSceneApiHyperOperations);
    run("scene api: a built world takes a light on the way and is stopped by a body; Stop gives the scene back", testSceneApiBuiltWorld);
    run("scene api: the words of this host's refusals", testSceneApiRefusals);
    run("scene api: files - a save, an open in another host, the errors in words", testSceneApiFiles);
    run("scene api: sim_preview - Play's first second on a copy, the scene untouched", testSceneApiPreview);
    run("scene api: a car of joints drives on its throttle and steer in the core alone, by its own IMU", testSceneApiCarDrive);
    run("scene api: a drone flies on its four sticks in the core alone and holds its place let go, by its IMU and GNSS", testSceneApiDroneFly);
    run("scene api: a model file gone from the disk - a box of its size stands in, bounds are numbers, assembly_check names the file", testSceneApiMeshMissing);
    run("scene api: a wheel's radius out of 0.002..5 m is refused in words (Box3D aborted on it); at both ends the wheel is made and the world steps", testSceneApiWheelRadiusBounds);
    run("scene api: the world keeps what an engine holds - a body too far, a shape too big, a drive too stiff, a gravity of 1e20 are left out with a note, the rest plays", testSceneApiWorldLimits);
    run("scene api: scene_pack copies a model from outside the scene's folder with its materials into models/ beside it, one undo step; its cache gone, the scene opens whole", testSceneApiScenePack);
    run("scene api: the same script on two fresh scenes says the same", testSceneApiTwoScenesAgree);
    run("wire: the raw lines of the recording, answered as the window answered them", testWireTranscript);
    run("wire: order, blank lines, a flush per answer, a line of a megabyte", testWireFraming);
    run("probe: channels, counters, timers, debug drawing", testProbe);
    run("core: units as data (UCUM) and fields as data - their schema, their check, a key's suffix against its unit", testUnitsAndFields);
    run("runtime: bounded pipeline admission", testRuntimePolicyBounds);
    run("runtime: configuration is transactional", testRuntimePolicyTransactional);
    run("runtime: monotonic idle lease and explicit stop", testRuntimePolicyLease);
    run("electro: a battery at a constant current lasts Q / I and starts at OCV - R0 I", testBatteryConstantDischarge);
    run("electro: a battery's polarisation follows the RC exponential exactly", testBatteryPolarisation);
    run("electro: a battery's energy books balance, charging and discharging", testBatteryEnergyBooks);
    run("electro: a pack of cells scales in series and in parallel", testBatteryPack);
    run("devices: a quadrature encoder counts floor(theta 4N / 2 pi), its edges timed to the nanosecond", testEncoderQuadrature);
    run("devices: an IMU's rate, full scale, counts and filter from its datasheet", testImuSpec);
    run("devices: heading control wraps, holds and resets with independent state", testHeadingControl);
    run("devices: Sprint pitch estimation and LQR control", testSprintControl);
    run("devices: Sprint stereo pilot buffer contract and clipping", testSprintPilot);
    run("devices: an IMU's noise and offsets against the statistics they are drawn from", testImuNoise);
    run("devices: the signal chain to the bit - an IMU and a force-torque sensor with their errors, as the one-class chain gave", testSignalChainBits);
    run("devices: the chain's latency and drift against their laws", testSignalChainStages);
    run("devices: a lidar's noise grows with the range - millimetres plus a share of it", testLidarNoiseOfRange);
    run("devices: an IMU's cross-axis sensitivity - each axis a drawn share of the others", testImuCrossAxis);
    run("devices: a 9-axis IMU's magnetometer - its own clock, range and word; a 6-axis one has none", testImuMagnetometer);
    run("devices: a barometer - the standard atmosphere's pressure of its height, its datasheet's noise and offset", testBarometer);
    run("devices: a GNSS receiver - its time to first fix, its accuracy's CEP, its error's correlation time, the patch's degrees", testGnss);
    run("devices: ground scan with mounted IMU and interpolation", testGroundScan);
    run("devices: an IMU's orientation from its own samples - a still start, a 20 degree tilt", testImuAttitude);
    run("devices: a sonar's jitter against the normal it is drawn from", testSonarNoise);
    run("stereo: the distance of a point is f B / d, the colour scale runs from blue to red", testStereoDepthAndColours);
    for (const std::string& matcher : ke::stereoMatchers()) { // the contract, on every matcher built in that needs no model file
        if (ke::stereoMatcherNeedsModel(matcher)) continue;
        stereoTestsOn(matcher);
        run(("stereo (" + matcher + "): a textured pair with a known disparity - found, within a pixel, the box told from the wall").c_str(), testStereoMatchesKnownPair);
    }
    run("inference: a network's recipe is read from JSON, what it leaves out is the identity, a wrong one is refused", testModelRecipe);
    run("inference: a model file opens by its extension, named tensors in and out, wrong inputs refused", testInferenceReference);
    run("devices: a lidar's rays where its pattern puts them, a ray's range, millimetres and noise", testLidarPattern);
    run("devices: a sensor's datasheet from its model's table row, kept in the scene file, set by the API", testSensorDatasheet);
    // The laws an engine does not hold yet, by its word: run and said, not counted (docs/physics-manifest.md, «Результаты»).
    const std::set<std::pair<std::string, std::string>> gaps = {
#ifndef KE_KP_JOINT_REACTION
        {"kinetica-physics", "a hanging bob's joint pulls it up with m g"},
#endif
        {"kinetica-physics", "a welded cantilever sags less with stiffer joints and more substeps"}, // its weld is exact: no sag at all
#ifndef KE_KP_TETHER_LIMIT
        {"kinetica-physics", "the mouse's hand holds a body at its spring's sag g / w^2 and pulls no more than it may"},
#endif
#ifdef KE_KP_STEP_METHOD
#ifndef KE_KP_POINT_FORCES
        {"kinetica-physics", "a box at rest is carried by contacts summing to m g"},
#endif
#else
        {"kinetica-physics", "rest - a pyramid of 406 cubes stands"},                            // its fast step: springs past 512 points
#endif
        {"mujoco", "an impulse is momentum at once and wakes a body, a force acts over one step and adds up"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "a pendulum's period is the compound pendulum's"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "a hinge's limit and motor act the way our coordinate counts"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "a hanging bob's joint pulls it up with m g"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "a body coasting on a hinge keeps its spin"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "a welded cantilever sags less with stiffer joints and more substeps"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "rest - a tower of ten cubes stands"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "rest - a pyramid of 406 cubes stands"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "the bodies of one group never touch each other"}, // stage 1: bodies, forces, rays and contacts only
        {"mujoco", "the mouse's hand holds a body at its spring's sag g / w^2 and pulls no more than it may"}, // stage 1: bodies, forces, rays and contacts only
        {"physx", "a hinge's limit and motor act the way our coordinate counts"}, // its drive settles 0.1% off the asked speed
        {"physx", "rest - a tower of ten cubes stands"}, // stabilised, it stands within 0.01 mm but keeps a 5 mm/s jitter
        {"physx", "rest - a pyramid of 406 cubes stands"}, // as the tower: a 3 mm/s jitter
    };
    for (const std::string& engine : ke::physicsEngines()) { // the contract, on every engine built in
        physicsTestsOn(engine);
        const std::string on = "physics (" + engine + "): ";
        const auto run = [&](const std::string& name, const std::function<void()>& law) { ::run(name.c_str(), law, gaps.count({engine, name.substr(on.size())}) > 0); };
        run((on + "the world is the named engine's; a scene naming none runs on the first").c_str(), testPhysicsEngineNamed);
        run((on + "a falling ball's speed is g t, its height on the parabola within the integrator's error").c_str(), testPhysicsFreeFall);
        run((on + "a body's pose - what a picture reads - is its state's place, turn and sleep").c_str(), testPhysicsPose);
        run((on + "a torque spins a box at tau t / I - computed from its volume, and given").c_str(), testPhysicsTorque);
        run((on + "an impulse is momentum at once and wakes a body, a force acts over one step and adds up").c_str(), testPhysicsImpulseAndForce);
        run((on + "a pendulum's period is the compound pendulum's").c_str(), testPhysicsPendulum);
        run((on + "a hinge's limit and motor act the way our coordinate counts").c_str(), testPhysicsHingeConventions);
        run((on + "a ray meets the nearest body, or the one past an ignored body").c_str(), testPhysicsRays);
        run((on + "a box at rest is carried by contacts summing to m g").c_str(), testPhysicsWeightOnContacts);
#ifdef KE_KP_POINT_FORCES
        if (engine == "kinetica-physics")
            run((on + "end forces distinguish unloaded points, sleeping supports and unsampled poses").c_str(), testPhysicsEndForces);
#endif
        run((on + "a hanging bob's joint pulls it up with m g").c_str(), testPhysicsJointReaction);
        run((on + "a body coasting on a hinge keeps its spin").c_str(), testPhysicsHingeCoasts);
        run((on + "a welded cantilever sags less with stiffer joints and more substeps").c_str(), testPhysicsCantileverSag);
        run((on + "rest - a tower of ten cubes stands").c_str(), testPhysicsTower);
        run((on + "rest - a pyramid of 406 cubes stands").c_str(), testPhysicsPyramid);
        run((on + "the bodies of one group never touch each other").c_str(), testPhysicsGroups);
        run((on + "the mouse's hand holds a body at its spring's sag g / w^2 and pulls no more than it may").c_str(), testPhysicsHand);
        run((on + "two worlds built alike stay equal to the bit").c_str(), testPhysicsRepeatable);
        run((on + "the same world on 1, 2, 4 and the machine's threads - 300 tumbling boxes equal to the bit").c_str(), testPhysicsThreadsDeterministic);
    }
    run("world: a box of the scene falls and rests on the floor", testSimBoxRestsOnFloor);
    run("metamorphic: the scene moved along the floor, the run moved with it", testMetamorphicMoved);
    run("metamorphic: the scene turned about y, the run turned with it", testMetamorphicTurned);
    run("metamorphic: the scene turned half round, the run turned with it", testMetamorphicHalfTurned);
    run("metamorphic: the scene mirrored, the run mirrored", testMetamorphicMirrored);
    run("metamorphic: the objects made in the other order, the same run to the bit", testMetamorphicOrder);
    run("world: a force acts on rigid bodies by the formulas, once or all the time, and takes live edits", testSimForces);
    run("world: a rocket burns its propellant by its isp - its mass and its velocity against Tsiolkovsky, in each engine", testRocketBurn);
    run("world: a body's own force acts on it alone at its own point - momentum, and spin off the centre", testSimForceOnBody);
    run("world: the frame is the live scene flattened - a body, a child without one, a goal moved while it runs", testSimFrameFollowsTheLiveScene);
    run("world: a body fallen out of the world leaves the engine; the frame's contacts only when they are read", testSimLostBodiesLeaveTheWorld);
    run("sim: a shock absorber carries its body's weight where it was made - a 4 Hz spring set short by its sag", testSimShockCarriesItsWeight);
    run("sim: shocks made one by one under a chassis share its weight - it stands where it was made", testSimShocksShareTheChassis);
    run("sim: a car of one hub and wheel mirrored twice - a quarter on each shock, stands where made, runs straight", testSimMirroredCarStandsAndRunsStraight);
    run("sim: the eight joint kinds under weight - a hinge, a cylinder's, a weld and a shock keep the cube, a ball and a universal swing it from the point, a slider and a planar let it slide", testSimEightJointKindsUnderWeight);
    run("sim: a rope holds its weight at most its length, a spring sags m g / k and bobs at 2 pi sqrt(m / k)", testSimRopeAndSpring);
    run("world: bodies alone are one step of the engine a frame, a servo's world a step a substep", testSimBodiesAloneAreOneEngineStep);
    run("world: a servo reaches its target and droops by m g d / k under gravity", testSimServoHoldsAndDroops);
    run("sim: MIT's motor command - an effort of gravity's torque takes the droop away, twice the stiffness halves it, k = c = 0 is a pure torque", testSimServoEffortAndGains);
    run("sim: a current sensor reads the winding's current that made the DC motor's torque (K I), within one ADC count; on a servo it says there is no winding", testSimCurrentSensor);
    run("sim: a kinematic body goes as its velocity says and pushes what it meets", testSimKinematicBodyLeads);
    run("sim: a body's given mass, centre of mass and inertia reach the engine", testSimGivenMass);
    run("sim: a body's own share of gravity and its own damping", testSimBodyOwnGravityAndDamping);
    run("sim: who touches whom by tags, and a trigger that names what is inside it", testSimIgnoresAndTriggers);
    run("world: a DC motor spins up to U / K with the time constant I R / K^2", testSimDcMotorSpinsUp);
    run("world: a DC motor through a gearbox N is one of constant K N - it settles at U / (K N); its file keeps ratio", testSimDcMotorGearbox);
    run("world: a servo of parts - DC motor, encoder and the driver board's PID - holds its target by the encoder's counts, within two", testSimServoOfParts);
    run("world: a servo of parts' dither between two encoder counts - a one-count deadband and a filtered derivative calm its duty five times", testSimServoDither);
    run("world: a battery drives a motor through its driver - charge d J w / K, speed d E / K, a spent pack opens", testSimBatteryDrivesMotor);
    run("world: assembly_actuator joins two drawn shapes with a tuned servo - holds level within a degree, turns to its target", testSimActuatorHolds);
    run("world: the channels - energy, height, speed, contacts, a joint's coordinate, target and effort", testSimChannels);
    run("world: the mouse's hand holds a body at its target, its weight carried, and lets it fall", testSimGrab);
    run("world: the probe's debug layers - contacts and centres of mass drawn when on, nothing when off", testSimDebugLayers);
    run("world: a stiff servo on a light link brings the hand to its IK goal (the damper implicit)", testSimStiffServoOnLightLink);
    run("world: a goal walks its path while the scene runs, the arm following it by IK", testSimGoalWalksItsPath);
    run("world: the UR5e of examples/ holds its gripper on its IK goal, its links still", testSimUr5eHolds);
    run("world: the mouse tugs the UR5e by a finger - the arm follows; let go, it comes back along its servos' profile, no bounce", testSimTugUr5e);
    run("world: a mesh's own collider takes its extremes along 120 directions, not its every point", testSimMeshColliderThinned);
    run("world: assembly_goal_pose puts the UR5e's goal at a pose at once - the arm gets there and settles", testSimGoalPoseSettles);
    run("world: the sensors read the physics through their probes and datasheets - 1 g at rest, none falling, a weight, a wall, a turn past pi", testSimSensors);
    run("sim: an optical flow sensor reads the floor sliding by - v / h, its own turn, nothing under its 8 cm", testOpticalFlow);
    run("world: a lidar reads a wall at 45 degrees a sonar does not hear, a ring all round, a scan at its rate, not a car its body ignores", testSimLidar);
    run("world: a mesh collider keeps its hollows - a ball rests in a channel standing or moving (convex parts), on the top of its hull", testSimMeshCollider);
    run("physics: a solid mesh cut into convex parts - an L's hulls hold its volume, its inner corner free; a box is one part", testConvexParts);
    run("sim: the active sequence - a kinematic pusher on its track pushes a box ahead of it", testSimSequence);
    run("sim: a turned body's plots - yaw, pitch, roll give its pose back; ω by axes", testSimTurnChannels);
    run("sim: a sequence's speed - at 2 its keys come twice as soon; into the file and back, 1 not written", testSimSequenceSpeed);
    run("sim: a take - a run recorded, thinned to keys within 0.5 mm, replayed as the active sequence", testSimRecording);
    run("sim: a take records a robot's link its joint moves, and replays it kinematic", testSimRecordingArm);
    run("sim: a keyed camera is in the frame where its keys have it, and its track comes along in the take", testSimKeyedCamera);
    run("sim: the UR5e's panel - move takes the goal and the hand after it, grip closes the fingers", testSimController);
    run("graph signals: port types, units and roles", testGraphSignals);
    run("graph signals: execution order and combinational cycles", testGraphOrder);
    run("graph signals: orders and cycle witnesses on all 66066 graphs up to four vertices", testGraphOrderExhaustive);
    run("scene graph: a robot's file comes back to the bit", testSceneGraphRoundTrip);
    run("scene format: the sample of every line and key still loads, nothing lost", testSceneFormatOnlyGrows);
    run("scene format: a shape's opacity is kept when it is see-through", testSceneOpacity);
    run("scene format: a stereo camera's depth output is on unless the file turns it off", testStereoDepthOutput);
    run("scene format: a lidar's dots and rays are drawn unless the file turns them off", testLidarDrawings);
    run("scene graph: the physics line - left out at the defaults, kept when set, refused out of range", testScenePhysicsLine);
    run("ablation: a role of other physics is refused with its line and word", testSceneRefusesOtherPhysics);
    run("scene graph: the file does not depend on the locale (decimal comma)", testSceneGraphLocale);
    run("scene graph: an assembly cut out and put in twice keeps its links", testSceneAssemblies);
    run("scene graph: a force the core cannot act on does not load", testSceneForceFile);
    run("scene graph: groups, instances and arrays round trip; a child of a turned group", testHierarchyInstancesRoundTrip);
    run("array: line, grid and circle copies where the pattern puts them, seeded jitter", testExpandArrayPatterns);
    run("actions: a group keeps its members' world poses, ungroup gives them back", testActionsGroupKeepsPoses);
    run("actions: an object hung under another keeps its world pose; no cycles, a sensor onto a body or a joint", testActionsSetParentKeepsPoses);
    run("actions: a model whose file is missing has a box of its size; grouped, nothing turns NaN", testActionsMissingModelStandsIn);
    run("actions: instruments are not geometry - a sensor or a force leaves a joint where it was; no joint of a shape with itself; a bare collider call keeps fitting", testActionsInstrumentsAreNotGeometry);
    run("actions: the joints hold - a body moved, turned or grown carries its links, the joint stays on its face; a link moved alone takes its joint", testActionsJointsHold);
    run("actions: delete takes the subtree, its joints and sensors; a copy carries its sensors", testActionsDeleteAndDuplicate);
    run("actions: scene_list under a parent - right under it, or deep anywhere under it", testListUnderParent);
    run("actions: a copy of a robot has its joints, the encoders on them, its hold on the world", testActionsDuplicateJoints);
    run("actions: the gizmo's move, turn and scale; an array of a shape", testActionsTransforms);
    run("actions: the core's operations by name - questions, edits, answers, a batch", testSceneOpsRegistry);
    run("actions: scene_array - a row of copies by its count and step", testSceneArrayOp);
    run("actions: a plugin's component on an object of any kind - a shape, a joint, a light", testComponentsOnAnyObject);
    run("actions: tags on objects of any kind - put, found by, kept in the file", testSceneTags);
    run("scene actions: a force is an object like a light, added, edited, copied and removed", testSceneForces);
    run("actions: a block's fields are read in the core - scene_get, world_get, world_set by line and key", testSceneFieldsReadInTheCore);
    run("scene: a target camera looks at its object wherever either goes; set free it keeps looking there", testTargetCamera);
    run("scene: the Sequencer - a sequence's poses between keys, held, looped; keys, the file, the playhead, a lost track", testSequence);
    run("scene: a key's interpolation - linear, smooth (Hermite, soft ends), step - and sequence_key_set", testSequenceInterp);
    run("scene: a field keyed besides the pose - a colour between keys, given values, refused words, the text, removed", testSequenceFieldKeys);
    run("scene: scene_collider - a collider by its kind's own numbers, from what it is built as now", testSceneColliderNumbers);
    run("scene: a plugin's component - typed values, the scene file to the bit, listed, removed", testPluginComponents);
    run("assembly: six-freedom joints in the scene file come back to the bit", testSceneJointsRoundTrip);
    run("assembly: a shape snapped to each face of a turned box touches it exactly", testSnapToFace);
    run("assembly: the core edits put, get, set, remove and their inverses", testSceneEditsCore);
    run("assembly: posing a joint turns the chain that hangs on it, within its limits", testPoseJoint);
    run("assembly: the world through the edits core, a joint's label follows its kind", testWorldAndKindEdits);
    run("assembly: a stereo camera with its housing looks where it is told, its eyes before its front, welded to what moves", testStereoCameraHousing);
    run("render: the reference render's picture is not a thing of the threads, a shadow is darker than the open", testRayTracerShadowsAndThreads);
    run("render: a polished sphere takes the studio's highlights, a matte one does not", testRayTracerPolish);
    run("render: the surface patterns are the shader's - a checker alternates, a granite is stable", testSurfacePatterns);
    run("scene: a sensor has bounds the size of its glyph, so that framing it comes up to it", testSensorBounds);
    run("assembly: a stereo camera without a housing is a sensor with a pose, in the world or on a body", testStereoCameraBare);
    run("assembly: the scene in words - the tree of joints, axes in the carrier's frame, drivers, sensors", testDescribeScene);
    run("assembly: inverse kinematics - a planar 2R by the law of cosines, a 3R's point and turn, a point out of reach", testInverseKinematics);
    run("assembly: an IK goal moved by the operations drives the servos", testIkGoal);
    run("assembly: can the arm reach - asked without moving it; two fingers driven in one command", testCanReachAndDrives);
    run("assembly: a way re-planned on the walk starts where the goal is, not at the last path's end", testGoalPathStart);
    run("assembly: a goal facing its way turns its front along the path at every point", testGoalPathFaceTravel);
    run("assembly: a turn on the spot walked as length takes its time and is kept in the file", testGoalPathTurnLength);
    run("assembly: a camera's flight - a spline through the points at constant speed, the turns by SQUAD", testSmoothPath);
    run("assembly: assembly_attach by name - a link on a face, its joint at the face's centre", testAssemblyAttachOp);
    run("assembly: a joint fixes only a new mechanism's base - a wheel added to a car stays free; shocks named apart", testAssemblyJointFixesOnlyANewBase);
    run("assembly: connect joins the touching pairs - the part in a mechanism holds; a chain in order on a fixed base", testAssemblyConnectTouchingAndChain);
    run("assembly: the axes a joint takes by the mechanism - a hub slides along the weight, a knuckle turns upright, a shoulder across", testAssemblyJointAxesByTheMechanism);
    run("assembly: a joint's drive by its fields - a servo's target changed keeps its stiffness, a line with a key twice refused", testAssemblyDrive);
    run("world ops: each has its own word when the scene is not built", testWorldOpsNeedAWorld);
    run("world ops: sim_step's frames as the window's Qt conversions read them", testWorldOpsFramesArg);
    run("world ops: robot_command - a servo, a force, bad entries in the order of their keys, keys read as toUInt reads them", testWorldOpsRobotCommand);
    run("world ops: a joint the panel and a command drive in one frame is named once in the note; the command goes", testWorldOpsTwoMasters);
    run("world ops: the plots open - every moving joint's angle is measured, none asked for", testWorldOpsEveryJointOnThePlots);
    run("world ops: sim_impulse - the order of its checks, v = J / m, a static body refused", testWorldOpsImpulse);
    run("world ops: force_fire - the order of its checks, a constant force refused, a field's velocity given", testWorldOpsForceFire);
    run("world ops: sensor_read and controller_input", testWorldOpsSensorsAndControllers);
    run("world ops: sim_measure against the engine's own channels", testWorldOpsMeasure);
    run("world ops: contact events begin, persist while asleep, end, and reset", testWorldContactEvents);
    run("world ops: the live state against the Simulation, the flags of a static, a kinematic and a sleeping body", testWorldOpsLiveState);
    std::printf(g_failures ? "\n%d FAILURE(S)\n" : "\nALL PASSED\n", g_failures);
    return g_failures;
}
