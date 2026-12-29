#pragma once
// The running world of a robot: the scene graph (src/scene) built into the physics engine
// (src/physics) - every visible entity with a role a body of its collider's shapes, every joint the
// engine's joint of its kind - and the robot's own code that the engine does not have: a servo's
// spring and a DC motor's torque on each joint, computed at every substep from the joint's coordinate
// (JointModel.h) and put on its two links as a pair of torques or forces. A velocity motor is the
// engine's own.
//
// Three layers, as in the scene: the source (the entity's shape), the object (its pose and roles), and
// what the engine made of it (a body, a joint). The graph as authored stays as it was; `live()` is the
// same graph with every body's pose now - what the joints' and sensors' glyphs are drawn from.
#include "electro/Battery.h"
#include "math/KalmanAxis.h"
#include "physics/PhysicsWorld.h"
#include "scene/SceneGraph.h"
#include "scene/EntityChannels.h"
#include "sim/Frame.h"
#include "sim/LiveSensors.h"

#include <map>
#include <set>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ke {

// The visible lights of a graph, posed in the world, into out.lights: the running world's frame and an
// editor's view of the graph while it is edited are lit alike.
void describeLights(const SceneGraph& g, Frame& out);

// The collider of an entity as the engine's shapes in the entity's frame (Auto when it has none).
std::vector<ShapeDesc> colliderShapes(const Entity& e, const TriMesh& localMesh);

struct ContactSample {
    int points = 0;
    double impulse = 0, depth = 0;
    Vector3 point{}, normal{};
    bool impulseKnown = true;
    double endNormalForce = 0;
    bool forceKnown = true;
};
using ContactPair = std::pair<uint32_t, uint32_t>;

struct ContactEvent {
    enum class Phase { Begin, Stay, End };
    Phase phase;
    ContactPair pair;
    int64_t timeNs;
    ContactSample sample;
};

class RobotWorld {
public:
    explicit RobotWorld(SceneGraph graph);
    // The bodies and joints in `physics`; what could not be built is said in notes().
    void build(PhysicsWorld& physics);
    // Solver contact points grouped by scene object (0 is the built-in floor).
    std::map<ContactPair, ContactSample> contactPairs(const PhysicsWorld& physics) const;
    void watchContacts(bool enable);
    const std::vector<ContactEvent>& contactEvents() const { return contactEvents_; }
    // One step of dt in `substeps` substeps: before each, the drives' forces on the links.
    // A take - the Sequencer's record of a run: from the world's time `from` (now, if that is past), every dynamic body's
    // pose on its parent a frame - a robot's links that its joints and IK move as well as a thrown box; not the bodies the
    // playing sequence leads; taken, a sequence of it - each body a track, its samples thinned to the keys that give the
    // motion back within 0.5 mm and 0.2 degrees, each at its time of the world (a take of 2..5 s lies at 2..5 s, beside the
    // keys of the sequence that played) - and the recording ends. Bodies that never moved get no track.
    void startRecording(const PhysicsWorld& physics, Real from = 0);
    bool recording() const { return recording_; }
    SequenceObject takeRecording(const std::string& name);
    void step(PhysicsWorld& physics, Real dt, int substeps);
    // How many steps of the engine a frame of `substeps` substeps takes. Our code works between the engine's substeps
    // only where something of ours lives there - a servo or a DC motor (an explicit drive: held over several substeps
    // it runs away), a driver's electrics, a sensor's sampling, a sequence's bodies: then `substeps` steps of one
    // substep each, the contacts searched before every one. A world of bodies alone - boxes, passive joints, the
    // engine's own motors - is one step of `substeps` substeps: the contacts searched once a frame.
    int engineSteps(int substeps) const;
    // `contacts`: the frame lists the contact points - a pass over every body, 12 ms a frame of ten thousand resting
    // cubes. Left out when no one reads them; the contact-points layer, when on, has them all the same.
    void fill(const PhysicsWorld& physics, Frame& out, bool contacts = true) const;
    // The engine's contact points after the last step, listed once a frame however many read them (the frame, the
    // layers, the channels).
    const std::vector<ContactPoint>& contactsNow(const PhysicsWorld& physics) const;
    // A moving body this far below the floor has fallen out of the world and leaves the engine (removeBody): it would
    // fall for ever, awake, stepped with every substep - the cubes pushed off a floor's edge. The scene keeps it where
    // it was last seen; Stop brings it back as authored. Looked for twice a second of the run.
    static constexpr Real kLostDepth = 100;
    // The probe's debug layers that are on (core/Probe.h: contacts, centres of mass, inertia axes,
    // velocities, sleep, joint frames, the bodies' boxes), drawn from the engine's states - what a
    // laboratory of the editor shows. Nothing when no layer is on.
    void drawLayers(const PhysicsWorld& physics, Real substepDt) const;

    const SceneGraph& graph() const { return graph_; }
    const std::vector<Entity>& built() const { return flat_; } // worldEntities(graph()) as the world was built from them
    const SceneGraph& live() const { return live_; }
    // Update only the supplied world channels of unanimated visual geometry, preserving the authored pose.
    bool setVisualPose(uint32_t id, const Vector3* position, const Quaternion* rotation);
    // Live-only writes. Material and mesh changes invalidate the cached render frame.
    bool setVisualChannel(uint32_t id, const EntityChannel& channel, const ChannelValue& value);
    uint32_t objectIdOfBody(int body) const; // the entity a body is (0: none)
    int bodyOf(uint32_t entity) const;       // -1: none
    // The zones - the shapes whose collider is a trigger - and the entities that stood inside each after the last step.
    std::vector<std::pair<uint32_t, std::vector<uint32_t>>> zones() const;
    bool led(uint32_t object) const;      // the world moves it: a key of the playing sequence or a moving body, up its parents
    void describeCameras(Frame& out) const; // Frame::cameras and forces: the ones it moves
    bool stands(int body) const;          // a static body (or none): the engine never moves it
    bool isFree(uint32_t entity) const;   // its body is moved by the engine - by forces or by its own velocity -, not led by a sequence
    // A joint's six coordinates now (JointModel.h: frame a against frame b) from its links' poses in the
    // engine; false when it was not built. The truth of the engine, for plots and checks - a robot reads
    // its joints through encoders.
    bool jointCoordinates(const PhysicsWorld& physics, uint32_t joint, Real x[6]) const;
    // What the drive of its main freedom put out at the last substep: a servo's or a DC motor's force
    // (N m or N, our code), a velocity motor's (the engine's). 0: no drive.
    Real jointEffort(const PhysicsWorld& physics, uint32_t joint) const;
    bool motorCurrent(uint32_t joint, Real& amps) const; // its DC motor's winding current now (false: no DC motor on its main freedom)
    // How fast its main freedom moves now - a hinge's turn (rad/s), a slider's travel (m/s), a against b: the engine's truth, for
    // plots and checks (a robot reads it through an encoder). 0: none.
    Real jointSpeed(const PhysicsWorld& physics, uint32_t joint) const;
    const JointObject* jointSpec(uint32_t joint) const; // the joint as the world runs it (null: none)
    // Last substep's load on a about its anchor in the joint frame (N, N m). False if the load is unavailable.
    bool jointWrench(const PhysicsWorld& physics, uint32_t joint, Vector3& force, Vector3& torque) const;
    // The scene's sensors as the world runs them (LiveSensors.h), sampled after every substep on the world's clock:
    // what a robot reads, and the truth beside it for the privileged loop. Null: none (a stereo camera's is on request).
    const LiveSensor* sensor(uint32_t id) const;
    const std::vector<std::unique_ptr<LiveSensor>>& sensors() const { return sensors_; }
    // The joints edited while the world runs (an IK goal dragged, a servo's target typed): a joint built as
    // before takes its new drive - target, gains, motor - at once. False, and nothing changed, when the
    // joints are no longer the same (one added or removed, its kind, links, frames, limits or motion
    // changed): the world has to be built again.
    bool setJoints(PhysicsWorld& physics, const std::vector<JointObject>& joints);
    // The lights and cameras edited while the world runs: the physics never sees them, the next frame shows them.
    void setLightsAndCameras(const std::vector<Light>& lights, const std::vector<Camera>& cameras) {
        graph_.lights = live_.lights = lights;
        graph_.cameras = live_.cameras = cameras;
    }
    // The scene's forces (SceneGraph::forces) edited while the world runs: the physics keeps nothing of them but which
    // impulses have fired. A force added now whose moment has already passed does not fire by itself (fireForce does);
    // an edit of a fired impulse does not fire it again; an unfired one moved to a moment already passed fires at the
    // next substep.
    void setForces(const std::vector<Force>& forces);
    // The entities' colours edited while the world runs (LiveEdit::colours): the next frame draws them.
    void setColours(const std::vector<Entity>& entities);
    void setCameraSensors(const std::vector<SensorObject>& sensors); // the cameras' and stereo cameras' poses on their parents, live
    // An impulse force now, between steps, as the button does; its timed firing is then cancelled. False and why: no
    // such force, or it is constant (it acts on its own).
    bool fireForce(PhysicsWorld& physics, uint32_t id, std::string& error);
    int64_t clockNs() const { return clockNs_; } // the world's integer clock: what a force's start is compared with
    // The IK goals (Entity::goalOf) as they are now: made, moved or removed while the world runs. A goal is
    // intent, not matter - no body of the engine: the frame draws it as a mark, the goal channels read it.
    void setGoals(const std::vector<Entity>& goals);
    // While the world runs an IK goal leads its effector in a straight line, as a robot controller's linear move
    // (UR's movel): a carried pose walks from where the effector stands toward the goal at kToolSpeed and
    // kToolTurn at most, and every frame the chain's servos are sent the coordinates for it, solved from the links
    // as they stand. A jump of the targets to the goal's solution would swing the heavy links the shortest way of
    // the joints - a wide arc through whatever stands near.
    static constexpr Real kToolSpeed = 0.4_r, kToolTurn = 1.5_r; // m/s, rad/s
    // A servo's setpoint relaxes to its target, as a robot controller's motion profile: it walks there at the joint's
    // top speed at most (UR5e's 180 deg/s; a gripper's 0.15 m/s) and eases in over kServoSettle. Pushed off by more
    // than the spring answers at full force (maxForce / k), it yields to stay that far - a slip, not a wound-up
    // spring: let go, the joint comes back along the profile. Without it a servo whose damper alone eats its whole
    // force at a fifth of a rad/s ran full force one way, then the other - the arm bounced at 4.6 Hz, the wrists whipped.
    static constexpr Real kServoTurnSpeed = kPi, kServoTravelSpeed = 0.15_r, kServoSettle = 0.2_r; // rad/s, m/s, s
    // The scene's controllers (SceneGraph::controllers - a ready arm panel from controller_add, RobotControllers.cpp):
    // an action's value from keys, a pad, a script or a policy, -1..1 a component (a vector2: x y), held until set
    // again; every step it moves an IK goal along the floor, up and down or about the vertical (the arm follows,
    // leadGoals), closes the gripper by its share, walks a joint's servo or sets a driver's duty. False: no such action.
    bool setControllerInput(uint32_t controller, const std::string& action, const Vector3& value, std::string& error);
    Vector3 controlValue(uint32_t controller, const std::string& action) const; // as last set; 0 when never
    // A controller's command while the world runs (a plugin's tick, robot_command) - not an edit of the scene: a joint's
    // main freedom to a "target" (its servo; rad or m, within its limits) or at a "velocity" (its velocity motor), a
    // driver's "duty" (-1..1), a force's "strength" (a thruster's throttle), held until commanded again. The authored scene is untouched: Stop builds the world from it
    // again, the command forgotten. False and why: no such joint or driver, no such word, no drive for it.
    bool command(PhysicsWorld& physics, uint32_t id, const std::string& what, Real value, std::string& error);
    // Joints that two masters drove within one frame - the controller (jog, grip) and a command (a plugin's tick, a
    // script): the last one wins each frame and the joint jerks between them. Each named once per run, then forgotten here.
    std::vector<uint32_t> takeFoughtJoints();
    // A force and a torque on a body over the next frame (N, N m; world), at its centre of mass, at every substep, then
    // forgotten - how a plugin extends the physics (wind, a magnet, a thruster). Given again it
    // adds up within the frame. False and why: the entity has no moving body.
    bool push(const PhysicsWorld& physics, uint32_t entity, const Vector3& force, const Vector3& torque, std::string& error);

    // The mouse's hand (an editor's grab): body `body` held at `point` (world, on the body) by the engine's mouse
    // joint (PhysicsWorld::addHand, Box3D samples' tuning: 7.5 Hz, critically damped, at most 100 weights, its
    // spin braked) solved with the contacts; its weight carried at the held point, so it hangs at the cursor, not
    // g / w^2 = 4.4 mm under it. A robot's link is pulled as the whole robot: the spring as stiff and as strong as
    // for the robot's mass (Box3D scales a spring by the held body's mass - by a light finger the arm's motors
    // would hardly feel it). The target moves with setGrabTarget. A poke of the privileged loop, not a robot's
    // actuator.
    void grab(PhysicsWorld& physics, int body, const Vector3& point);
    void setGrabTarget(const Vector3& target) { if (isFinite(target)) grabTarget_ = target; } // a NaN target is not followed
    void releaseGrab(PhysicsWorld& physics);
    int grabbed() const { return grabBody_; }
    const std::vector<std::string>& notes() const { return notes_; }

    // The scene's power (SceneGraph::batteries, drivers; RobotPower.cpp). A driver's H-bridge puts its duty of the bus
    // voltage on its joint's DC motor; every substep a pack's terminal voltage and its motors' currents are solved
    // together, exactly - the motors in parallel on the pack's R0 - and the pack is drained by their sum
    // (electro/Battery.h). Optional both: a driver with no battery runs on an ideal bus at its motor line's voltage, a
    // DC motor with no driver on its line's voltage. A spent pack's protection opens the bus: its motors coast (or
    // brake, as their drivers say at duty 0).
    struct PowerReading {
        Real voltage = 0; // a battery: at its terminals; a driver: on its motor [V]
        Real current = 0; // a battery: out of it (< 0: charged back); a driver: through its motor [A]
        Real soc = 0;     // a battery's charge, 0..1
        bool spent = false;
        // The books since the start [J]: a battery - what its load got (integral of V I) and its heat in R0 and R1; a
        // driver - its motor's heat in the winding and the switches (I^2 R) and its shaft's work (K I w; < 0: braking).
        double energy = 0, heat = 0, work = 0;
    };
    bool powerReading(uint32_t id, PowerReading& out) const; // false: no such battery or driver in the running world
    // Each IK goal's gripper as it reports itself (Frame::GripInfo): open, closing, holding, closed on nothing.
    std::vector<Frame::GripInfo> grips(const PhysicsWorld& physics) const;
    void setDuties(const std::vector<DriverObject>& drivers); // the duties set while the world runs (a slider dragged)

private:
    struct LiveJoint {
        JointObject spec;
        int joint = -1, a = -1, b = -1; // the engine's joint and bodies (b -1: the world)
        int dof = -1;                   // its main freedom
        bool ownDrive = false;          // a servo or a DC motor: our code drives it
        mutable Real effort = 0;        // what our drive put out at the last substep
        mutable Real current = 0;       // a DC motor's winding current that made it, A (its torque / (K N)): what a current sensor reads
        mutable Real setpoint = std::numeric_limits<Real>::quiet_NaN(); // a servo's, on its way to the target (kServoSettle)
        int driver = -1;                // drivers_: the H-bridge its DC motor runs through (-1: its own line's voltage)
    };
    struct JointAxis { // a joint's main freedom now: its axis in the world, frame a's origin, the links' speed along it
        BodyState A, B;
        Vector3 axis{0.0_r}, at{0.0_r};
        bool turn = false;
        Real speed = 0; // rad/s or m/s, a against b
    };
    JointAxis axisOf(const PhysicsWorld& physics, const LiveJoint& j) const;

    struct LivePack {
        uint32_t id = 0;
        Battery battery;
        Real voltage = 0, current = 0;
    };
    struct LiveDriver {
        size_t spec = 0, joint = 0; // graph_.drivers, joints_
        int pack = -1;              // packs_ (-1: an ideal bus)
        Real voltage = 0, current = 0;
        Real emf = 0;              // K^2 / R [N m s/rad]: how much of `current` is the back EMF's -K w / R - while the winding's
                                   // current follows its speed (driven or braked, not at its limit; 0 open): drive() takes it implicitly
        double heat = 0, work = 0; // [J] since the start: I^2 R and K I w (PowerReading)
        double integral = 0, lastError = 0; // its loop's (DriverObject::loopSensor): the error's sum, unit s; the last error
        double derivative = 0;     // its loop's filtered derivative of the error
        int64_t nextLoopNs = 0;    // when its loop runs next
        bool looped = false;       // its loop has run once: the derivative has a last error to go from
    };
    std::vector<LivePack> packs_;
    std::vector<LiveDriver> drivers_;
    void buildPower();
    void power(const PhysicsWorld& physics, Real h);
    void regulate(); // the drivers' loops: each a PID from its sensor's reading to its duty, at its rate
    void setDrive(PhysicsWorld& physics, LiveJoint& live, const JointObject& j);
    struct ControlLive {
        uint32_t controller = 0;
        std::string action;
        Vector3 value{0.0_r};
        Real applied = -1; // grip: the share sent to the fingers last
    };
    std::vector<ControlLive> controls_;
    std::unordered_set<uint32_t> handed_; // joints whose drive the panel set (grip, jog): an edit that leaves them keeps it
    enum Master { ByController, ByCommand };
    std::map<uint32_t, std::pair<long long, long long>> masters_; // joint -> the frame the controller, a command last drove it
    std::set<uint32_t> fought_;                                     // named already this run
    std::vector<uint32_t> newlyFought_;
    long long frame_ = 0;
    void drove(uint32_t joint, Master who);
    std::unordered_map<int, std::pair<Vector3, Vector3>> pushes_; // body -> force, torque over the next frame (push)
    void driveControllers(PhysicsWorld& physics, Real dt);
    // The cars the controllers drive by their `throttle` and `steer` values (RobotCar.cpp): a speed and a turn rate held
    // by each car's own IMU; its gyroscope loop's integral by chassis.
    void driveCars(PhysicsWorld& physics, Real dt);
    void driveCar(PhysicsWorld& physics, uint32_t chassis, Real speed, Real turn, Real dt);
    std::map<uint32_t, Real> carIntegral_;
    // The drones the controllers fly by their `throttle`, `yaw`, `pitch` and `roll` values (RobotDrone.cpp): a velocity
    // and a turn rate, the place held when the sticks are let go - by each drone's own IMU and GNSS.
    void driveDrones(PhysicsWorld& physics, Real dt);
    void driveDrone(PhysicsWorld& physics, uint32_t frame, Real climb, Real turn, Real forward, Real right, Real dt);
    struct DroneState {
        bool levelled = false, flying = false, settledLevel = false, settledHeight = false;
        Quaternion world, attitude;    // the IMU's level frame in the world (its still start, as made); its axes now
        Vector3 place{0.0_r}, velocity{0.0_r}, hold{0.0_r}, integral{0.0_r}, accel{0.0_r}; // accel: the last asked
        Real heading = 0;
        int64_t fixNs = -1, baroNs = -1;
        KalmanAxis nav[3];             // x, y, z: its place, velocity and accelerometer offset by IMU and GNSS
    };
    std::map<uint32_t, DroneState> drones_;
    // A joint's drive set by the robot's own controller (a car's knuckle, a wheel, a blade): its target, or with
    // `velocity` its speed.
    void holdJoint(PhysicsWorld& physics, uint32_t joint, bool velocity, Real value);
    void moveGoal(PhysicsWorld& physics, const ControllerAction& a, const Vector3& v, Real dt);
    void driveGrip(PhysicsWorld& physics, const ControllerAction& a, Real part);
    void jogJoint(PhysicsWorld& physics, const ControllerAction& a, Real v, Real dt);
    bool coordinates(const PhysicsWorld& physics, const LiveJoint& j, Real c[6]) const;
    void buildJoint(PhysicsWorld& physics, const JointObject& j);
    void drive(PhysicsWorld& physics, const LiveJoint& j, Real h) const; // h: the substep
    void pullSpring(PhysicsWorld& physics, const LiveJoint& j, Real h) const; // a spring between two points (JointType::Distance)
    void readPoses(const PhysicsWorld& physics);
    // The force on every body in its reach: one impulse, or a substep h's share of a constant one (a rocket's burns its
    // feed's propellant over h).
    void actForce(PhysicsWorld& physics, const Force& f, Real h = 0);
    bool fired(uint32_t id) const { return std::binary_search(firedIds_.begin(), firedIds_.end(), id); }
    void markFired(uint32_t id);
    void dropLost(PhysicsWorld& physics);
    void leadGoals(PhysicsWorld& physics, Real dt);
    static std::unordered_set<uint32_t> animatedEntities(const SceneGraph& g);
    void sampleTake(const PhysicsWorld& physics);
    void leadAnimation(PhysicsWorld& physics, Real time, Real h);
    void playFields(PhysicsWorld& physics); // the keyed fields taken by command: a servo's target, a duty, a strength
    std::shared_ptr<const TriMesh> meshOf(const Entity& e) const;
    void findDrawn() const;

    SceneGraph graph_, live_;
    // What a frame says of each entity besides where its body is now - its mesh, colour, texture, marks: found once
    // and kept until the goals change. Found a frame, it was the scene flattened and every mesh keyed again: 12 µs an
    // entity, 122 ms a frame of ten thousand cubes.
    struct Drawn {
        Frame::Body body;
        size_t entity = SIZE_MAX; // its place in live_.entities; none: an array's copy, drawn where the array put it
    };
    mutable std::vector<Drawn> drawn_;
    mutable bool drawnKnown_ = false;
    mutable std::vector<ContactPoint> contacts_; // contactsNow: the engine's, until the next step
    mutable bool contactsKnown_ = false;
    bool watchingContacts_ = false;
    std::map<ContactPair, ContactSample> previousContacts_;
    std::vector<ContactEvent> contactEvents_;
    void sampleContactEvents(const PhysicsWorld& physics);
    int framesToLostCheck_ = 0;
    std::vector<Entity> flat_;                       // worldEntities(graph_): world poses, instances, array copies
    std::unordered_map<uint32_t, int> bodyOfEntity_; // entity id -> body
    std::vector<uint32_t> entityOfBody_;             // body -> entity id (0: none)
    std::vector<int> flatOfBody_;                    // body -> its place in flat_ (-1: none): the tags a force filters by
    std::vector<uint32_t> firedIds_;                 // the impulse forces that have fired, sorted
    std::vector<LiveJoint> joints_;
    std::vector<std::unique_ptr<LiveSensor>> sensors_;
    SceneGraph posed_;                                 // the graph at the clip's time (Animation.h)
    std::vector<std::pair<uint32_t, int>> animated_;   // the clip's entities and their kinematic bodies
    std::vector<uint32_t> free_;                       // the entities on bodies the engine moves (dynamic, or kinematic by their own velocity) that no sequence leads: what a take records
    std::vector<std::pair<uint32_t, int>> zones_;      // the entities whose collider is a trigger, and their bodies
    std::vector<double> propellant_, dry_;             // body -> its propellant left and its mass without it, kg (Force::isp)
    std::vector<char> stands_;                         // body -> it is static (stands()): its pose is the scene's, and in a zone that stands it is not news
    std::vector<std::pair<int, int>> inside_;          // after the last step: a zone's body and a body inside it
    bool recording_ = false;
    Real takeFrom_ = 0; // the take's start, s of the world's time
    std::vector<std::vector<AnimKey>> take_;           // a sample a frame, an entity of free_ each
    int64_t clockNs_ = 0;
    std::unordered_map<uint32_t, int> robotOf_;      // entities tied by joints - robots' links - and their robot (robotGroups)
    std::unordered_map<uint32_t, std::pair<Vector3, Quaternion>> carried_; // goal id -> the pose its effector is led to now
    std::unordered_map<uint32_t, Real> pathFrom_; // goal id -> the world's time its path began (none: the run's start)
    std::vector<std::string> notes_;
    int grabBody_ = -1, grabJoint_ = -1;                    // the held body and the hand's joint
    Vector3 grabLocal_{0.0_r}, grabTarget_{0.0_r};          // the held point in the body's frame; where it is led
    void carryGrab(PhysicsWorld& physics) const;
    mutable std::map<std::string, std::shared_ptr<const TriMesh>> meshes_; // by entityGeometryKey
};

} // namespace ke
