// Written by tools/gen_bindings.py from the core's ops_list - do not edit; run it again when an operation changes.
// Level 2 of the bindings (docs/contracts/bindings.md): a class per operation of the core; Scene.Run sends it.
#nullable enable
namespace Kinetica;

/// <summary>An operation with its arguments: what Scene.Run sends.</summary>
public abstract class Operation
{
    /// <summary>Its name in ops_list.</summary>
    public abstract string OpName { get; }
    /// <summary>Its arguments as the JSON object ke_call takes.</summary>
    public abstract string ArgsJson();
}

/// <summary>The core's operations, one class each.</summary>
public static class Ops
{
    /// <summary><c>assembly_actuator</c>: Join two shapes with a motor in one step: a hinge (rotary) or a slider (linear) along a world axis, put where they meet (anchor: else the middle of the face they touch by), with a servo tuned to what it carries - it holds the pose it is made in, drooping a degree at most, critically damped. Then assembly_drive target turns or slides it. Geometry alone becomes a body (the note says)</summary>
    public sealed class AssemblyActuator : Operation
    {
        public long A { get; set; }
        public double[]? Anchor { get; set; }
        public double[]? Axis { get; set; }
        public long? B { get; set; }
        /// <summary>one of: rotary, linear</summary>
        public string? Kind { get; set; }
        public string? Name { get; set; }
        public AssemblyActuator(long a) { A = a; }
        public override string OpName => "assembly_actuator";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("a", A);
            o.Put("anchor", Anchor);
            o.Put("axis", Axis);
            o.Put("b", B);
            o.Put("kind", Kind);
            o.Put("name", Name);
            return o.End();
        }
    }

    /// <summary><c>assembly_add</c>: An assembly put into the scene in one step: by its name (assembly_list), a file, or text - blocks of the scene file as scene_get gives them, with ids of their own (unused ones are given: whatever refers to whatever inside keeps doing so) - so a whole robot of shapes, joints, drives, sensors and a controller is one call. Under a group of its name standing at position (none: the origin) - the group moves and turns it whole. Answers the group's id and each id of the text with the one it got. overrides: its parts changed as it goes in, each a scene_set by the part's name - {name: "Батарея 1", line: cells, key: parallel, values: [2]} - so a ready robot takes another battery, motor or panel in the same call</summary>
    public sealed class AssemblyAdd : Operation
    {
        public string? File { get; set; }
        public string? Name { get; set; }
        /// <summary>[{name: str, line: str, key?: str, values?: []}]</summary>
        public string? Overrides { get; set; }
        public double[]? Position { get; set; }
        public string? Text { get; set; }
        public AssemblyAdd() { }
        public override string OpName => "assembly_add";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("file", File);
            o.Put("name", Name);
            o.PutJson("overrides", Overrides);
            o.Put("position", Position);
            o.Put("text", Text);
            return o.End();
        }
    }

    /// <summary><c>assembly_attach</c>: A new link against a face of the target, joined to it at the face's centre (the magnet's click): shaped as the target, a body of its own - default density, friction and collider, nothing of what the target is made of. axis: 0 and 1 across the face, 2 along its normal (a wheel); the answer gives the joint's axis in the world. Answers id (the new link, as entity) and joint</summary>
    public sealed class AssemblyAttach : Operation
    {
        /// <summary>one of: +x, -x, +y, -y, +z, -z</summary>
        public string Face { get; set; }
        public long Target { get; set; }
        /// <summary>one of: 0, 1, 2</summary>
        public long? Axis { get; set; }
        /// <summary>one of: hinge, weld, slider, ball, cylinder, universal, planar</summary>
        public string? Joint { get; set; }
        public string? Name { get; set; }
        public double[]? Size { get; set; }
        public AssemblyAttach(string face, long target) { Face = face; Target = target; }
        public override string OpName => "assembly_attach";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("face", Face);
            o.Put("target", Target);
            o.Put("axis", Axis);
            o.Put("joint", Joint);
            o.Put("name", Name);
            o.Put("size", Size);
            return o.End();
        }
    }

    /// <summary><c>assembly_camera</c>: A stereo camera with a body of its own, as one is bought: the housing (model: an OBJ or STL made in the mount's frame - +x out of the lenses, +y along the baseline, lenses on its mid-line, metres; none: a box about the lenses) and the stereo sensor its child on the lenses' axis, 1 mm before its front. On a face of a shape: its back on the face, looking out, welded to the shape when that moves. Free: fixed at position, looking at look_at, its baseline level. Answers the housing's, the sensor's and the weld's ids. housed false: the eyes alone - a sensor with a pose, free in the world or the child of the shape, no housing and no weld (housing 0). kind camera: one lens, no depth (baseline unused) - the same camera, placed the same way</summary>
    public sealed class AssemblyCamera : Operation
    {
        /// <summary>m (0.10)</summary>
        public double? Baseline { get; set; }
        /// <summary>one of: +x, -x, +y, -y, +z, -z</summary>
        public string? Face { get; set; }
        /// <summary>degrees (65)</summary>
        public double? Fov { get; set; }
        /// <summary>px (240; a camera 360)</summary>
        public double? Height { get; set; }
        /// <summary>bool (true)</summary>
        public bool? Housed { get; set; }
        /// <summary>one of: stereo, camera</summary>
        public string? Kind { get; set; }
        public double[]? LookAt { get; set; }
        public string? Model { get; set; }
        public string? Name { get; set; }
        public double[]? Normal { get; set; }
        public double[]? Point { get; set; }
        public double[]? Position { get; set; }
        public long? Target { get; set; }
        /// <summary>px (320; a camera 640)</summary>
        public double? Width { get; set; }
        public AssemblyCamera() { }
        public override string OpName => "assembly_camera";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("baseline", Baseline);
            o.Put("face", Face);
            o.Put("fov", Fov);
            o.Put("height", Height);
            o.Put("housed", Housed);
            o.Put("kind", Kind);
            o.Put("look_at", LookAt);
            o.Put("model", Model);
            o.Put("name", Name);
            o.Put("normal", Normal);
            o.Put("point", Point);
            o.Put("position", Position);
            o.Put("target", Target);
            o.Put("width", Width);
            return o.End();
        }
    }

    /// <summary><c>assembly_can_reach</c>: Inverse kinematics as a question, nothing moved: whether the effector's frame can reach a point with a turn (as assembly_reach takes them), the errors left, the manipulability (zero at a singularity) and each limited joint's room to its nearest limit, the least of them tightest_room (m or rad)</summary>
    public sealed class AssemblyCanReach : Operation
    {
        public long Effector { get; set; }
        public double[] Position { get; set; }
        /// <summary>[[3],[3],[3]]</summary>
        public string? Basis { get; set; }
        public double[]? Quaternion { get; set; }
        public AssemblyCanReach(long effector, double[] position) { Effector = effector; Position = position; }
        public override string OpName => "assembly_can_reach";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("effector", Effector);
            o.Put("position", Position);
            o.PutJson("basis", Basis);
            o.Put("quaternion", Quaternion);
            return o.End();
        }
    }

    /// <summary><c>assembly_check</c>: The mechanism checked before it plays (the scene untouched): a joint whose links are not where it holds them (a locked freedom off zero: its coordinate, mm or degrees), a joint with a link gone, bodies of a mechanism whose bounding boxes cross by more than 5 mm. Answers clean (nothing found; the answer's own ok only says the check ran) and problems: kind (joint_apart, joint_link, overlap, joint_weak, mass_ratio, no_collider, wheel_axis, mesh_missing), id, with (the other body), text; a joint_apart also dof (tx..rz) and off (m or rad), its coordinate as a number; an overlap off (m), how deep; a joint_weak (a driven turn whose most torque - the servo's limit, a DC motor's stall K U / R - is below the weight past it at its worst lever; not said when a model past it has no mass of its own) dof, off (N m, the torque it needs) and most (N m, what it gives); a mass_ratio (a joint whose links' masses differ over 20 000 times: from about 40 000 the light one is thrown about) with (the light link) and off (the ratio); a no_collider: a free body (no joint holds it) with no collider - it falls through everything; a wheel_axis: a hinge turning its one round link (a cylinder shape or collider, held by no other joint - a wheel, not a column) more than 10° off that link's own axis - with (the wheel), off (rad); a mesh_missing: a model file that cannot be read - a box of its size stands in for it</summary>
    public sealed class AssemblyCheck : Operation
    {
        public AssemblyCheck() { }
        public override string OpName => "assembly_check";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>assembly_connect</c>: Joints among the shapes at once, one step: each pair that touches (pattern touching) or each to the next in the order given (chain: the first is the base, each hangs on the one before) - each as assembly_joint makes it with no place given: where the two meet, of `type` (hinge). Pairs joined already are left. The joints are the answer</summary>
    public sealed class AssemblyConnect : Operation
    {
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public bool? Independent { get; set; }
        /// <summary>one of: touching, chain</summary>
        public string? Pattern { get; set; }
        /// <summary>one of: hinge, weld, slider, ball, cylinder, universal, planar, shock</summary>
        public string? Type { get; set; }
        public AssemblyConnect() { }
        public override string OpName => "assembly_connect";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            o.Put("independent", Independent);
            o.Put("pattern", Pattern);
            o.Put("type", Type);
            return o.End();
        }
    }

    /// <summary><c>assembly_describe</c>: An assembly studied before one's own is built - how a ready car, arm or stand is made: its bodies as a tree of joints with shapes, masses and roles, the drives, motors, sensors and batteries, in words as scene_describe gives the scene (by its name, assembly_list, or a file); nothing is put into the scene</summary>
    public sealed class AssemblyDescribe : Operation
    {
        public string? File { get; set; }
        public string? Name { get; set; }
        public AssemblyDescribe() { }
        public override string OpName => "assembly_describe";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("file", File);
            o.Put("name", Name);
            return o.End();
        }
    }

    /// <summary><c>assembly_drive</c>: A drive on a joint's freedom (none: its main one - a hinge's turn, a slider's travel), its output a generalised force the robot's own code puts on the joint: servo (stiffness &gt; 0, damping, target, velocity, force), velocity motor (velocity, force) or DC motor (voltage, resistance, constant, ratio - its gearbox, motor turns per turn of the joint: torque and back EMF times ratio; a driver feeds it: assembly_power); a turn in rad and N m, a travel in m and N. The kind: as given, else as the fields given say (stiffness or target: servo; voltage, resistance or constant or ratio: DC motor), else the drive's own. Fields not given keep their values; the answer gives the drive as it now stands; joints: several at once, in the same step of a running scene (a gripper's fingers)</summary>
    public sealed class AssemblyDrive : Operation
    {
        /// <summary>number (N m/A)</summary>
        public double? Constant { get; set; }
        /// <summary>number (N m s/rad or N s/m)</summary>
        public double? Damping { get; set; }
        /// <summary>one of: tx, ty, tz, rx, ry, rz</summary>
        public string? Dof { get; set; }
        /// <summary>number (N m or N)</summary>
        public double? Force { get; set; }
        public long? Joint { get; set; }
        public long[]? Joints { get; set; }
        /// <summary>one of: servo, velocity, dcmotor</summary>
        public string? Kind { get; set; }
        public bool? On { get; set; }
        /// <summary>number (motor turns per joint turn; 1)</summary>
        public double? Ratio { get; set; }
        /// <summary>number (ohm)</summary>
        public double? Resistance { get; set; }
        /// <summary>number (N m/rad or N/m)</summary>
        public double? Stiffness { get; set; }
        /// <summary>number (rad or m)</summary>
        public double? Target { get; set; }
        /// <summary>number (rad/s or m/s)</summary>
        public double? Velocity { get; set; }
        /// <summary>number (V)</summary>
        public double? Voltage { get; set; }
        public AssemblyDrive() { }
        public override string OpName => "assembly_drive";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("constant", Constant);
            o.Put("damping", Damping);
            o.Put("dof", Dof);
            o.Put("force", Force);
            o.Put("joint", Joint);
            o.Put("joints", Joints);
            o.Put("kind", Kind);
            o.Put("on", On);
            o.Put("ratio", Ratio);
            o.Put("resistance", Resistance);
            o.Put("stiffness", Stiffness);
            o.Put("target", Target);
            o.Put("velocity", Velocity);
            o.Put("voltage", Voltage);
            return o.End();
        }
    }

    /// <summary><c>assembly_encoder</c>: An incremental encoder on the joint's main freedom. A line gives four quadrature counts. reference explicitly supplies the calibrated joint coordinate at count zero, in rad or m; omitting it leaves absolute position unreferenced. No automatic homing or true-pose lookup.</summary>
    public sealed class AssemblyEncoder : Operation
    {
        public long Joint { get; set; }
        public long? Lines { get; set; }
        public string? Name { get; set; }
        public double? Reference { get; set; }
        public AssemblyEncoder(long joint) { Joint = joint; }
        public override string OpName => "assembly_encoder";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("joint", Joint);
            o.Put("lines", Lines);
            o.Put("name", Name);
            o.Put("reference", Reference);
            return o.End();
        }
    }

    /// <summary><c>assembly_goal</c>: A goal for an effector: a see-through cube around it, at its pose; moving or turning the cube drives the effector there by inverse kinematics, the chain's servos following (a window's gizmo moves it while the scene plays); on a moving body with no joints (a drone, a cart) the cube is what its own controller - a plugin's component - leads it to</summary>
    public sealed class AssemblyGoal : Operation
    {
        public long Effector { get; set; }
        public AssemblyGoal(long effector) { Effector = effector; }
        public override string OpName => "assembly_goal";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("effector", Effector);
            return o.End();
        }
    }

    /// <summary><c>assembly_goal_pose</c>: A goal put at a pose at once: a position (world metres) and a turn - Euler degrees, or a quaternion; what is left out stays. While the scene plays the arm leads its effector there in a straight line (a controller's linear move) and its servos hold it - a script's way to try the arm's IK and how it settles; a goal walking a path leaves it. Answers the goal's position and turn</summary>
    public sealed class AssemblyGoalPose : Operation
    {
        public long Goal { get; set; }
        public double[]? Position { get; set; }
        public double[]? Quaternion { get; set; }
        /// <summary>[rx,ry,rz] degrees</summary>
        public double[]? Turn { get; set; }
        public AssemblyGoalPose(long goal) { Goal = goal; }
        public override string OpName => "assembly_goal_pose";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("goal", Goal);
            o.Put("position", Position);
            o.Put("quaternion", Quaternion);
            o.Put("turn", Turn);
            return o.End();
        }
    }

    /// <summary><c>assembly_grip</c>: A gripper closed (close: true, the default) or opened: each finger - a slider on the effector of the IK goal given (or of the effector itself) - slides to its far end with its drive capped at force N (default 2), so it stops on what it meets and presses with that force; opening, back to its near end with open_force (default 40); travel: to that many metres from open, capped at force (a wheel's step). All the fingers in one step</summary>
    public sealed class AssemblyGrip : Operation
    {
        public long Goal { get; set; }
        public bool? Close { get; set; }
        public double? Force { get; set; }
        public double? OpenForce { get; set; }
        public double? Travel { get; set; }
        public AssemblyGrip(long goal) { Goal = goal; }
        public override string OpName => "assembly_grip";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("goal", Goal);
            o.Put("close", Close);
            o.Put("force", Force);
            o.Put("open_force", OpenForce);
            o.Put("travel", Travel);
            return o.End();
        }
    }

    /// <summary><c>assembly_joint</c>: A joint between two shapes (b 0: the world) at a world point along a world direction - none given, where the two meet, about the likeliest of three axes (jointAxes: the faces' normal and the two along them; a slider or a shock along the weight, a round part on its own axis, never coaxial with a hinge next in the chain) - the answer's axes lists them, the likeliest first; the answer says both (a shock: a slider whose own spring (its line spring: stiffness, damping, rest - no servo) carries a weight at 4 Hz, damping ratio 0.5, its rest set short by its sag so the weight stands where it was made from Play on - a's when b is fixed or the world, else the heavier one's shared by its shocks, the earlier ones set to the new share unless changed by hand). A shape that is geometry only becomes a body - a, the moving link, rigid; b, what it hangs on, rigid, and fixed when the joint starts a mechanism (neither joined yet), free when it adds to one - since a joint holds bodies; the answer's note says which. A rope or a spring ties point anchor of a to point to of b instead, turning freely at both: a rope holds them at most length apart (none: as far as they are), slack nearer; a spring pulls them to length at rest with stiffness N/m and damping N s/m (none: a's weight hangs on it at 1.5 Hz, damping ratio 0.1)</summary>
    public sealed class AssemblyJoint : Operation
    {
        public long A { get; set; }
        public long B { get; set; }
        public double[]? Anchor { get; set; }
        public double[]? Axis { get; set; }
        /// <summary>number (N s/m)</summary>
        public double? Damping { get; set; }
        public bool? Independent { get; set; }
        /// <summary>number (m)</summary>
        public double? Length { get; set; }
        public string? Name { get; set; }
        /// <summary>number (N/m)</summary>
        public double? Stiffness { get; set; }
        public double[]? To { get; set; }
        /// <summary>one of: hinge, weld, slider, ball, cylinder, universal, planar, shock, rope, spring</summary>
        public string? Type { get; set; }
        public AssemblyJoint(long a, long b) { A = a; B = b; }
        public override string OpName => "assembly_joint";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("a", A);
            o.Put("b", B);
            o.Put("anchor", Anchor);
            o.Put("axis", Axis);
            o.Put("damping", Damping);
            o.Put("independent", Independent);
            o.Put("length", Length);
            o.Put("name", Name);
            o.Put("stiffness", Stiffness);
            o.Put("to", To);
            o.Put("type", Type);
            return o.End();
        }
    }

    /// <summary><c>assembly_list</c>: The assemblies (сборки) - parts of scenes kept as scene files, a car, a gripper, a stand: the program's own and the user's (assembly_save), each its name and file</summary>
    public sealed class AssemblyList : Operation
    {
        public AssemblyList() { }
        public override string OpName => "assembly_list";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>assembly_path</c>: A goal's trajectory: from where the goal stands through the points (world metres) at a speed, while the scene plays - from the start, or from the moment it is set; held at the end, or round again (loop). Each point may have a turn: between two points the goal turns by slerp in step with its travel; smooth: a camera's flight - a centripetal Catmull-Rom spline through the points at constant speed, the turns by SQUAD. The arm follows by inverse kinematics every frame. A new path starts where the last one ends, or at start (turned start_turn): a way re-planned on the walk from where the goal is now (sim_state's goals); no points: the goal stays there. Answers its length and how long it takes</summary>
    public sealed class AssemblyPath : Operation
    {
        public long Goal { get; set; }
        /// <summary>[[x,y,z], ...]</summary>
        public string Points { get; set; }
        /// <summary>bool (its front, +x, turned level along the way at every point and at the start - a vehicle's heading)</summary>
        public bool? FaceTravel { get; set; }
        public bool? Loop { get; set; }
        /// <summary>[[w,x,y,z], ...]</summary>
        public string? Quaternions { get; set; }
        public bool? Smooth { get; set; }
        /// <summary>m/s</summary>
        public double? Speed { get; set; }
        public double[]? Start { get; set; }
        public double[]? StartQuaternion { get; set; }
        /// <summary>[rx,ry,rz] degrees</summary>
        public double[]? StartTurn { get; set; }
        /// <summary>m a radian (a turn walked as so much length)</summary>
        public double? TurnLength { get; set; }
        /// <summary>[[rx,ry,rz] degrees, ...]</summary>
        public string? Turns { get; set; }
        public AssemblyPath(long goal, string points) { Goal = goal; Points = points; }
        public override string OpName => "assembly_path";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("goal", Goal);
            o.PutJson("points", Points);
            o.Put("face_travel", FaceTravel);
            o.Put("loop", Loop);
            o.PutJson("quaternions", Quaternions);
            o.Put("smooth", Smooth);
            o.Put("speed", Speed);
            o.Put("start", Start);
            o.Put("start_quaternion", StartQuaternion);
            o.Put("start_turn", StartTurn);
            o.Put("turn_length", TurnLength);
            o.PutJson("turns", Turns);
            return o.End();
        }
    }

    /// <summary><c>assembly_power</c>: Power a DC motor with a driver at duty 0. Default: first battery or a new 3S pack. Pass battery for an existing pack or new_battery=true for a separate one. Returns id and battery.</summary>
    public sealed class AssemblyPower : Operation
    {
        public long Joint { get; set; }
        public long? Battery { get; set; }
        public bool? NewBattery { get; set; }
        public AssemblyPower(long joint) { Joint = joint; }
        public override string OpName => "assembly_power";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("joint", Joint);
            o.Put("battery", Battery);
            o.Put("new_battery", NewBattery);
            return o.End();
        }
    }

    /// <summary><c>assembly_preset</c>: Put a ready link (assembly_presets) at a place: wheels, a hinge about the normal, a slider...</summary>
    public sealed class AssemblyPreset : Operation
    {
        public string Preset { get; set; }
        public long Target { get; set; }
        /// <summary>one of: 0, 1, 2</summary>
        public long? Axis { get; set; }
        /// <summary>one of: +x, -x, +y, -y, +z, -z</summary>
        public string? Face { get; set; }
        public bool? Flip { get; set; }
        public bool? Mirror { get; set; }
        public double[]? Normal { get; set; }
        public double[]? Point { get; set; }
        public AssemblyPreset(string preset, long target) { Preset = preset; Target = target; }
        public override string OpName => "assembly_preset";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("preset", Preset);
            o.Put("target", Target);
            o.Put("axis", Axis);
            o.Put("face", Face);
            o.Put("flip", Flip);
            o.Put("mirror", Mirror);
            o.Put("normal", Normal);
            o.Put("point", Point);
            return o.End();
        }
    }

    /// <summary><c>assembly_presets</c>: The ready links in the pie menu's order (clockwise from the top): word, name</summary>
    public sealed class AssemblyPresets : Operation
    {
        public AssemblyPresets() { }
        public override string OpName => "assembly_presets";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>assembly_reach</c>: Inverse kinematics: the effector's frame to a point with a turn (quaternion, or basis - a rotation matrix by rows; none: the point only), the chain from the body it hangs from solved by damped least squares; the coordinates become the targets of the chain's servos (set: pose - the links posed there at once, the servos holding it). Answers whether it reached, the errors left, the coordinates, the joints with no servo</summary>
    public sealed class AssemblyReach : Operation
    {
        public long Effector { get; set; }
        public double[] Position { get; set; }
        /// <summary>[[3],[3],[3]]</summary>
        public string? Basis { get; set; }
        public double[]? Quaternion { get; set; }
        /// <summary>one of: targets, pose</summary>
        public string? Set { get; set; }
        public AssemblyReach(long effector, double[] position) { Effector = effector; Position = position; }
        public override string OpName => "assembly_reach";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("effector", Effector);
            o.Put("position", Position);
            o.PutJson("basis", Basis);
            o.Put("quaternion", Quaternion);
            o.Put("set", Set);
            return o.End();
        }
    }

    /// <summary><c>assembly_save</c>: The objects ids with all under them and what belongs to them - joints between them, their sensors, drivers and batteries, the controllers that drive only them - kept as the user's assembly of this name (a scene file standing about the origin on the floor). Answers its file</summary>
    public sealed class AssemblySave : Operation
    {
        public string Name { get; set; }
        public long[]? Ids { get; set; }
        public AssemblySave(string name) { Name = name; }
        public override string OpName => "assembly_save";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("name", Name);
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>assembly_sensor</c>: A sensor put on a thing, no shape of its own: on a face of a shape a sonar looks out of it (x along the normal), an IMU lies flat on it (z out; no face: on top), a touch pad reads the contacts' normal force through it, a stereo camera looks out of it (its two lenses across the face; sensor_frame takes its pair), a camera too with one lens (a picture, no depth), a lidar sends its pattern of rays out of it - a beam, a ring, a sphere, a narrow grid, by its spec's rays_h, fov_h_deg, rays_v, fov_v_deg (its ring level on a side face), an optical_flow looks out of it at the surface sliding by (on the bottom: how fast the floor goes past, rad/s - times the height, the speed), a barometer reads the air's pressure of its height, a gnss its fix - position, velocity, lat, lon, alt (both with no face: on top); on a joint a wrench reads the force and torque it passes to its link, an effort its drive's force along a freedom (the truth: no device measures it so), a current its DC motor's winding current through a current sensor's datasheet (A; the torque is the motor's K N times it)</summary>
    public sealed class AssemblySensor : Operation
    {
        /// <summary>one of: imu, sonar, touch, stereo, camera, lidar, optical_flow, barometer, gnss, wrench, effort, current</summary>
        public string Kind { get; set; }
        /// <summary>one of: tx, ty, tz, rx, ry, rz</summary>
        public string? Dof { get; set; }
        /// <summary>one of: +x, -x, +y, -y, +z, -z</summary>
        public string? Face { get; set; }
        public long? Joint { get; set; }
        /// <summary>str (a row of its table, sensor_models; none: the table's first)</summary>
        public string? Model { get; set; }
        public double[]? Normal { get; set; }
        public double[]? Point { get; set; }
        /// <summary>{key: number, name?: str} over it</summary>
        public string? Spec { get; set; }
        public long? Target { get; set; }
        public AssemblySensor(string kind) { Kind = kind; }
        public override string OpName => "assembly_sensor";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("kind", Kind);
            o.Put("dof", Dof);
            o.Put("face", Face);
            o.Put("joint", Joint);
            o.Put("model", Model);
            o.Put("normal", Normal);
            o.Put("point", Point);
            o.PutJson("spec", Spec);
            o.Put("target", Target);
            return o.End();
        }
    }

    /// <summary><c>assembly_snap</c>: Where a link of `size` goes against a face of the target (a face, or the one nearest a world point)</summary>
    public sealed class AssemblySnap : Operation
    {
        public long Target { get; set; }
        /// <summary>one of: +x, -x, +y, -y, +z, -z</summary>
        public string? Face { get; set; }
        public double[]? Normal { get; set; }
        public double[]? Point { get; set; }
        public double[]? Size { get; set; }
        public AssemblySnap(long target) { Target = target; }
        public override string OpName => "assembly_snap";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("target", Target);
            o.Put("face", Face);
            o.Put("normal", Normal);
            o.Put("point", Point);
            o.Put("size", Size);
            return o.End();
        }
    }

    /// <summary><c>assembly_suggest</c>: The ready link a click most likely means at a place (a face, or point + normal of the polygon hit)</summary>
    public sealed class AssemblySuggest : Operation
    {
        public long Target { get; set; }
        /// <summary>one of: +x, -x, +y, -y, +z, -z</summary>
        public string? Face { get; set; }
        public double[]? Normal { get; set; }
        public double[]? Point { get; set; }
        public AssemblySuggest(long target) { Target = target; }
        public override string OpName => "assembly_suggest";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("target", Target);
            o.Put("face", Face);
            o.Put("normal", Normal);
            o.Put("point", Point);
            return o.End();
        }
    }

    /// <summary><c>assembly_wheel</c>: A wheel module at a side of a body (forward +x, left -z of its own frame): a shock absorber, a motor wheel whose positive duty drives forward, an encoder counting forward as positive, a driver at duty 0 on the battery</summary>
    public sealed class AssemblyWheel : Operation
    {
        /// <summary>one of: front_left, front_right, rear_left, rear_right, left, right</summary>
        public string Side { get; set; }
        public long Target { get; set; }
        public long? Battery { get; set; }
        /// <summary>lines (0: none)</summary>
        public double? Encoder { get; set; }
        /// <summary>one of: bodies, point</summary>
        public string? Model { get; set; }
        public bool? Power { get; set; }
        /// <summary>m (0.002 to 5; none: from the body)</summary>
        public double? Radius { get; set; }
        /// <summary>number (C_rr of a point wheel)</summary>
        public double? Rolling { get; set; }
        public bool? Suspension { get; set; }
        public AssemblyWheel(string side, long target) { Side = side; Target = target; }
        public override string OpName => "assembly_wheel";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("side", Side);
            o.Put("target", Target);
            o.Put("battery", Battery);
            o.Put("encoder", Encoder);
            o.Put("model", Model);
            o.Put("power", Power);
            o.Put("radius", Radius);
            o.Put("rolling", Rolling);
            o.Put("suspension", Suspension);
            return o.End();
        }
    }

    /// <summary><c>camera_aim</c>: A target camera: it always looks at object `at` (wherever the running world takes it) or at `point`, or (neither) at where it looks now; free: true - a free camera again, looking where it looked</summary>
    public sealed class CameraAim : Operation
    {
        public long Camera { get; set; }
        public long? At { get; set; }
        public bool? Free { get; set; }
        public double[]? Point { get; set; }
        public CameraAim(long camera) { Camera = camera; }
        public override string OpName => "camera_aim";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("camera", Camera);
            o.Put("at", At);
            o.Put("free", Free);
            o.Put("point", Point);
            return o.End();
        }
    }

    /// <summary><c>component_list</c>: Every plugin component in the scene (of one type: &lt;plugin&gt;.&lt;component&gt;): its object and values; an instance of a shape is a row too, with its master's values</summary>
    public sealed class ComponentList : Operation
    {
        public string? Type { get; set; }
        public ComponentList() { }
        public override string OpName => "component_list";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("type", Type);
            return o.End();
        }
    }

    /// <summary><c>component_remove</c>: A plugin's component taken off an object</summary>
    public sealed class ComponentRemove : Operation
    {
        public long Id { get; set; }
        public string Type { get; set; }
        public ComponentRemove(long id, string type) { Id = id; Type = type; }
        public override string OpName => "component_remove";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            o.Put("type", Type);
            return o.End();
        }
    }

    /// <summary><c>component_set</c>: A plugin's component on an object of any kind - a shape, a joint, a light - added if it has none, with these values (a number, [x, y, z], a flag, a word); the plugin's schema says what they mean and draws its card. One undo step</summary>
    public sealed class ComponentSet : Operation
    {
        public long Id { get; set; }
        public string Type { get; set; }
        /// <summary>{}</summary>
        public string? Values { get; set; }
        public ComponentSet(long id, string type) { Id = id; Type = type; }
        public override string OpName => "component_set";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            o.Put("type", Type);
            o.PutJson("values", Values);
            return o.End();
        }
    }

    /// <summary><c>controller_add</c>: A named empty controller (add actions and bindings with scene_set), or a controller for an arm's IK goal (preset 'arm') actions move (across the floor), lift, turn and - when the goal's effector has fingers - grip, bound to W S A D, R F, Z X, Space and the left mouse button, and to a game controller's sticks, right trigger and A; for a joint with a servo one axis action (`action`, default 'move') that moves its target at speed (rad/s or m/s) while its value is held (-1..1). Its actions and bindings are then the scene's data (scene_get / scene_put); controller_input sets its values while the scene runs</summary>
    public sealed class ControllerAdd : Operation
    {
        public string? Action { get; set; }
        public long? Goal { get; set; }
        public long? Joint { get; set; }
        public string? Name { get; set; }
        /// <summary>one of: arm</summary>
        public string? Preset { get; set; }
        public double? Speed { get; set; }
        public ControllerAdd() { }
        public override string OpName => "controller_add";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("action", Action);
            o.Put("goal", Goal);
            o.Put("joint", Joint);
            o.Put("name", Name);
            o.Put("preset", Preset);
            o.Put("speed", Speed);
            return o.End();
        }
    }

    /// <summary><c>controller_input</c>: The values of a controller's actions while the scene runs, held until set again: a vector2 [x, y] (move: x along the floor's x, y away), an axis or a button a number, -1..1 (lift, turn, grip 0..1); the scene's first controller when no id - the UR5e's panel moves its IK goal and the arm follows</summary>
    public sealed class ControllerInput : Operation
    {
        /// <summary>{action: number | [x, y]}</summary>
        public string Values { get; set; }
        public long? Id { get; set; }
        public ControllerInput(string values) { Values = values; }
        public override string OpName => "controller_input";
        public override string ArgsJson()
        {
            var o = new Json();
            o.PutJson("values", Values);
            o.Put("id", Id);
            return o.End();
        }
    }

    /// <summary><c>edit_redo</c>: Redo the step undone last. Answers what it changed, as edit_undo</summary>
    public sealed class EditRedo : Operation
    {
        public EditRedo() { }
        public override string OpName => "edit_redo";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>edit_undo</c>: Undo the last step. Answers what it changed: the objects' ids, whether the world did; undone false: nothing left to undo</summary>
    public sealed class EditUndo : Operation
    {
        public EditUndo() { }
        public override string OpName => "edit_undo";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>force_fire</c>: Fires an impulse force now in the running world, as the «Сработать» button does; a constant force acts on its own</summary>
    public sealed class ForceFire : Operation
    {
        public long Id { get; set; }
        public ForceFire(long id) { Id = id; }
        public override string OpName => "force_fire";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            return o.End();
        }
    }

    /// <summary><c>graph_compile</c>: Export or validate document {nodes,wires} and revision. Ports use names or indices. Only apply:true replaces the graph in Edit. Pass revision to reject stale edits. Code execution requires separate authorization. The editor also accepts a literal ed.graph_compile(document={...}, apply=True) as source, returns python and mechanics, and supports undo.</summary>
    public sealed class GraphCompile : Operation
    {
        public bool? Apply { get; set; }
        /// <summary>{}</summary>
        public string? Document { get; set; }
        public string? Revision { get; set; }
        public string? Source { get; set; }
        public GraphCompile() { }
        public override string OpName => "graph_compile";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("apply", Apply);
            o.PutJson("document", Document);
            o.Put("revision", Revision);
            o.Put("source", Source);
            return o.End();
        }
    }

    /// <summary><c>graph_get</c>: Read nodes, typed ports, sampled wires and errors. The editor also returns physical mounts, overlays, selection, focus and compact view. In the editor use id, side and index to query compatible ports, or python for assembly commands. Use graph_compile for a reversible document.</summary>
    public sealed class GraphGet : Operation
    {
        public long? Id { get; set; }
        public long? Index { get; set; }
        public bool? Python { get; set; }
        /// <summary>one of: in, out</summary>
        public string? Side { get; set; }
        public GraphGet() { }
        public override string OpName => "graph_get";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            o.Put("index", Index);
            o.Put("python", Python);
            o.Put("side", Side);
            return o.End();
        }
    }

    /// <summary><c>ops_list</c>: Look up operations by exact names or families (first word, e.g. assembly). Filters intersect. brief:true returns name, args and kind only. Omit brief for help and JSON Schema. Without filters returns the entire catalog.</summary>
    public sealed class OpsList : Operation
    {
        public bool? Brief { get; set; }
        public string? Families { get; set; }
        public string? Names { get; set; }
        public OpsList() { }
        public override string OpName => "ops_list";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("brief", Brief);
            o.PutJson("families", Families);
            o.PutJson("names", Names);
            return o.End();
        }
    }

    /// <summary><c>relation_list</c>: The scene's links as one list, both ways: each {kind, from, to} - kind is the part and the key of the scene file that write it (object.parent, object.instance, goal.effector, target.camera, target.object, pattern.template, link.a, link.b, bridge.joint, bridge.battery, encoder.against, action.target - with its action -, track.object), from the object that holds it, to the object it names (0: the world). from, to, kind: only those - to gives what refers to an object</summary>
    public sealed class RelationList : Operation
    {
        public long? From { get; set; }
        public string? Kind { get; set; }
        public long? To { get; set; }
        public RelationList() { }
        public override string OpName => "relation_list";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("from", From);
            o.Put("kind", Kind);
            o.Put("to", To);
            return o.End();
        }
    }

    /// <summary><c>robot_command</c>: Commands to the running world, not edits of the scene: a joint's target (its servo, rad or m) or velocity (its velocity motor); a servo's stiffness, damping and effort (N m or N added to its pull) - with them MIT's motor command (q, q', Kp, Kd, tau_ff): stiffness 0 and damping 0 leave the effort alone, a torque; a driver's duty (-1..1), a force's strength (a thruster's throttle), held until commanded again; a body's force and torque ([x, y, z] N, N m, world, at its centre of mass) over the next frame. Stop forgets them (the scene as authored is untouched, no undo step, no journal line). E.g. {commands: {"7": {"target": 0.8}, "23": {"force": [0, 2, 0]}}}</summary>
    public sealed class RobotCommand : Operation
    {
        /// <summary>{}</summary>
        public string Commands { get; set; }
        public RobotCommand(string commands) { Commands = commands; }
        public override string OpName => "robot_command";
        public override string ArgsJson()
        {
            var o = new Json();
            o.PutJson("commands", Commands);
            return o.End();
        }
    }

    /// <summary><c>scene_add</c>: A shape as the toolbar's button adds it: in the air over a free spot, named after its shape; role: a moving body (rigid, with its collider) or a static obstacle (collider), as scene_role gives it; fixed: a rigid body held still in the world; kinematic: one that moves as its velocity and spin say and pushes what it meets, itself pushed by nothing; density: a rigid body's kg/m³ (500 unless given; a light crate 150). A cylinder's axis is its own y; rotation: Euler degrees. anchor: the point it stands on - its centre half its height above it; axis: where its own y looks (up unless given) - a face's point and normal stand it on that face, as the window's magnet «На грань» does, and a joint there takes the same anchor and axis. Position or anchor, rotation or axis</summary>
    public sealed class SceneAdd : Operation
    {
        /// <summary>one of: box, sphere, cylinder, cone, plane</summary>
        public string Shape { get; set; }
        public double[]? Anchor { get; set; }
        public double[]? Axis { get; set; }
        public double? Density { get; set; }
        public bool? Fixed { get; set; }
        public bool? Kinematic { get; set; }
        public string? Name { get; set; }
        public double[]? Position { get; set; }
        /// <summary>one of: rigid, collider</summary>
        public string? Role { get; set; }
        public double[]? Rotation { get; set; }
        public double[]? Size { get; set; }
        public SceneAdd(string shape) { Shape = shape; }
        public override string OpName => "scene_add";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("shape", Shape);
            o.Put("anchor", Anchor);
            o.Put("axis", Axis);
            o.Put("density", Density);
            o.Put("fixed", Fixed);
            o.Put("kinematic", Kinematic);
            o.Put("name", Name);
            o.Put("position", Position);
            o.Put("role", Role);
            o.Put("rotation", Rotation);
            o.Put("size", Size);
            return o.End();
        }
    }

    /// <summary><c>scene_add_camera</c>: A camera at `eye`, looking at `target` (else the scene's centre); kind target: a target camera that always looks there - at object `at` (wherever it goes) or the point</summary>
    public sealed class SceneAddCamera : Operation
    {
        public long? At { get; set; }
        public double[]? Eye { get; set; }
        /// <summary>one of: free, target</summary>
        public string? Kind { get; set; }
        public string? Name { get; set; }
        public double[]? Target { get; set; }
        public SceneAddCamera() { }
        public override string OpName => "scene_add_camera";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("at", At);
            o.Put("eye", Eye);
            o.Put("kind", Kind);
            o.Put("name", Name);
            o.Put("target", Target);
            return o.End();
        }
    }

    /// <summary><c>scene_add_force</c>: A force as the menu adds it: a push along its own +Y axis or a radial burst or pull, once (impulse) or all the time (constant). A force with no body is a field: it acts on the bodies whose centres are within its radius (a new directional one: 1.5 m; 0: every body) alike, whatever they weigh - strength: m/s of velocity for an impulse, m/s^2 of acceleration for a constant one; a new one stands at 'at' or in the scene centre. body: a directional force made that shape's own - its child at its centre of mass (or at 'at'), acting on it alone at the force's own point, so off the centre it turns the body; its strength is N s or N and, unless given, is sized by the body's mass (an impulse: 3 m/s of velocity; a constant one: 12 m/s^2). axis: its own +Y in the world - the way a push goes, the axis a torque turns about (else up; a face's point and its inward normal: a push into the face). space: a body's own force turns with the body (local, as a thruster on it), or keeps the world's way it had at the play (world, as a wind)</summary>
    public sealed class SceneAddForce : Operation
    {
        /// <summary>one of: impulse, constant</summary>
        public string Mode { get; set; }
        /// <summary>one of: directional, radial, torque</summary>
        public string Shape { get; set; }
        public double[]? At { get; set; }
        public double[]? Axis { get; set; }
        public long? Body { get; set; }
        public string? Name { get; set; }
        /// <summary>m</summary>
        public double? Radius { get; set; }
        /// <summary>one of: local, world</summary>
        public string? Space { get; set; }
        public double? Strength { get; set; }
        public SceneAddForce(string mode, string shape) { Mode = mode; Shape = shape; }
        public override string OpName => "scene_add_force";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("mode", Mode);
            o.Put("shape", Shape);
            o.Put("at", At);
            o.Put("axis", Axis);
            o.Put("body", Body);
            o.Put("name", Name);
            o.Put("radius", Radius);
            o.Put("space", Space);
            o.Put("strength", Strength);
            return o.End();
        }
    }

    /// <summary><c>scene_add_light</c>: A light as the menu adds it: the sun high at a slant, a lamp or a spot over `at` (else the scene's centre); with `position` it stands there shining at `target` (else at `at`)</summary>
    public sealed class SceneAddLight : Operation
    {
        /// <summary>one of: sun, point, spot</summary>
        public string Kind { get; set; }
        public double[]? At { get; set; }
        public string? Name { get; set; }
        public double[]? Position { get; set; }
        public double[]? Target { get; set; }
        public SceneAddLight(string kind) { Kind = kind; }
        public override string OpName => "scene_add_light";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("kind", Kind);
            o.Put("at", At);
            o.Put("name", Name);
            o.Put("position", Position);
            o.Put("target", Target);
            return o.End();
        }
    }

    /// <summary><c>scene_array</c>: Each shape becomes the hidden template of a row of copies: count of them (5), a step apart (its width and a gap, along x). The row is an object of its own - its pattern line holds the rest (a grid, a circle, a turn a copy: scene_set); the joints hold: what hangs on them comes along (carried names it)</summary>
    public sealed class SceneArray : Operation
    {
        public long? Count { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public double[]? Step { get; set; }
        public SceneArray() { }
        public override string OpName => "scene_array";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("count", Count);
            o.Put("ids", Ids);
            o.Put("step", Step);
            return o.End();
        }
    }

    /// <summary><c>scene_batch</c>: Several edits as one undo step, all or none. A step named by as - {as: "chassis", op, args} - is referred to as "$chassis" (the id it made) or "$chassis.key" (that key of its answer); "$n" is step n from 0. So one batch builds a whole robot: shapes, then the joints, drives and sensors between them, e.g. [{as: body, op: scene_add, args: {shape: box}}, {as: wheel, op: scene_add, args: {shape: cylinder}}, {op: assembly_joint, args: {a: "$wheel", b: "$body", type: hinge}}]</summary>
    public sealed class SceneBatch : Operation
    {
        /// <summary>[{op: str, args: {}, as?: str}]</summary>
        public string Ops { get; set; }
        public SceneBatch(string ops) { Ops = ops; }
        public override string OpName => "scene_batch";
        public override string ArgsJson()
        {
            var o = new Json();
            o.PutJson("ops", Ops);
            return o.End();
        }
    }

    /// <summary><c>scene_bounds</c>: Measure the authored meshes of explicit entities in metres: local_size, world-axis bounds per entity and their union. No implicit children, no live poses or collider approximation.</summary>
    public sealed class SceneBounds : Operation
    {
        /// <summary>[int, ...]</summary>
        public long[] Ids { get; set; }
        public SceneBounds(long[] ids) { Ids = ids; }
        public override string OpName => "scene_bounds";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>scene_collider</c>: A shape's collider by numbers, apart from what it looks like: the kind; a box's size, a sphere's diameter, a capsule's or a cylinder's diameter and height; its centre (offset) and turn (rotation) on the shape, in the shape's frame. What is not given stays as the collider is now (a fitted one's numbers from the geometry); fitting is off after. What it touches: trigger - a zone that touches nothing and tells what is inside it (sim_state triggers); ignores - the tags (scene_tag) of what it has no contact with. No form given (id alone, trigger, ignores) leaves the collider's form as it is, a fitted one fitted. kind convex_parts - the geometry cut into convex parts, a body that moves or stands (a convex decomposition); mesh - the geometry's own triangles on a body that stands, hollows and all, convex parts on one that moves: hulls - at most so many parts (1..64, 32), concavity - how far a part may stand out into the air, a share of the body's diagonal (0.005..0.5, 0.05); cut at once, hulls_made says how many came</summary>
    public sealed class SceneCollider : Operation
    {
        public long Id { get; set; }
        public double? Concavity { get; set; }
        /// <summary>m</summary>
        public double? Diameter { get; set; }
        /// <summary>m</summary>
        public double? Height { get; set; }
        public long? Hulls { get; set; }
        public string? Ignores { get; set; }
        /// <summary>one of: box, sphere, capsule, cylinder, convex_parts, mesh</summary>
        public string? Kind { get; set; }
        public double[]? Offset { get; set; }
        public double[]? Rotation { get; set; }
        public double[]? Size { get; set; }
        public bool? Trigger { get; set; }
        public SceneCollider(long id) { Id = id; }
        public override string OpName => "scene_collider";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            o.Put("concavity", Concavity);
            o.Put("diameter", Diameter);
            o.Put("height", Height);
            o.Put("hulls", Hulls);
            o.PutJson("ignores", Ignores);
            o.Put("kind", Kind);
            o.Put("offset", Offset);
            o.Put("rotation", Rotation);
            o.Put("size", Size);
            o.Put("trigger", Trigger);
            return o.End();
        }
    }

    /// <summary><c>scene_delete</c>: Objects deleted as Del does: with everything under them, the joints and sensors they hold (scene_remove: one object, its children kept); a joint named goes alone, its links stay; the joints hold: what hangs on them comes along (carried names it)</summary>
    public sealed class SceneDelete : Operation
    {
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public SceneDelete() { }
        public override string OpName => "scene_delete";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>scene_describe</c>: The scene in words: the bodies as a tree of joints with their shapes, masses, roles and drives; sensors and where they look; the batteries - for a person or a language model building by text</summary>
    public sealed class SceneDescribe : Operation
    {
        public SceneDescribe() { }
        public override string OpName => "scene_describe";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>scene_duplicate</c>: Copies a little above the originals (Ctrl+D), or each `by` metres from its original in the world ([0,0,0]: in its place); the copies are the answer; the joints hold: what hangs on them comes along (carried names it)</summary>
    public sealed class SceneDuplicate : Operation
    {
        public double[]? By { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public SceneDuplicate() { }
        public override string OpName => "scene_duplicate";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("by", By);
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>scene_get</c>: One object's block of the scene file: text, and the same read - kind, name, tags, lines (each line as its words, a number as a number); the whole file without an id, and folder - where its relative file paths (models, textures) are found ("": the program's working folder). With line: values - the count words (1) after key on the object's line that starts with the words of line, as scene_set names them (no key: right after the line's own; null: not there)</summary>
    public sealed class SceneGet : Operation
    {
        public long? Count { get; set; }
        public long? Id { get; set; }
        public string? Key { get; set; }
        public string? Line { get; set; }
        public SceneGet() { }
        public override string OpName => "scene_get";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("count", Count);
            o.Put("id", Id);
            o.Put("key", Key);
            o.Put("line", Line);
            return o.End();
        }
    }

    /// <summary><c>scene_group</c>: A group at the centre of the objects, their poses kept in the world (Ctrl+G); the joints hold: what hangs on them comes along (carried names it)</summary>
    public sealed class SceneGroup : Operation
    {
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public SceneGroup() { }
        public override string OpName => "scene_group";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>scene_import</c>: A model's file (OBJ, STL) as a new shape, as «Файл → Импорт…» brings it: named after the file, at its own size - a unit of the file is a metre; a file over 50 units at its largest is read as millimetres and answers scale 0.001 (scene_set shape size, or scene_scale, to change it) -, standing on the floor over a free spot; position puts its centre. A geometry only: its role (scene_role) and collider (scene_collider - convex_parts for any shape that moves) come after. A relative path is from where the program started</summary>
    public sealed class SceneImport : Operation
    {
        public string File { get; set; }
        public string? Name { get; set; }
        public double[]? Position { get; set; }
        public SceneImport(string file) { File = file; }
        public override string OpName => "scene_import";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("file", File);
            o.Put("name", Name);
            o.Put("position", Position);
            return o.End();
        }
    }

    /// <summary><c>scene_list</c>: The objects of the scene: id, kind, name. With kind - only those: a row's kind (entity, group, array, light, camera, joint, battery, driver, sensor, force, wheel, controller, sequence), a sensor's own (encoder, imu, sonar, touch, wrench, effort, stereo), or body - an entity with the rigid role. With tag - only those marked with it (scene_tag); a row says its tags when it has any, and its parent when it hangs under one. With parent - only those right under that object (deep: anywhere under it - a chassis's wheels, their tyres): a robot walked from its root. What a plugin's field of a scene object chooses from</summary>
    public sealed class SceneList : Operation
    {
        public bool? Deep { get; set; }
        public string? Kind { get; set; }
        public long? Parent { get; set; }
        public string? Tag { get; set; }
        public SceneList() { }
        public override string OpName => "scene_list";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("deep", Deep);
            o.Put("kind", Kind);
            o.Put("parent", Parent);
            o.Put("tag", Tag);
            return o.End();
        }
    }

    /// <summary><c>scene_mirror</c>: Mirror images of the objects - copies, a symmetric shape turned to stand as its image - in the plane across `normal` through `point` (none: through the centre of what their joints hang them on at the end - a car's chassis -, else the origin), with their joints seen in the mirror, those to links not copied too: one hub with its shock and wheel makes the other side's. The copies are the answer</summary>
    public sealed class SceneMirror : Operation
    {
        public double[] Normal { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public double[]? Point { get; set; }
        public SceneMirror(double[] normal) { Normal = normal; }
        public override string OpName => "scene_mirror";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("normal", Normal);
            o.Put("ids", Ids);
            o.Put("point", Point);
            return o.End();
        }
    }

    /// <summary><c>scene_move</c>: Objects moved by a step in the world, their angles kept (the gizmo's arrows)</summary>
    public sealed class SceneMove : Operation
    {
        public double[] By { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public SceneMove(double[] by) { By = by; }
        public override string OpName => "scene_move";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("by", By);
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>scene_new</c>: A new scene: the floor and nothing else, the play range 0..10 s (the world's duration)</summary>
    public sealed class SceneNew : Operation
    {
        public SceneNew() { }
        public override string OpName => "scene_new";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>scene_open</c>: A scene file opened (one undo step back to the scene before)</summary>
    public sealed class SceneOpen : Operation
    {
        public string File { get; set; }
        public SceneOpen(string file) { File = file; }
        public override string OpName => "scene_open";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("file", File);
            return o.End();
        }
    }

    /// <summary><c>scene_pack</c>: Every model and picture the scene names by a path outside its folder - an importer's cache, a download, a scratch folder - copied with its materials into models/ beside the scene and named from there: the scene travels and outlives any cache (one undo step; the copies stay). Answers copied: each file's from and to. The scene needs a folder - opened or saved</summary>
    public sealed class ScenePack : Operation
    {
        public ScenePack() { }
        public override string OpName => "scene_pack";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>scene_put</c>: A block of the scene file in: a new object (id 0 or unused), or the one of its id replaced</summary>
    public sealed class ScenePut : Operation
    {
        public string Block { get; set; }
        public ScenePut(string block) { Block = block; }
        public override string OpName => "scene_put";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("block", Block);
            return o.End();
        }
    }

    /// <summary><c>scene_remove</c>: One object out, with its joints; its children keep their place in the world (scene_delete: with everything under it)</summary>
    public sealed class SceneRemove : Operation
    {
        public long Id { get; set; }
        public SceneRemove(long id) { Id = id; }
        public override string OpName => "scene_remove";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            return o.End();
        }
    }

    /// <summary><c>scene_role</c>: A role given to the shapes or taken from them, as the role bar does; no `on`: switched as a click. A body a joint holds keeps its body: taking it is refused while the joint is there</summary>
    public sealed class SceneRole : Operation
    {
        /// <summary>one of: rigid, collider</summary>
        public string Role { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public bool? Independent { get; set; }
        public bool? On { get; set; }
        public SceneRole(string role) { Role = role; }
        public override string OpName => "scene_role";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("role", Role);
            o.Put("ids", Ids);
            o.Put("independent", Independent);
            o.Put("on", On);
            return o.End();
        }
    }

    /// <summary><c>scene_save</c>: The scene saved to a file</summary>
    public sealed class SceneSave : Operation
    {
        public string File { get; set; }
        public SceneSave(string file) { File = file; }
        public override string OpName => "scene_save";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("file", File);
            return o.End();
        }
    }

    /// <summary><c>scene_scale</c>: Objects scaled by factors along their own axes, a group's spacing too (the cubes)</summary>
    public sealed class SceneScale : Operation
    {
        /// <summary>[x,y,z] | number</summary>
        public string By { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public SceneScale(string by) { By = by; }
        public override string OpName => "scene_scale";
        public override string ArgsJson()
        {
            var o = new Json();
            o.PutJson("by", By);
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>scene_set</c>: One 'line key values' of an object's block, as in the scene file (a missing role line is added); the joints hold: what hangs on a body moved, turned or resized comes along (carried names it). line 'name' with one value renames an object of any kind - a shape, a joint, a sensor, a driver -, the name scene_get reads</summary>
    public sealed class SceneSet : Operation
    {
        public long Id { get; set; }
        public string Line { get; set; }
        public string? Key { get; set; }
        /// <summary>[number|str]</summary>
        public string? Values { get; set; }
        public SceneSet(long id, string line) { Id = id; Line = line; }
        public override string OpName => "scene_set";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            o.Put("line", Line);
            o.Put("key", Key);
            o.PutJson("values", Values);
            return o.End();
        }
    }

    /// <summary><c>scene_set_parent</c>: Objects hung under `parent` - 0: the scene's root -, each kept where it stands in the world, as a drag of their rows in the Scene list does: a member of a group, a lamp on a body, a sensor moved to another body or joint. A sensor goes onto a body or a joint, the rest onto an object that is no sensor; nothing under itself or its own child</summary>
    public sealed class SceneSetParent : Operation
    {
        public long Parent { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public SceneSetParent(long parent) { Parent = parent; }
        public override string OpName => "scene_set_parent";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("parent", Parent);
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>scene_show_all</c>: Every hidden object shown again (Alt+H), not the templates of arrays</summary>
    public sealed class SceneShowAll : Operation
    {
        public SceneShowAll() { }
        public override string OpName => "scene_show_all";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>scene_suggest</c>: What a person most likely does next after a shape (id; none: the newest), the likeliest first - each a ready call {op, args} with a note of its rule: body (a shape that does not move yet made a rigid body - half the shapes in the journal became one), then the next shape: step (the last two alike a step apart, the next one on), mirror x|z|xz (through the body it stands on: one leg of a table gives the other three, one wheel the others; a place taken or in the air left out). share: how often the rule's guess, shown first, was the step made on the edit journal. The window shows the first over the new shape with sim_preview's forecast: Tab does it</summary>
    public sealed class SceneSuggest : Operation
    {
        public long? Count { get; set; }
        public long? Id { get; set; }
        public SceneSuggest() { }
        public override string OpName => "scene_suggest";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("count", Count);
            o.Put("id", Id);
            return o.End();
        }
    }

    /// <summary><c>scene_tag</c>: A tag - one word, 'target', 'keep' - put on objects of any kind or taken off them; no `on`: switched. scene_list {tag} finds by it, scene_get says an object's tags. For a plugin or a script to find what it is to act on</summary>
    public sealed class SceneTag : Operation
    {
        public string Tag { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public bool? On { get; set; }
        public SceneTag(string tag) { Tag = tag; }
        public override string OpName => "scene_tag";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("tag", Tag);
            o.Put("ids", Ids);
            o.Put("on", On);
            return o.End();
        }
    }

    /// <summary><c>scene_turn</c>: Objects turned about an axis by degrees around a pivot (no pivot: the last object's centre) - the rings</summary>
    public sealed class SceneTurn : Operation
    {
        /// <summary>x|y|z|[x,y,z]</summary>
        public string Axis { get; set; }
        public double Degrees { get; set; }
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public double[]? Pivot { get; set; }
        public SceneTurn(string axis, double degrees) { Axis = axis; Degrees = degrees; }
        public override string OpName => "scene_turn";
        public override string ArgsJson()
        {
            var o = new Json();
            o.PutJson("axis", Axis);
            o.Put("degrees", Degrees);
            o.Put("ids", Ids);
            o.Put("pivot", Pivot);
            return o.End();
        }
    }

    /// <summary><c>scene_ungroup</c>: The groups dissolved, their members kept where they stand (Ctrl+Shift+G); the joints hold: what hangs on them comes along (carried names it)</summary>
    public sealed class SceneUngroup : Operation
    {
        /// <summary>ids; none: the selection</summary>
        public long[]? Ids { get; set; }
        public SceneUngroup() { }
        public override string OpName => "scene_ungroup";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>schema_get</c>: One kind of block of the scene file as the reader reads it: its lines (parts) - each its first word, what stands between it and its keys (lead), its keys with the form of their values and their unit. What scene_get and scene_set read and write by line and key; the very tables the scene file is read by</summary>
    public sealed class SchemaGet : Operation
    {
        public string Kind { get; set; }
        public SchemaGet(string kind) { Kind = kind; }
        public override string OpName => "schema_get";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("kind", Kind);
            return o.End();
        }
    }

    /// <summary><c>schema_list</c>: The kinds of block the scene file holds - world, physics, entity, group, array, light, force, camera, joint, battery, driver, sensor, wheel, controller, sequence - each with the first words of its lines; schema_get tells one's keys</summary>
    public sealed class SchemaList : Operation
    {
        public SchemaList() { }
        public override string OpName => "schema_list";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>sensor_models</c>: The tables of sensor models (data/sensors/&lt;kind&gt;.csv, a row per model as its datasheet states it) and the fields of each kind's datasheet: key, words, unit, range, the value of a sensor no model gave one</summary>
    public sealed class SensorModels : Operation
    {
        /// <summary>one of: imu, sonar, wrench, lidar, optical_flow, barometer, gnss, current</summary>
        public string? Kind { get; set; }
        public SensorModels() { }
        public override string OpName => "sensor_models";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("kind", Kind);
            return o.End();
        }
    }

    /// <summary><c>sensor_read</c>: What the scene's sensors read now, as the robot reads them (their datasheets' devices): no truth - the input of a controller. The scene must be running or paused</summary>
    public sealed class SensorRead : Operation
    {
        public long[]? Ids { get; set; }
        public SensorRead() { }
        public override string OpName => "sensor_read";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>sensor_spec</c>: A sensor's datasheet: a model's numbers from its table, and numbers given over them (the model's name stays as where they came from; as_model says whether they still are its). Answers the datasheet</summary>
    public sealed class SensorSpec : Operation
    {
        public long Sensor { get; set; }
        public string? Model { get; set; }
        /// <summary>{key: number}</summary>
        public string? Spec { get; set; }
        public SensorSpec(long sensor) { Sensor = sensor; }
        public override string OpName => "sensor_spec";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("sensor", Sensor);
            o.Put("model", Model);
            o.PutJson("spec", Spec);
            return o.End();
        }
    }

    /// <summary><c>sequence_add</c>: A sequence: an animation of objects of the scene, kept apart from them (the first one made, or `active`, is the one that plays)</summary>
    public sealed class SequenceAdd : Operation
    {
        public bool? Active { get; set; }
        public string? Name { get; set; }
        public SequenceAdd() { }
        public override string OpName => "sequence_add";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("active", Active);
            o.Put("name", Name);
            return o.End();
        }
    }

    /// <summary><c>sequence_clear</c>: The objects' tracks removed from the sequence (none named: all of them)</summary>
    public sealed class SequenceClear : Operation
    {
        public long[]? Ids { get; set; }
        public long? Sequence { get; set; }
        public SequenceClear() { }
        public override string OpName => "sequence_clear";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            o.Put("sequence", Sequence);
            return o.End();
        }
    }

    /// <summary><c>sequence_delete_key</c>: The object's key at `time` removed (its last: its track goes); with line (and key): that field's key</summary>
    public sealed class SequenceDeleteKey : Operation
    {
        public long Id { get; set; }
        /// <summary>s</summary>
        public double Time { get; set; }
        public string? Key { get; set; }
        public string? Line { get; set; }
        public long? Sequence { get; set; }
        public SequenceDeleteKey(long id, double time) { Id = id; Time = time; }
        public override string OpName => "sequence_delete_key";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            o.Put("time", Time);
            o.Put("key", Key);
            o.Put("line", Line);
            o.Put("sequence", Sequence);
            return o.End();
        }
    }

    /// <summary><c>sequence_get</c>: The sequences: each one's id, name, whether it is the Sequencer's and whether ▶ plays it, its playhead, length and loop, and its tracks - the object bound (lost: deleted) and its keys (time s, position m and rotation degrees on its parent)</summary>
    public sealed class SequenceGet : Operation
    {
        public long? Sequence { get; set; }
        public SequenceGet() { }
        public override string OpName => "sequence_get";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("sequence", Sequence);
            return o.End();
        }
    }

    /// <summary><c>sequence_key</c>: A key of each object at `time` (the sequence's playhead when none) where it stands now - its place and turn on its parent (one at the same time replaced); no sequence yet: one is made. The Sequencer's K. With line (and key): that field's numbers instead, as scene_set names it - a colour, a light's intensity, a servo's target (line 'drive rx', key target), a motor's duty (line bridge, key duty) - played between keys too; values: the numbers to key instead of the field's own now</summary>
    public sealed class SequenceKey : Operation
    {
        public long[]? Ids { get; set; }
        public string? Interp { get; set; }
        public string? Key { get; set; }
        public string? Line { get; set; }
        public long? Sequence { get; set; }
        /// <summary>s</summary>
        public double? Time { get; set; }
        public string? Values { get; set; }
        public SequenceKey() { }
        public override string OpName => "sequence_key";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            o.Put("interp", Interp);
            o.Put("key", Key);
            o.Put("line", Line);
            o.Put("sequence", Sequence);
            o.Put("time", Time);
            o.PutJson("values", Values);
            return o.End();
        }
    }

    /// <summary><c>sequence_key_set</c>: The object's key at `time` changed: moved to new_time, its place or turn on the parent, how it goes on to the next key (interp: linear, smooth - the cubic through the keys -, step - held), its velocity - the place's slope a smooth key goes through, m/s on the parent; its Bezier handles in the curves, the key ± velocity × a third of the time to the neighbour; given, the key goes on smooth unless interp says else; the bound objects then stand where the sequence has them at its playhead. The Sequencer's curves</summary>
    public sealed class SequenceKeySet : Operation
    {
        public long Id { get; set; }
        /// <summary>s</summary>
        public double Time { get; set; }
        public string? Interp { get; set; }
        /// <summary>s</summary>
        public double? NewTime { get; set; }
        public double[]? Position { get; set; }
        public double[]? Rotation { get; set; }
        public long? Sequence { get; set; }
        public double[]? Velocity { get; set; }
        public SequenceKeySet(long id, double time) { Id = id; Time = time; }
        public override string OpName => "sequence_key_set";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("id", Id);
            o.Put("time", Time);
            o.Put("interp", Interp);
            o.Put("new_time", NewTime);
            o.Put("position", Position);
            o.Put("rotation", Rotation);
            o.Put("sequence", Sequence);
            o.Put("velocity", Velocity);
            return o.End();
        }
    }

    /// <summary><c>sequence_seek</c>: The sequence's playhead at `time`: every object it binds to its pose there (in a line between keys, the shortest turn)</summary>
    public sealed class SequenceSeek : Operation
    {
        /// <summary>s</summary>
        public double Time { get; set; }
        public long? Sequence { get; set; }
        public SequenceSeek(double time) { Time = time; }
        public override string OpName => "sequence_seek";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("time", Time);
            o.Put("sequence", Sequence);
            return o.End();
        }
    }

    /// <summary><c>sequence_set</c>: The sequence's name, its loop (past its last key it starts over), whether it is the Sequencer's (active), whether ▶ plays it when active (play: its bodies led along their tracks; off: shown only, the physics its own), and its speed (its time against the clock's in ▶ and the preview: 0.5 half as fast, 2 twice; 1 as keyed)</summary>
    public sealed class SequenceSet : Operation
    {
        public bool? Active { get; set; }
        public bool? Loop { get; set; }
        public string? Name { get; set; }
        public bool? Play { get; set; }
        public long? Sequence { get; set; }
        public double? Speed { get; set; }
        public SequenceSet() { }
        public override string OpName => "sequence_set";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("active", Active);
            o.Put("loop", Loop);
            o.Put("name", Name);
            o.Put("play", Play);
            o.Put("sequence", Sequence);
            o.Put("speed", Speed);
            return o.End();
        }
    }

    /// <summary><c>sim_contacts</c>: Last substep contacts, optionally touching ids or between ids and other in either order. 0 is the floor. Reports points, depth in m and normal force in N or null. Verification only.</summary>
    public sealed class SimContacts : Operation
    {
        /// <summary>[int, ...]</summary>
        public long[]? Ids { get; set; }
        /// <summary>[int, ...]</summary>
        public long[]? Other { get; set; }
        public SimContacts() { }
        public override string OpName => "sim_contacts";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            o.Put("other", Other);
            return o.End();
        }
    }

    /// <summary><c>sim_impulse</c>: Apply one physical world-space impulse in N s to an already built dynamic rigid body addressed by scene entity id. Optional point is in world metres; omitted point applies at the centre of mass. Wakes a sleeping body; adds momentum without teleporting, resetting velocity or editing the graph. Available while playing or paused after sim_step(0). Missing or fixed bodies and malformed or nonfinite commands are refused. Returns only acceptance, not the body's pose or velocity: this is external actuation, not a sensor observation.</summary>
    public sealed class SimImpulse : Operation
    {
        /// <summary>positive scene entity id</summary>
        public long Body { get; set; }
        /// <summary>[x,y,z] N s</summary>
        public double[] Impulse { get; set; }
        /// <summary>[x,y,z] world metres</summary>
        public double[]? Point { get; set; }
        public SimImpulse(long body, double[] impulse) { Body = body; Impulse = impulse; }
        public override string OpName => "sim_impulse";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("body", Body);
            o.Put("impulse", Impulse);
            o.Put("point", Point);
            return o.End();
        }
    }

    /// <summary><c>sim_measure</c>: The plots' channels measured now (the physics engine's truth, for checks): scene - energy of motion, rotation and height, momentum, angular momentum, the deepest contact; objects - each body by entity id: mass, centre, height, velocity, energy, spin, sleep, contact force; group - several bodies as one; joints - each freedom's coordinate (0: the pose the joint was made in), a servo's target, the drive's effort; goals - an IK goal's miss (mm) and turn miss (°). Each channel: id ("&lt;id&gt;/&lt;quantity&gt;"), value, unit, name (the quantity's); names: the asked objects' names by id</summary>
    public sealed class SimMeasure : Operation
    {
        public long[]? Goals { get; set; }
        public long[]? Group { get; set; }
        public long[]? Joints { get; set; }
        public long[]? Objects { get; set; }
        public bool? Scene { get; set; }
        public SimMeasure() { }
        public override string OpName => "sim_measure";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("goals", Goals);
            o.Put("group", Group);
            o.Put("joints", Joints);
            o.Put("objects", Objects);
            o.Put("scene", Scene);
            return o.End();
        }
    }

    /// <summary><c>sim_preview</c>: What Play would do in its first seconds, the scene untouched: a copy of it, the core's edits of ops made on the copy first (a guess of scene_suggest: what would a body made of this shape do?), a world of its own stepped as Play steps it, and the path each body of ids takes (none: every body that moves) - its place from time 0 every 1/20 s, in paths by id. A forecast: the window draws it under the next-step hint</summary>
    public sealed class SimPreview : Operation
    {
        public long[]? Ids { get; set; }
        /// <summary>[{op, args}]</summary>
        public string? Ops { get; set; }
        /// <summary>number (1, up to 5)</summary>
        public double? Time { get; set; }
        public SimPreview() { }
        public override string OpName => "sim_preview";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            o.PutJson("ops", Ops);
            o.Put("time", Time);
            return o.End();
        }
    }

    /// <summary><c>sim_state</c>: The live state: time and frame, every body's pose (position of its frame, rotation: Euler degrees [x, y, z], the turn R = Ry Rx Rz - as the scene file), velocity and spin (asleep: at rest, put to sleep; fixed: a static body; kinematic: one led by its own velocity or by a sequence), every joint's coordinates, main angle or travel, its drive's effort (N m or N) and a DC motor's current and power, every sensor's reading as the robot reads it (its datasheet's device: an IMU's accel and gyro, a sonar's distance, an encoder's count, a wrench's force and torque, a pad's force) with its probe's truth beside it, which entities touch (contacts: a, b - 0 the floor -, points, normal force N, deepest overlap m), what the world could not build (notes); frame_timing: the last 120 frames' mean wall ms in posted commands, the wait for the plugins' on_tick (controllers_ms), the step and the snapshot, and the window's painting - its frames a second, one frame's ms and the renderer, a GPU or llvmpipe (the scene runs slower than the wall clock when they pass frame_dt_ms). ids: only those bodies' poses and velocities (shapes) - no joints, sensors or contacts, a cheap read each frame. The physics engine's truth, for checks - not a robot's sensors</summary>
    public sealed class SimState : Operation
    {
        public long[]? Ids { get; set; }
        public SimState() { }
        public override string OpName => "sim_state";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("ids", Ids);
            return o.End();
        }
    }

    /// <summary><c>sim_step</c>: Step N frames (1/60 s each) on pause and answer the live state, as sim_state gives it (frames 0: the scene built as play builds it, its state at time 0); state false: only the time, the frame and the frames stepped - for a client that steps often and reads what it needs by sensor_read or sim_measure; until {body, point, radius (0.3 m)}: it stops as soon as the body stands nearer the point than radius, frames the most it waits (6000: 100 s) - reached says whether it did</summary>
    public sealed class SimStep : Operation
    {
        public long? Frames { get; set; }
        /// <summary>bool (true)</summary>
        public bool? State { get; set; }
        /// <summary>{body: int, point: [x,y,z], radius?: m (0.3)}</summary>
        public string? Until { get; set; }
        public SimStep() { }
        public override string OpName => "sim_step";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("frames", Frames);
            o.Put("state", State);
            o.PutJson("until", Until);
            return o.End();
        }
    }

    /// <summary><c>sim_stop</c>: Stop: the scene as it was before play</summary>
    public sealed class SimStop : Operation
    {
        public SimStop() { }
        public override string OpName => "sim_stop";
        public override string ArgsJson()
        {
            var o = new Json();
            return o.End();
        }
    }

    /// <summary><c>world_get</c>: The world's 'world' and 'physics' lines of the scene file: text, and engines - the physics engines built in, the first the one a scene that names none runs on (physics line, key engine); gpu_engines - those this build can run on the graphics card (physics line, key gpu); plugins - the plugins of the added folders the scene runs with (line plugins). With line (world, physics): values - the count words (1) after key on that line, as scene_get reads an object's (null: not there)</summary>
    public sealed class WorldGet : Operation
    {
        public long? Count { get; set; }
        public string? Key { get; set; }
        public string? Line { get; set; }
        public WorldGet() { }
        public override string OpName => "world_get";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("count", Count);
            o.Put("key", Key);
            o.Put("line", Line);
            return o.End();
        }
    }

    /// <summary><c>world_set</c>: The world's 'world' and 'physics' lines, as world_get gives them (gravity, box, the play range's end 'duration' in s - 0: none -, the take's start 'record_from' in s, before it, physics engine; a missing physics line: defaults) - or one 'line key values' of them, as scene_set sets an object's: line physics, key substeps. Line plugins, no key: values - the whole list of the added folders' plugins the scene runs with (the window starts those and the ones whose components its objects carry, no other); none - the line goes</summary>
    public sealed class WorldSet : Operation
    {
        public string? Key { get; set; }
        public string? Line { get; set; }
        public string? Text { get; set; }
        /// <summary>[number|str]</summary>
        public string? Values { get; set; }
        public WorldSet() { }
        public override string OpName => "world_set";
        public override string ArgsJson()
        {
            var o = new Json();
            o.Put("key", Key);
            o.Put("line", Line);
            o.Put("text", Text);
            o.PutJson("values", Values);
            return o.End();
        }
    }
}
