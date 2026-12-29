// Written by tools/gen_bindings.py from the core's ops_list - do not edit; run it again when an operation changes.
// Level 2 of the bindings (docs/contracts/bindings.md): a class per operation of the core; Scene.run sends it.
package kinetica;

/** The core's operations, one class each; Scene.run sends them. */
public final class Ops {
    private Ops() {}

    /** An operation with its arguments. */
    public interface Operation {
        /** Its name in ops_list. */
        String opName();
        /** Its arguments as the JSON object ke_call takes. */
        String argsJson();
    }

    /** <code>assembly_actuator</code>: Join two shapes with a motor in one step: a hinge (rotary) or a slider (linear) along a world axis, put where they meet (anchor: else the middle of the face they touch by), with a servo tuned to what it carries - it holds the pose it is made in, drooping a degree at most, critically damped. Then assembly_drive target turns or slides it. Geometry alone becomes a body (the note says) */
    public static final class AssemblyActuator implements Operation {
        public long a;
        public double[] anchor;
        public double[] axis;
        public Long b;
        /** one of: rotary, linear */
        public String kind;
        public String name;
        public AssemblyActuator(long a) { this.a = a; }
        public AssemblyActuator anchor(double... v) { this.anchor = v; return this; }
        public AssemblyActuator axis(double... v) { this.axis = v; return this; }
        public AssemblyActuator b(long v) { this.b = v; return this; }
        public AssemblyActuator kind(String v) { this.kind = v; return this; }
        public AssemblyActuator name(String v) { this.name = v; return this; }
        @Override public String opName() { return "assembly_actuator"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("a", a);
            o.put("anchor", anchor);
            o.put("axis", axis);
            o.put("b", b);
            o.put("kind", kind);
            o.put("name", name);
            return o.end();
        }
    }

    /** <code>assembly_add</code>: An assembly put into the scene in one step: by its name (assembly_list), a file, or text - blocks of the scene file as scene_get gives them, with ids of their own (unused ones are given: whatever refers to whatever inside keeps doing so) - so a whole robot of shapes, joints, drives, sensors and a controller is one call. Under a group of its name standing at position (none: the origin) - the group moves and turns it whole. Answers the group's id and each id of the text with the one it got. overrides: its parts changed as it goes in, each a scene_set by the part's name - {name: "Батарея 1", line: cells, key: parallel, values: [2]} - so a ready robot takes another battery, motor or panel in the same call */
    public static final class AssemblyAdd implements Operation {
        public String file;
        public String name;
        /** [{name: str, line: str, key?: str, values?: []}] */
        public String overrides;
        public double[] position;
        public String text;
        public AssemblyAdd() {}
        public AssemblyAdd file(String v) { this.file = v; return this; }
        public AssemblyAdd name(String v) { this.name = v; return this; }
        public AssemblyAdd overrides(String v) { this.overrides = v; return this; }
        public AssemblyAdd position(double... v) { this.position = v; return this; }
        public AssemblyAdd text(String v) { this.text = v; return this; }
        @Override public String opName() { return "assembly_add"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("file", file);
            o.put("name", name);
            o.put("overrides", overrides, true);
            o.put("position", position);
            o.put("text", text);
            return o.end();
        }
    }

    /** <code>assembly_attach</code>: A new link against a face of the target, joined to it at the face's centre (the magnet's click): shaped as the target, a body of its own - default density, friction and collider, nothing of what the target is made of. axis: 0 and 1 across the face, 2 along its normal (a wheel); the answer gives the joint's axis in the world. Answers id (the new link, as entity) and joint */
    public static final class AssemblyAttach implements Operation {
        /** one of: +x, -x, +y, -y, +z, -z */
        public String face;
        public long target;
        /** one of: 0, 1, 2 */
        public Long axis;
        /** one of: hinge, weld, slider, ball, cylinder, universal, planar */
        public String joint;
        public String name;
        public double[] size;
        public AssemblyAttach(String face, long target) { this.face = face; this.target = target; }
        public AssemblyAttach axis(long v) { this.axis = v; return this; }
        public AssemblyAttach joint(String v) { this.joint = v; return this; }
        public AssemblyAttach name(String v) { this.name = v; return this; }
        public AssemblyAttach size(double... v) { this.size = v; return this; }
        @Override public String opName() { return "assembly_attach"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("face", face);
            o.put("target", target);
            o.put("axis", axis);
            o.put("joint", joint);
            o.put("name", name);
            o.put("size", size);
            return o.end();
        }
    }

    /** <code>assembly_camera</code>: A stereo camera with a body of its own, as one is bought: the housing (model: an OBJ or STL made in the mount's frame - +x out of the lenses, +y along the baseline, lenses on its mid-line, metres; none: a box about the lenses) and the stereo sensor its child on the lenses' axis, 1 mm before its front. On a face of a shape: its back on the face, looking out, welded to the shape when that moves. Free: fixed at position, looking at look_at, its baseline level. Answers the housing's, the sensor's and the weld's ids. housed false: the eyes alone - a sensor with a pose, free in the world or the child of the shape, no housing and no weld (housing 0). kind camera: one lens, no depth (baseline unused) - the same camera, placed the same way */
    public static final class AssemblyCamera implements Operation {
        /** m (0.10) */
        public Double baseline;
        /** one of: +x, -x, +y, -y, +z, -z */
        public String face;
        /** degrees (65) */
        public Double fov;
        /** px (240; a camera 360) */
        public Double height;
        /** bool (true) */
        public Boolean housed;
        /** one of: stereo, camera */
        public String kind;
        public double[] lookAt;
        public String model;
        public String name;
        public double[] normal;
        public double[] point;
        public double[] position;
        public Long target;
        /** px (320; a camera 640) */
        public Double width;
        public AssemblyCamera() {}
        public AssemblyCamera baseline(double v) { this.baseline = v; return this; }
        public AssemblyCamera face(String v) { this.face = v; return this; }
        public AssemblyCamera fov(double v) { this.fov = v; return this; }
        public AssemblyCamera height(double v) { this.height = v; return this; }
        public AssemblyCamera housed(boolean v) { this.housed = v; return this; }
        public AssemblyCamera kind(String v) { this.kind = v; return this; }
        public AssemblyCamera lookAt(double... v) { this.lookAt = v; return this; }
        public AssemblyCamera model(String v) { this.model = v; return this; }
        public AssemblyCamera name(String v) { this.name = v; return this; }
        public AssemblyCamera normal(double... v) { this.normal = v; return this; }
        public AssemblyCamera point(double... v) { this.point = v; return this; }
        public AssemblyCamera position(double... v) { this.position = v; return this; }
        public AssemblyCamera target(long v) { this.target = v; return this; }
        public AssemblyCamera width(double v) { this.width = v; return this; }
        @Override public String opName() { return "assembly_camera"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("baseline", baseline);
            o.put("face", face);
            o.put("fov", fov);
            o.put("height", height);
            o.put("housed", housed);
            o.put("kind", kind);
            o.put("look_at", lookAt);
            o.put("model", model);
            o.put("name", name);
            o.put("normal", normal);
            o.put("point", point);
            o.put("position", position);
            o.put("target", target);
            o.put("width", width);
            return o.end();
        }
    }

    /** <code>assembly_can_reach</code>: Inverse kinematics as a question, nothing moved: whether the effector's frame can reach a point with a turn (as assembly_reach takes them), the errors left, the manipulability (zero at a singularity) and each limited joint's room to its nearest limit, the least of them tightest_room (m or rad) */
    public static final class AssemblyCanReach implements Operation {
        public long effector;
        public double[] position;
        /** [[3],[3],[3]] */
        public String basis;
        public double[] quaternion;
        public AssemblyCanReach(long effector, double[] position) { this.effector = effector; this.position = position; }
        public AssemblyCanReach basis(String v) { this.basis = v; return this; }
        public AssemblyCanReach quaternion(double... v) { this.quaternion = v; return this; }
        @Override public String opName() { return "assembly_can_reach"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("effector", effector);
            o.put("position", position);
            o.put("basis", basis, true);
            o.put("quaternion", quaternion);
            return o.end();
        }
    }

    /** <code>assembly_check</code>: The mechanism checked before it plays (the scene untouched): a joint whose links are not where it holds them (a locked freedom off zero: its coordinate, mm or degrees), a joint with a link gone, bodies of a mechanism whose bounding boxes cross by more than 5 mm. Answers clean (nothing found; the answer's own ok only says the check ran) and problems: kind (joint_apart, joint_link, overlap, joint_weak, mass_ratio, no_collider, wheel_axis, mesh_missing), id, with (the other body), text; a joint_apart also dof (tx..rz) and off (m or rad), its coordinate as a number; an overlap off (m), how deep; a joint_weak (a driven turn whose most torque - the servo's limit, a DC motor's stall K U / R - is below the weight past it at its worst lever; not said when a model past it has no mass of its own) dof, off (N m, the torque it needs) and most (N m, what it gives); a mass_ratio (a joint whose links' masses differ over 20 000 times: from about 40 000 the light one is thrown about) with (the light link) and off (the ratio); a no_collider: a free body (no joint holds it) with no collider - it falls through everything; a wheel_axis: a hinge turning its one round link (a cylinder shape or collider, held by no other joint - a wheel, not a column) more than 10° off that link's own axis - with (the wheel), off (rad); a mesh_missing: a model file that cannot be read - a box of its size stands in for it */
    public static final class AssemblyCheck implements Operation {
        public AssemblyCheck() {}
        @Override public String opName() { return "assembly_check"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>assembly_connect</code>: Joints among the shapes at once, one step: each pair that touches (pattern touching) or each to the next in the order given (chain: the first is the base, each hangs on the one before) - each as assembly_joint makes it with no place given: where the two meet, of `type` (hinge). Pairs joined already are left. The joints are the answer */
    public static final class AssemblyConnect implements Operation {
        /** ids; none: the selection */
        public long[] ids;
        public Boolean independent;
        /** one of: touching, chain */
        public String pattern;
        /** one of: hinge, weld, slider, ball, cylinder, universal, planar, shock */
        public String type;
        public AssemblyConnect() {}
        public AssemblyConnect ids(long... v) { this.ids = v; return this; }
        public AssemblyConnect independent(boolean v) { this.independent = v; return this; }
        public AssemblyConnect pattern(String v) { this.pattern = v; return this; }
        public AssemblyConnect type(String v) { this.type = v; return this; }
        @Override public String opName() { return "assembly_connect"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            o.put("independent", independent);
            o.put("pattern", pattern);
            o.put("type", type);
            return o.end();
        }
    }

    /** <code>assembly_describe</code>: An assembly studied before one's own is built - how a ready car, arm or stand is made: its bodies as a tree of joints with shapes, masses and roles, the drives, motors, sensors and batteries, in words as scene_describe gives the scene (by its name, assembly_list, or a file); nothing is put into the scene */
    public static final class AssemblyDescribe implements Operation {
        public String file;
        public String name;
        public AssemblyDescribe() {}
        public AssemblyDescribe file(String v) { this.file = v; return this; }
        public AssemblyDescribe name(String v) { this.name = v; return this; }
        @Override public String opName() { return "assembly_describe"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("file", file);
            o.put("name", name);
            return o.end();
        }
    }

    /** <code>assembly_drive</code>: A drive on a joint's freedom (none: its main one - a hinge's turn, a slider's travel), its output a generalised force the robot's own code puts on the joint: servo (stiffness > 0, damping, target, velocity, force), velocity motor (velocity, force) or DC motor (voltage, resistance, constant, ratio - its gearbox, motor turns per turn of the joint: torque and back EMF times ratio; a driver feeds it: assembly_power); a turn in rad and N m, a travel in m and N. The kind: as given, else as the fields given say (stiffness or target: servo; voltage, resistance or constant or ratio: DC motor), else the drive's own. Fields not given keep their values; the answer gives the drive as it now stands; joints: several at once, in the same step of a running scene (a gripper's fingers) */
    public static final class AssemblyDrive implements Operation {
        /** number (N m/A) */
        public Double constant;
        /** number (N m s/rad or N s/m) */
        public Double damping;
        /** one of: tx, ty, tz, rx, ry, rz */
        public String dof;
        /** number (N m or N) */
        public Double force;
        public Long joint;
        public long[] joints;
        /** one of: servo, velocity, dcmotor */
        public String kind;
        public Boolean on;
        /** number (motor turns per joint turn; 1) */
        public Double ratio;
        /** number (ohm) */
        public Double resistance;
        /** number (N m/rad or N/m) */
        public Double stiffness;
        /** number (rad or m) */
        public Double target;
        /** number (rad/s or m/s) */
        public Double velocity;
        /** number (V) */
        public Double voltage;
        public AssemblyDrive() {}
        public AssemblyDrive constant(double v) { this.constant = v; return this; }
        public AssemblyDrive damping(double v) { this.damping = v; return this; }
        public AssemblyDrive dof(String v) { this.dof = v; return this; }
        public AssemblyDrive force(double v) { this.force = v; return this; }
        public AssemblyDrive joint(long v) { this.joint = v; return this; }
        public AssemblyDrive joints(long... v) { this.joints = v; return this; }
        public AssemblyDrive kind(String v) { this.kind = v; return this; }
        public AssemblyDrive on(boolean v) { this.on = v; return this; }
        public AssemblyDrive ratio(double v) { this.ratio = v; return this; }
        public AssemblyDrive resistance(double v) { this.resistance = v; return this; }
        public AssemblyDrive stiffness(double v) { this.stiffness = v; return this; }
        public AssemblyDrive target(double v) { this.target = v; return this; }
        public AssemblyDrive velocity(double v) { this.velocity = v; return this; }
        public AssemblyDrive voltage(double v) { this.voltage = v; return this; }
        @Override public String opName() { return "assembly_drive"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("constant", constant);
            o.put("damping", damping);
            o.put("dof", dof);
            o.put("force", force);
            o.put("joint", joint);
            o.put("joints", joints);
            o.put("kind", kind);
            o.put("on", on);
            o.put("ratio", ratio);
            o.put("resistance", resistance);
            o.put("stiffness", stiffness);
            o.put("target", target);
            o.put("velocity", velocity);
            o.put("voltage", voltage);
            return o.end();
        }
    }

    /** <code>assembly_encoder</code>: An incremental encoder on the joint's main freedom. A line gives four quadrature counts. reference explicitly supplies the calibrated joint coordinate at count zero, in rad or m; omitting it leaves absolute position unreferenced. No automatic homing or true-pose lookup. */
    public static final class AssemblyEncoder implements Operation {
        public long joint;
        public Long lines;
        public String name;
        public Double reference;
        public AssemblyEncoder(long joint) { this.joint = joint; }
        public AssemblyEncoder lines(long v) { this.lines = v; return this; }
        public AssemblyEncoder name(String v) { this.name = v; return this; }
        public AssemblyEncoder reference(double v) { this.reference = v; return this; }
        @Override public String opName() { return "assembly_encoder"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("joint", joint);
            o.put("lines", lines);
            o.put("name", name);
            o.put("reference", reference);
            return o.end();
        }
    }

    /** <code>assembly_goal</code>: A goal for an effector: a see-through cube around it, at its pose; moving or turning the cube drives the effector there by inverse kinematics, the chain's servos following (a window's gizmo moves it while the scene plays); on a moving body with no joints (a drone, a cart) the cube is what its own controller - a plugin's component - leads it to */
    public static final class AssemblyGoal implements Operation {
        public long effector;
        public AssemblyGoal(long effector) { this.effector = effector; }
        @Override public String opName() { return "assembly_goal"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("effector", effector);
            return o.end();
        }
    }

    /** <code>assembly_goal_pose</code>: A goal put at a pose at once: a position (world metres) and a turn - Euler degrees, or a quaternion; what is left out stays. While the scene plays the arm leads its effector there in a straight line (a controller's linear move) and its servos hold it - a script's way to try the arm's IK and how it settles; a goal walking a path leaves it. Answers the goal's position and turn */
    public static final class AssemblyGoalPose implements Operation {
        public long goal;
        public double[] position;
        public double[] quaternion;
        /** [rx,ry,rz] degrees */
        public double[] turn;
        public AssemblyGoalPose(long goal) { this.goal = goal; }
        public AssemblyGoalPose position(double... v) { this.position = v; return this; }
        public AssemblyGoalPose quaternion(double... v) { this.quaternion = v; return this; }
        public AssemblyGoalPose turn(double... v) { this.turn = v; return this; }
        @Override public String opName() { return "assembly_goal_pose"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("goal", goal);
            o.put("position", position);
            o.put("quaternion", quaternion);
            o.put("turn", turn);
            return o.end();
        }
    }

    /** <code>assembly_grip</code>: A gripper closed (close: true, the default) or opened: each finger - a slider on the effector of the IK goal given (or of the effector itself) - slides to its far end with its drive capped at force N (default 2), so it stops on what it meets and presses with that force; opening, back to its near end with open_force (default 40); travel: to that many metres from open, capped at force (a wheel's step). All the fingers in one step */
    public static final class AssemblyGrip implements Operation {
        public long goal;
        public Boolean close;
        public Double force;
        public Double openForce;
        public Double travel;
        public AssemblyGrip(long goal) { this.goal = goal; }
        public AssemblyGrip close(boolean v) { this.close = v; return this; }
        public AssemblyGrip force(double v) { this.force = v; return this; }
        public AssemblyGrip openForce(double v) { this.openForce = v; return this; }
        public AssemblyGrip travel(double v) { this.travel = v; return this; }
        @Override public String opName() { return "assembly_grip"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("goal", goal);
            o.put("close", close);
            o.put("force", force);
            o.put("open_force", openForce);
            o.put("travel", travel);
            return o.end();
        }
    }

    /** <code>assembly_joint</code>: A joint between two shapes (b 0: the world) at a world point along a world direction - none given, where the two meet, about the likeliest of three axes (jointAxes: the faces' normal and the two along them; a slider or a shock along the weight, a round part on its own axis, never coaxial with a hinge next in the chain) - the answer's axes lists them, the likeliest first; the answer says both (a shock: a slider whose own spring (its line spring: stiffness, damping, rest - no servo) carries a weight at 4 Hz, damping ratio 0.5, its rest set short by its sag so the weight stands where it was made from Play on - a's when b is fixed or the world, else the heavier one's shared by its shocks, the earlier ones set to the new share unless changed by hand). A shape that is geometry only becomes a body - a, the moving link, rigid; b, what it hangs on, rigid, and fixed when the joint starts a mechanism (neither joined yet), free when it adds to one - since a joint holds bodies; the answer's note says which. A rope or a spring ties point anchor of a to point to of b instead, turning freely at both: a rope holds them at most length apart (none: as far as they are), slack nearer; a spring pulls them to length at rest with stiffness N/m and damping N s/m (none: a's weight hangs on it at 1.5 Hz, damping ratio 0.1) */
    public static final class AssemblyJoint implements Operation {
        public long a;
        public long b;
        public double[] anchor;
        public double[] axis;
        /** number (N s/m) */
        public Double damping;
        public Boolean independent;
        /** number (m) */
        public Double length;
        public String name;
        /** number (N/m) */
        public Double stiffness;
        public double[] to;
        /** one of: hinge, weld, slider, ball, cylinder, universal, planar, shock, rope, spring */
        public String type;
        public AssemblyJoint(long a, long b) { this.a = a; this.b = b; }
        public AssemblyJoint anchor(double... v) { this.anchor = v; return this; }
        public AssemblyJoint axis(double... v) { this.axis = v; return this; }
        public AssemblyJoint damping(double v) { this.damping = v; return this; }
        public AssemblyJoint independent(boolean v) { this.independent = v; return this; }
        public AssemblyJoint length(double v) { this.length = v; return this; }
        public AssemblyJoint name(String v) { this.name = v; return this; }
        public AssemblyJoint stiffness(double v) { this.stiffness = v; return this; }
        public AssemblyJoint to(double... v) { this.to = v; return this; }
        public AssemblyJoint type(String v) { this.type = v; return this; }
        @Override public String opName() { return "assembly_joint"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("a", a);
            o.put("b", b);
            o.put("anchor", anchor);
            o.put("axis", axis);
            o.put("damping", damping);
            o.put("independent", independent);
            o.put("length", length);
            o.put("name", name);
            o.put("stiffness", stiffness);
            o.put("to", to);
            o.put("type", type);
            return o.end();
        }
    }

    /** <code>assembly_list</code>: The assemblies (сборки) - parts of scenes kept as scene files, a car, a gripper, a stand: the program's own and the user's (assembly_save), each its name and file */
    public static final class AssemblyList implements Operation {
        public AssemblyList() {}
        @Override public String opName() { return "assembly_list"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>assembly_path</code>: A goal's trajectory: from where the goal stands through the points (world metres) at a speed, while the scene plays - from the start, or from the moment it is set; held at the end, or round again (loop). Each point may have a turn: between two points the goal turns by slerp in step with its travel; smooth: a camera's flight - a centripetal Catmull-Rom spline through the points at constant speed, the turns by SQUAD. The arm follows by inverse kinematics every frame. A new path starts where the last one ends, or at start (turned start_turn): a way re-planned on the walk from where the goal is now (sim_state's goals); no points: the goal stays there. Answers its length and how long it takes */
    public static final class AssemblyPath implements Operation {
        public long goal;
        /** [[x,y,z], ...] */
        public String points;
        /** bool (its front, +x, turned level along the way at every point and at the start - a vehicle's heading) */
        public Boolean faceTravel;
        public Boolean loop;
        /** [[w,x,y,z], ...] */
        public String quaternions;
        public Boolean smooth;
        /** m/s */
        public Double speed;
        public double[] start;
        public double[] startQuaternion;
        /** [rx,ry,rz] degrees */
        public double[] startTurn;
        /** m a radian (a turn walked as so much length) */
        public Double turnLength;
        /** [[rx,ry,rz] degrees, ...] */
        public String turns;
        public AssemblyPath(long goal, String points) { this.goal = goal; this.points = points; }
        public AssemblyPath faceTravel(boolean v) { this.faceTravel = v; return this; }
        public AssemblyPath loop(boolean v) { this.loop = v; return this; }
        public AssemblyPath quaternions(String v) { this.quaternions = v; return this; }
        public AssemblyPath smooth(boolean v) { this.smooth = v; return this; }
        public AssemblyPath speed(double v) { this.speed = v; return this; }
        public AssemblyPath start(double... v) { this.start = v; return this; }
        public AssemblyPath startQuaternion(double... v) { this.startQuaternion = v; return this; }
        public AssemblyPath startTurn(double... v) { this.startTurn = v; return this; }
        public AssemblyPath turnLength(double v) { this.turnLength = v; return this; }
        public AssemblyPath turns(String v) { this.turns = v; return this; }
        @Override public String opName() { return "assembly_path"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("goal", goal);
            o.put("points", points, true);
            o.put("face_travel", faceTravel);
            o.put("loop", loop);
            o.put("quaternions", quaternions, true);
            o.put("smooth", smooth);
            o.put("speed", speed);
            o.put("start", start);
            o.put("start_quaternion", startQuaternion);
            o.put("start_turn", startTurn);
            o.put("turn_length", turnLength);
            o.put("turns", turns, true);
            return o.end();
        }
    }

    /** <code>assembly_power</code>: Power a DC motor with a driver at duty 0. Default: first battery or a new 3S pack. Pass battery for an existing pack or new_battery=true for a separate one. Returns id and battery. */
    public static final class AssemblyPower implements Operation {
        public long joint;
        public Long battery;
        public Boolean newBattery;
        public AssemblyPower(long joint) { this.joint = joint; }
        public AssemblyPower battery(long v) { this.battery = v; return this; }
        public AssemblyPower newBattery(boolean v) { this.newBattery = v; return this; }
        @Override public String opName() { return "assembly_power"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("joint", joint);
            o.put("battery", battery);
            o.put("new_battery", newBattery);
            return o.end();
        }
    }

    /** <code>assembly_preset</code>: Put a ready link (assembly_presets) at a place: wheels, a hinge about the normal, a slider... */
    public static final class AssemblyPreset implements Operation {
        public String preset;
        public long target;
        /** one of: 0, 1, 2 */
        public Long axis;
        /** one of: +x, -x, +y, -y, +z, -z */
        public String face;
        public Boolean flip;
        public Boolean mirror;
        public double[] normal;
        public double[] point;
        public AssemblyPreset(String preset, long target) { this.preset = preset; this.target = target; }
        public AssemblyPreset axis(long v) { this.axis = v; return this; }
        public AssemblyPreset face(String v) { this.face = v; return this; }
        public AssemblyPreset flip(boolean v) { this.flip = v; return this; }
        public AssemblyPreset mirror(boolean v) { this.mirror = v; return this; }
        public AssemblyPreset normal(double... v) { this.normal = v; return this; }
        public AssemblyPreset point(double... v) { this.point = v; return this; }
        @Override public String opName() { return "assembly_preset"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("preset", preset);
            o.put("target", target);
            o.put("axis", axis);
            o.put("face", face);
            o.put("flip", flip);
            o.put("mirror", mirror);
            o.put("normal", normal);
            o.put("point", point);
            return o.end();
        }
    }

    /** <code>assembly_presets</code>: The ready links in the pie menu's order (clockwise from the top): word, name */
    public static final class AssemblyPresets implements Operation {
        public AssemblyPresets() {}
        @Override public String opName() { return "assembly_presets"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>assembly_reach</code>: Inverse kinematics: the effector's frame to a point with a turn (quaternion, or basis - a rotation matrix by rows; none: the point only), the chain from the body it hangs from solved by damped least squares; the coordinates become the targets of the chain's servos (set: pose - the links posed there at once, the servos holding it). Answers whether it reached, the errors left, the coordinates, the joints with no servo */
    public static final class AssemblyReach implements Operation {
        public long effector;
        public double[] position;
        /** [[3],[3],[3]] */
        public String basis;
        public double[] quaternion;
        /** one of: targets, pose */
        public String set;
        public AssemblyReach(long effector, double[] position) { this.effector = effector; this.position = position; }
        public AssemblyReach basis(String v) { this.basis = v; return this; }
        public AssemblyReach quaternion(double... v) { this.quaternion = v; return this; }
        public AssemblyReach set(String v) { this.set = v; return this; }
        @Override public String opName() { return "assembly_reach"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("effector", effector);
            o.put("position", position);
            o.put("basis", basis, true);
            o.put("quaternion", quaternion);
            o.put("set", set);
            return o.end();
        }
    }

    /** <code>assembly_save</code>: The objects ids with all under them and what belongs to them - joints between them, their sensors, drivers and batteries, the controllers that drive only them - kept as the user's assembly of this name (a scene file standing about the origin on the floor). Answers its file */
    public static final class AssemblySave implements Operation {
        public String name;
        public long[] ids;
        public AssemblySave(String name) { this.name = name; }
        public AssemblySave ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "assembly_save"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("name", name);
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>assembly_sensor</code>: A sensor put on a thing, no shape of its own: on a face of a shape a sonar looks out of it (x along the normal), an IMU lies flat on it (z out; no face: on top), a touch pad reads the contacts' normal force through it, a stereo camera looks out of it (its two lenses across the face; sensor_frame takes its pair), a camera too with one lens (a picture, no depth), a lidar sends its pattern of rays out of it - a beam, a ring, a sphere, a narrow grid, by its spec's rays_h, fov_h_deg, rays_v, fov_v_deg (its ring level on a side face), an optical_flow looks out of it at the surface sliding by (on the bottom: how fast the floor goes past, rad/s - times the height, the speed), a barometer reads the air's pressure of its height, a gnss its fix - position, velocity, lat, lon, alt (both with no face: on top); on a joint a wrench reads the force and torque it passes to its link, an effort its drive's force along a freedom (the truth: no device measures it so), a current its DC motor's winding current through a current sensor's datasheet (A; the torque is the motor's K N times it) */
    public static final class AssemblySensor implements Operation {
        /** one of: imu, sonar, touch, stereo, camera, lidar, optical_flow, barometer, gnss, wrench, effort, current */
        public String kind;
        /** one of: tx, ty, tz, rx, ry, rz */
        public String dof;
        /** one of: +x, -x, +y, -y, +z, -z */
        public String face;
        public Long joint;
        /** str (a row of its table, sensor_models; none: the table's first) */
        public String model;
        public double[] normal;
        public double[] point;
        /** {key: number, name?: str} over it */
        public String spec;
        public Long target;
        public AssemblySensor(String kind) { this.kind = kind; }
        public AssemblySensor dof(String v) { this.dof = v; return this; }
        public AssemblySensor face(String v) { this.face = v; return this; }
        public AssemblySensor joint(long v) { this.joint = v; return this; }
        public AssemblySensor model(String v) { this.model = v; return this; }
        public AssemblySensor normal(double... v) { this.normal = v; return this; }
        public AssemblySensor point(double... v) { this.point = v; return this; }
        public AssemblySensor spec(String v) { this.spec = v; return this; }
        public AssemblySensor target(long v) { this.target = v; return this; }
        @Override public String opName() { return "assembly_sensor"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("kind", kind);
            o.put("dof", dof);
            o.put("face", face);
            o.put("joint", joint);
            o.put("model", model);
            o.put("normal", normal);
            o.put("point", point);
            o.put("spec", spec, true);
            o.put("target", target);
            return o.end();
        }
    }

    /** <code>assembly_snap</code>: Where a link of `size` goes against a face of the target (a face, or the one nearest a world point) */
    public static final class AssemblySnap implements Operation {
        public long target;
        /** one of: +x, -x, +y, -y, +z, -z */
        public String face;
        public double[] normal;
        public double[] point;
        public double[] size;
        public AssemblySnap(long target) { this.target = target; }
        public AssemblySnap face(String v) { this.face = v; return this; }
        public AssemblySnap normal(double... v) { this.normal = v; return this; }
        public AssemblySnap point(double... v) { this.point = v; return this; }
        public AssemblySnap size(double... v) { this.size = v; return this; }
        @Override public String opName() { return "assembly_snap"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("target", target);
            o.put("face", face);
            o.put("normal", normal);
            o.put("point", point);
            o.put("size", size);
            return o.end();
        }
    }

    /** <code>assembly_suggest</code>: The ready link a click most likely means at a place (a face, or point + normal of the polygon hit) */
    public static final class AssemblySuggest implements Operation {
        public long target;
        /** one of: +x, -x, +y, -y, +z, -z */
        public String face;
        public double[] normal;
        public double[] point;
        public AssemblySuggest(long target) { this.target = target; }
        public AssemblySuggest face(String v) { this.face = v; return this; }
        public AssemblySuggest normal(double... v) { this.normal = v; return this; }
        public AssemblySuggest point(double... v) { this.point = v; return this; }
        @Override public String opName() { return "assembly_suggest"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("target", target);
            o.put("face", face);
            o.put("normal", normal);
            o.put("point", point);
            return o.end();
        }
    }

    /** <code>assembly_wheel</code>: A wheel module at a side of a body (forward +x, left -z of its own frame): a shock absorber, a motor wheel whose positive duty drives forward, an encoder counting forward as positive, a driver at duty 0 on the battery */
    public static final class AssemblyWheel implements Operation {
        /** one of: front_left, front_right, rear_left, rear_right, left, right */
        public String side;
        public long target;
        public Long battery;
        /** lines (0: none) */
        public Double encoder;
        /** one of: bodies, point */
        public String model;
        public Boolean power;
        /** m (0.002 to 5; none: from the body) */
        public Double radius;
        /** number (C_rr of a point wheel) */
        public Double rolling;
        public Boolean suspension;
        public AssemblyWheel(String side, long target) { this.side = side; this.target = target; }
        public AssemblyWheel battery(long v) { this.battery = v; return this; }
        public AssemblyWheel encoder(double v) { this.encoder = v; return this; }
        public AssemblyWheel model(String v) { this.model = v; return this; }
        public AssemblyWheel power(boolean v) { this.power = v; return this; }
        public AssemblyWheel radius(double v) { this.radius = v; return this; }
        public AssemblyWheel rolling(double v) { this.rolling = v; return this; }
        public AssemblyWheel suspension(boolean v) { this.suspension = v; return this; }
        @Override public String opName() { return "assembly_wheel"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("side", side);
            o.put("target", target);
            o.put("battery", battery);
            o.put("encoder", encoder);
            o.put("model", model);
            o.put("power", power);
            o.put("radius", radius);
            o.put("rolling", rolling);
            o.put("suspension", suspension);
            return o.end();
        }
    }

    /** <code>camera_aim</code>: A target camera: it always looks at object `at` (wherever the running world takes it) or at `point`, or (neither) at where it looks now; free: true - a free camera again, looking where it looked */
    public static final class CameraAim implements Operation {
        public long camera;
        public Long at;
        public Boolean free;
        public double[] point;
        public CameraAim(long camera) { this.camera = camera; }
        public CameraAim at(long v) { this.at = v; return this; }
        public CameraAim free(boolean v) { this.free = v; return this; }
        public CameraAim point(double... v) { this.point = v; return this; }
        @Override public String opName() { return "camera_aim"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("camera", camera);
            o.put("at", at);
            o.put("free", free);
            o.put("point", point);
            return o.end();
        }
    }

    /** <code>component_list</code>: Every plugin component in the scene (of one type: <plugin>.<component>): its object and values; an instance of a shape is a row too, with its master's values */
    public static final class ComponentList implements Operation {
        public String type;
        public ComponentList() {}
        public ComponentList type(String v) { this.type = v; return this; }
        @Override public String opName() { return "component_list"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("type", type);
            return o.end();
        }
    }

    /** <code>component_remove</code>: A plugin's component taken off an object */
    public static final class ComponentRemove implements Operation {
        public long id;
        public String type;
        public ComponentRemove(long id, String type) { this.id = id; this.type = type; }
        @Override public String opName() { return "component_remove"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            o.put("type", type);
            return o.end();
        }
    }

    /** <code>component_set</code>: A plugin's component on an object of any kind - a shape, a joint, a light - added if it has none, with these values (a number, [x, y, z], a flag, a word); the plugin's schema says what they mean and draws its card. One undo step */
    public static final class ComponentSet implements Operation {
        public long id;
        public String type;
        /** {} */
        public String values;
        public ComponentSet(long id, String type) { this.id = id; this.type = type; }
        public ComponentSet values(String v) { this.values = v; return this; }
        @Override public String opName() { return "component_set"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            o.put("type", type);
            o.put("values", values, true);
            return o.end();
        }
    }

    /** <code>controller_add</code>: A named empty controller (add actions and bindings with scene_set), or a controller for an arm's IK goal (preset 'arm') actions move (across the floor), lift, turn and - when the goal's effector has fingers - grip, bound to W S A D, R F, Z X, Space and the left mouse button, and to a game controller's sticks, right trigger and A; for a joint with a servo one axis action (`action`, default 'move') that moves its target at speed (rad/s or m/s) while its value is held (-1..1). Its actions and bindings are then the scene's data (scene_get / scene_put); controller_input sets its values while the scene runs */
    public static final class ControllerAdd implements Operation {
        public String action;
        public Long goal;
        public Long joint;
        public String name;
        /** one of: arm */
        public String preset;
        public Double speed;
        public ControllerAdd() {}
        public ControllerAdd action(String v) { this.action = v; return this; }
        public ControllerAdd goal(long v) { this.goal = v; return this; }
        public ControllerAdd joint(long v) { this.joint = v; return this; }
        public ControllerAdd name(String v) { this.name = v; return this; }
        public ControllerAdd preset(String v) { this.preset = v; return this; }
        public ControllerAdd speed(double v) { this.speed = v; return this; }
        @Override public String opName() { return "controller_add"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("action", action);
            o.put("goal", goal);
            o.put("joint", joint);
            o.put("name", name);
            o.put("preset", preset);
            o.put("speed", speed);
            return o.end();
        }
    }

    /** <code>controller_input</code>: The values of a controller's actions while the scene runs, held until set again: a vector2 [x, y] (move: x along the floor's x, y away), an axis or a button a number, -1..1 (lift, turn, grip 0..1); the scene's first controller when no id - the UR5e's panel moves its IK goal and the arm follows */
    public static final class ControllerInput implements Operation {
        /** {action: number | [x, y]} */
        public String values;
        public Long id;
        public ControllerInput(String values) { this.values = values; }
        public ControllerInput id(long v) { this.id = v; return this; }
        @Override public String opName() { return "controller_input"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("values", values, true);
            o.put("id", id);
            return o.end();
        }
    }

    /** <code>edit_redo</code>: Redo the step undone last. Answers what it changed, as edit_undo */
    public static final class EditRedo implements Operation {
        public EditRedo() {}
        @Override public String opName() { return "edit_redo"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>edit_undo</code>: Undo the last step. Answers what it changed: the objects' ids, whether the world did; undone false: nothing left to undo */
    public static final class EditUndo implements Operation {
        public EditUndo() {}
        @Override public String opName() { return "edit_undo"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>force_fire</code>: Fires an impulse force now in the running world, as the «Сработать» button does; a constant force acts on its own */
    public static final class ForceFire implements Operation {
        public long id;
        public ForceFire(long id) { this.id = id; }
        @Override public String opName() { return "force_fire"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            return o.end();
        }
    }

    /** <code>graph_compile</code>: Export or validate document {nodes,wires} and revision. Ports use names or indices. Only apply:true replaces the graph in Edit. Pass revision to reject stale edits. Code execution requires separate authorization. The editor also accepts a literal ed.graph_compile(document={...}, apply=True) as source, returns python and mechanics, and supports undo. */
    public static final class GraphCompile implements Operation {
        public Boolean apply;
        /** {} */
        public String document;
        public String revision;
        public String source;
        public GraphCompile() {}
        public GraphCompile apply(boolean v) { this.apply = v; return this; }
        public GraphCompile document(String v) { this.document = v; return this; }
        public GraphCompile revision(String v) { this.revision = v; return this; }
        public GraphCompile source(String v) { this.source = v; return this; }
        @Override public String opName() { return "graph_compile"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("apply", apply);
            o.put("document", document, true);
            o.put("revision", revision);
            o.put("source", source);
            return o.end();
        }
    }

    /** <code>graph_get</code>: Read nodes, typed ports, sampled wires and errors. The editor also returns physical mounts, overlays, selection, focus and compact view. In the editor use id, side and index to query compatible ports, or python for assembly commands. Use graph_compile for a reversible document. */
    public static final class GraphGet implements Operation {
        public Long id;
        public Long index;
        public Boolean python;
        /** one of: in, out */
        public String side;
        public GraphGet() {}
        public GraphGet id(long v) { this.id = v; return this; }
        public GraphGet index(long v) { this.index = v; return this; }
        public GraphGet python(boolean v) { this.python = v; return this; }
        public GraphGet side(String v) { this.side = v; return this; }
        @Override public String opName() { return "graph_get"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            o.put("index", index);
            o.put("python", python);
            o.put("side", side);
            return o.end();
        }
    }

    /** <code>ops_list</code>: Look up operations by exact names or families (first word, e.g. assembly). Filters intersect. brief:true returns name, args and kind only. Omit brief for help and JSON Schema. Without filters returns the entire catalog. */
    public static final class OpsList implements Operation {
        public Boolean brief;
        public String families;
        public String names;
        public OpsList() {}
        public OpsList brief(boolean v) { this.brief = v; return this; }
        public OpsList families(String v) { this.families = v; return this; }
        public OpsList names(String v) { this.names = v; return this; }
        @Override public String opName() { return "ops_list"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("brief", brief);
            o.put("families", families, true);
            o.put("names", names, true);
            return o.end();
        }
    }

    /** <code>relation_list</code>: The scene's links as one list, both ways: each {kind, from, to} - kind is the part and the key of the scene file that write it (object.parent, object.instance, goal.effector, target.camera, target.object, pattern.template, link.a, link.b, bridge.joint, bridge.battery, encoder.against, action.target - with its action -, track.object), from the object that holds it, to the object it names (0: the world). from, to, kind: only those - to gives what refers to an object */
    public static final class RelationList implements Operation {
        public Long from;
        public String kind;
        public Long to;
        public RelationList() {}
        public RelationList from(long v) { this.from = v; return this; }
        public RelationList kind(String v) { this.kind = v; return this; }
        public RelationList to(long v) { this.to = v; return this; }
        @Override public String opName() { return "relation_list"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("from", from);
            o.put("kind", kind);
            o.put("to", to);
            return o.end();
        }
    }

    /** <code>robot_command</code>: Commands to the running world, not edits of the scene: a joint's target (its servo, rad or m) or velocity (its velocity motor); a servo's stiffness, damping and effort (N m or N added to its pull) - with them MIT's motor command (q, q', Kp, Kd, tau_ff): stiffness 0 and damping 0 leave the effort alone, a torque; a driver's duty (-1..1), a force's strength (a thruster's throttle), held until commanded again; a body's force and torque ([x, y, z] N, N m, world, at its centre of mass) over the next frame. Stop forgets them (the scene as authored is untouched, no undo step, no journal line). E.g. {commands: {"7": {"target": 0.8}, "23": {"force": [0, 2, 0]}}} */
    public static final class RobotCommand implements Operation {
        /** {} */
        public String commands;
        public RobotCommand(String commands) { this.commands = commands; }
        @Override public String opName() { return "robot_command"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("commands", commands, true);
            return o.end();
        }
    }

    /** <code>scene_add</code>: A shape as the toolbar's button adds it: in the air over a free spot, named after its shape; role: a moving body (rigid, with its collider) or a static obstacle (collider), as scene_role gives it; fixed: a rigid body held still in the world; kinematic: one that moves as its velocity and spin say and pushes what it meets, itself pushed by nothing; density: a rigid body's kg/m³ (500 unless given; a light crate 150). A cylinder's axis is its own y; rotation: Euler degrees. anchor: the point it stands on - its centre half its height above it; axis: where its own y looks (up unless given) - a face's point and normal stand it on that face, as the window's magnet «На грань» does, and a joint there takes the same anchor and axis. Position or anchor, rotation or axis */
    public static final class SceneAdd implements Operation {
        /** one of: box, sphere, cylinder, cone, plane */
        public String shape;
        public double[] anchor;
        public double[] axis;
        public Double density;
        public Boolean fixed;
        public Boolean kinematic;
        public String name;
        public double[] position;
        /** one of: rigid, collider */
        public String role;
        public double[] rotation;
        public double[] size;
        public SceneAdd(String shape) { this.shape = shape; }
        public SceneAdd anchor(double... v) { this.anchor = v; return this; }
        public SceneAdd axis(double... v) { this.axis = v; return this; }
        public SceneAdd density(double v) { this.density = v; return this; }
        public SceneAdd fixed(boolean v) { this.fixed = v; return this; }
        public SceneAdd kinematic(boolean v) { this.kinematic = v; return this; }
        public SceneAdd name(String v) { this.name = v; return this; }
        public SceneAdd position(double... v) { this.position = v; return this; }
        public SceneAdd role(String v) { this.role = v; return this; }
        public SceneAdd rotation(double... v) { this.rotation = v; return this; }
        public SceneAdd size(double... v) { this.size = v; return this; }
        @Override public String opName() { return "scene_add"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("shape", shape);
            o.put("anchor", anchor);
            o.put("axis", axis);
            o.put("density", density);
            o.put("fixed", fixed);
            o.put("kinematic", kinematic);
            o.put("name", name);
            o.put("position", position);
            o.put("role", role);
            o.put("rotation", rotation);
            o.put("size", size);
            return o.end();
        }
    }

    /** <code>scene_add_camera</code>: A camera at `eye`, looking at `target` (else the scene's centre); kind target: a target camera that always looks there - at object `at` (wherever it goes) or the point */
    public static final class SceneAddCamera implements Operation {
        public Long at;
        public double[] eye;
        /** one of: free, target */
        public String kind;
        public String name;
        public double[] target;
        public SceneAddCamera() {}
        public SceneAddCamera at(long v) { this.at = v; return this; }
        public SceneAddCamera eye(double... v) { this.eye = v; return this; }
        public SceneAddCamera kind(String v) { this.kind = v; return this; }
        public SceneAddCamera name(String v) { this.name = v; return this; }
        public SceneAddCamera target(double... v) { this.target = v; return this; }
        @Override public String opName() { return "scene_add_camera"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("at", at);
            o.put("eye", eye);
            o.put("kind", kind);
            o.put("name", name);
            o.put("target", target);
            return o.end();
        }
    }

    /** <code>scene_add_force</code>: A force as the menu adds it: a push along its own +Y axis or a radial burst or pull, once (impulse) or all the time (constant). A force with no body is a field: it acts on the bodies whose centres are within its radius (a new directional one: 1.5 m; 0: every body) alike, whatever they weigh - strength: m/s of velocity for an impulse, m/s^2 of acceleration for a constant one; a new one stands at 'at' or in the scene centre. body: a directional force made that shape's own - its child at its centre of mass (or at 'at'), acting on it alone at the force's own point, so off the centre it turns the body; its strength is N s or N and, unless given, is sized by the body's mass (an impulse: 3 m/s of velocity; a constant one: 12 m/s^2). axis: its own +Y in the world - the way a push goes, the axis a torque turns about (else up; a face's point and its inward normal: a push into the face). space: a body's own force turns with the body (local, as a thruster on it), or keeps the world's way it had at the play (world, as a wind) */
    public static final class SceneAddForce implements Operation {
        /** one of: impulse, constant */
        public String mode;
        /** one of: directional, radial, torque */
        public String shape;
        public double[] at;
        public double[] axis;
        public Long body;
        public String name;
        /** m */
        public Double radius;
        /** one of: local, world */
        public String space;
        public Double strength;
        public SceneAddForce(String mode, String shape) { this.mode = mode; this.shape = shape; }
        public SceneAddForce at(double... v) { this.at = v; return this; }
        public SceneAddForce axis(double... v) { this.axis = v; return this; }
        public SceneAddForce body(long v) { this.body = v; return this; }
        public SceneAddForce name(String v) { this.name = v; return this; }
        public SceneAddForce radius(double v) { this.radius = v; return this; }
        public SceneAddForce space(String v) { this.space = v; return this; }
        public SceneAddForce strength(double v) { this.strength = v; return this; }
        @Override public String opName() { return "scene_add_force"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("mode", mode);
            o.put("shape", shape);
            o.put("at", at);
            o.put("axis", axis);
            o.put("body", body);
            o.put("name", name);
            o.put("radius", radius);
            o.put("space", space);
            o.put("strength", strength);
            return o.end();
        }
    }

    /** <code>scene_add_light</code>: A light as the menu adds it: the sun high at a slant, a lamp or a spot over `at` (else the scene's centre); with `position` it stands there shining at `target` (else at `at`) */
    public static final class SceneAddLight implements Operation {
        /** one of: sun, point, spot */
        public String kind;
        public double[] at;
        public String name;
        public double[] position;
        public double[] target;
        public SceneAddLight(String kind) { this.kind = kind; }
        public SceneAddLight at(double... v) { this.at = v; return this; }
        public SceneAddLight name(String v) { this.name = v; return this; }
        public SceneAddLight position(double... v) { this.position = v; return this; }
        public SceneAddLight target(double... v) { this.target = v; return this; }
        @Override public String opName() { return "scene_add_light"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("kind", kind);
            o.put("at", at);
            o.put("name", name);
            o.put("position", position);
            o.put("target", target);
            return o.end();
        }
    }

    /** <code>scene_array</code>: Each shape becomes the hidden template of a row of copies: count of them (5), a step apart (its width and a gap, along x). The row is an object of its own - its pattern line holds the rest (a grid, a circle, a turn a copy: scene_set); the joints hold: what hangs on them comes along (carried names it) */
    public static final class SceneArray implements Operation {
        public Long count;
        /** ids; none: the selection */
        public long[] ids;
        public double[] step;
        public SceneArray() {}
        public SceneArray count(long v) { this.count = v; return this; }
        public SceneArray ids(long... v) { this.ids = v; return this; }
        public SceneArray step(double... v) { this.step = v; return this; }
        @Override public String opName() { return "scene_array"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("count", count);
            o.put("ids", ids);
            o.put("step", step);
            return o.end();
        }
    }

    /** <code>scene_batch</code>: Several edits as one undo step, all or none. A step named by as - {as: "chassis", op, args} - is referred to as "$chassis" (the id it made) or "$chassis.key" (that key of its answer); "$n" is step n from 0. So one batch builds a whole robot: shapes, then the joints, drives and sensors between them, e.g. [{as: body, op: scene_add, args: {shape: box}}, {as: wheel, op: scene_add, args: {shape: cylinder}}, {op: assembly_joint, args: {a: "$wheel", b: "$body", type: hinge}}] */
    public static final class SceneBatch implements Operation {
        /** [{op: str, args: {}, as?: str}] */
        public String ops;
        public SceneBatch(String ops) { this.ops = ops; }
        @Override public String opName() { return "scene_batch"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ops", ops, true);
            return o.end();
        }
    }

    /** <code>scene_bounds</code>: Measure the authored meshes of explicit entities in metres: local_size, world-axis bounds per entity and their union. No implicit children, no live poses or collider approximation. */
    public static final class SceneBounds implements Operation {
        /** [int, ...] */
        public long[] ids;
        public SceneBounds(long[] ids) { this.ids = ids; }
        @Override public String opName() { return "scene_bounds"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>scene_collider</code>: A shape's collider by numbers, apart from what it looks like: the kind; a box's size, a sphere's diameter, a capsule's or a cylinder's diameter and height; its centre (offset) and turn (rotation) on the shape, in the shape's frame. What is not given stays as the collider is now (a fitted one's numbers from the geometry); fitting is off after. What it touches: trigger - a zone that touches nothing and tells what is inside it (sim_state triggers); ignores - the tags (scene_tag) of what it has no contact with. No form given (id alone, trigger, ignores) leaves the collider's form as it is, a fitted one fitted. kind convex_parts - the geometry cut into convex parts, a body that moves or stands (a convex decomposition); mesh - the geometry's own triangles on a body that stands, hollows and all, convex parts on one that moves: hulls - at most so many parts (1..64, 32), concavity - how far a part may stand out into the air, a share of the body's diagonal (0.005..0.5, 0.05); cut at once, hulls_made says how many came */
    public static final class SceneCollider implements Operation {
        public long id;
        public Double concavity;
        /** m */
        public Double diameter;
        /** m */
        public Double height;
        public Long hulls;
        public String ignores;
        /** one of: box, sphere, capsule, cylinder, convex_parts, mesh */
        public String kind;
        public double[] offset;
        public double[] rotation;
        public double[] size;
        public Boolean trigger;
        public SceneCollider(long id) { this.id = id; }
        public SceneCollider concavity(double v) { this.concavity = v; return this; }
        public SceneCollider diameter(double v) { this.diameter = v; return this; }
        public SceneCollider height(double v) { this.height = v; return this; }
        public SceneCollider hulls(long v) { this.hulls = v; return this; }
        public SceneCollider ignores(String v) { this.ignores = v; return this; }
        public SceneCollider kind(String v) { this.kind = v; return this; }
        public SceneCollider offset(double... v) { this.offset = v; return this; }
        public SceneCollider rotation(double... v) { this.rotation = v; return this; }
        public SceneCollider size(double... v) { this.size = v; return this; }
        public SceneCollider trigger(boolean v) { this.trigger = v; return this; }
        @Override public String opName() { return "scene_collider"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            o.put("concavity", concavity);
            o.put("diameter", diameter);
            o.put("height", height);
            o.put("hulls", hulls);
            o.put("ignores", ignores, true);
            o.put("kind", kind);
            o.put("offset", offset);
            o.put("rotation", rotation);
            o.put("size", size);
            o.put("trigger", trigger);
            return o.end();
        }
    }

    /** <code>scene_delete</code>: Objects deleted as Del does: with everything under them, the joints and sensors they hold (scene_remove: one object, its children kept); a joint named goes alone, its links stay; the joints hold: what hangs on them comes along (carried names it) */
    public static final class SceneDelete implements Operation {
        /** ids; none: the selection */
        public long[] ids;
        public SceneDelete() {}
        public SceneDelete ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "scene_delete"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>scene_describe</code>: The scene in words: the bodies as a tree of joints with their shapes, masses, roles and drives; sensors and where they look; the batteries - for a person or a language model building by text */
    public static final class SceneDescribe implements Operation {
        public SceneDescribe() {}
        @Override public String opName() { return "scene_describe"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>scene_duplicate</code>: Copies a little above the originals (Ctrl+D), or each `by` metres from its original in the world ([0,0,0]: in its place); the copies are the answer; the joints hold: what hangs on them comes along (carried names it) */
    public static final class SceneDuplicate implements Operation {
        public double[] by;
        /** ids; none: the selection */
        public long[] ids;
        public SceneDuplicate() {}
        public SceneDuplicate by(double... v) { this.by = v; return this; }
        public SceneDuplicate ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "scene_duplicate"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("by", by);
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>scene_get</code>: One object's block of the scene file: text, and the same read - kind, name, tags, lines (each line as its words, a number as a number); the whole file without an id, and folder - where its relative file paths (models, textures) are found ("": the program's working folder). With line: values - the count words (1) after key on the object's line that starts with the words of line, as scene_set names them (no key: right after the line's own; null: not there) */
    public static final class SceneGet implements Operation {
        public Long count;
        public Long id;
        public String key;
        public String line;
        public SceneGet() {}
        public SceneGet count(long v) { this.count = v; return this; }
        public SceneGet id(long v) { this.id = v; return this; }
        public SceneGet key(String v) { this.key = v; return this; }
        public SceneGet line(String v) { this.line = v; return this; }
        @Override public String opName() { return "scene_get"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("count", count);
            o.put("id", id);
            o.put("key", key);
            o.put("line", line);
            return o.end();
        }
    }

    /** <code>scene_group</code>: A group at the centre of the objects, their poses kept in the world (Ctrl+G); the joints hold: what hangs on them comes along (carried names it) */
    public static final class SceneGroup implements Operation {
        /** ids; none: the selection */
        public long[] ids;
        public SceneGroup() {}
        public SceneGroup ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "scene_group"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>scene_import</code>: A model's file (OBJ, STL) as a new shape, as «Файл → Импорт…» brings it: named after the file, at its own size - a unit of the file is a metre; a file over 50 units at its largest is read as millimetres and answers scale 0.001 (scene_set shape size, or scene_scale, to change it) -, standing on the floor over a free spot; position puts its centre. A geometry only: its role (scene_role) and collider (scene_collider - convex_parts for any shape that moves) come after. A relative path is from where the program started */
    public static final class SceneImport implements Operation {
        public String file;
        public String name;
        public double[] position;
        public SceneImport(String file) { this.file = file; }
        public SceneImport name(String v) { this.name = v; return this; }
        public SceneImport position(double... v) { this.position = v; return this; }
        @Override public String opName() { return "scene_import"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("file", file);
            o.put("name", name);
            o.put("position", position);
            return o.end();
        }
    }

    /** <code>scene_list</code>: The objects of the scene: id, kind, name. With kind - only those: a row's kind (entity, group, array, light, camera, joint, battery, driver, sensor, force, wheel, controller, sequence), a sensor's own (encoder, imu, sonar, touch, wrench, effort, stereo), or body - an entity with the rigid role. With tag - only those marked with it (scene_tag); a row says its tags when it has any, and its parent when it hangs under one. With parent - only those right under that object (deep: anywhere under it - a chassis's wheels, their tyres): a robot walked from its root. What a plugin's field of a scene object chooses from */
    public static final class SceneList implements Operation {
        public Boolean deep;
        public String kind;
        public Long parent;
        public String tag;
        public SceneList() {}
        public SceneList deep(boolean v) { this.deep = v; return this; }
        public SceneList kind(String v) { this.kind = v; return this; }
        public SceneList parent(long v) { this.parent = v; return this; }
        public SceneList tag(String v) { this.tag = v; return this; }
        @Override public String opName() { return "scene_list"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("deep", deep);
            o.put("kind", kind);
            o.put("parent", parent);
            o.put("tag", tag);
            return o.end();
        }
    }

    /** <code>scene_mirror</code>: Mirror images of the objects - copies, a symmetric shape turned to stand as its image - in the plane across `normal` through `point` (none: through the centre of what their joints hang them on at the end - a car's chassis -, else the origin), with their joints seen in the mirror, those to links not copied too: one hub with its shock and wheel makes the other side's. The copies are the answer */
    public static final class SceneMirror implements Operation {
        public double[] normal;
        /** ids; none: the selection */
        public long[] ids;
        public double[] point;
        public SceneMirror(double[] normal) { this.normal = normal; }
        public SceneMirror ids(long... v) { this.ids = v; return this; }
        public SceneMirror point(double... v) { this.point = v; return this; }
        @Override public String opName() { return "scene_mirror"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("normal", normal);
            o.put("ids", ids);
            o.put("point", point);
            return o.end();
        }
    }

    /** <code>scene_move</code>: Objects moved by a step in the world, their angles kept (the gizmo's arrows) */
    public static final class SceneMove implements Operation {
        public double[] by;
        /** ids; none: the selection */
        public long[] ids;
        public SceneMove(double[] by) { this.by = by; }
        public SceneMove ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "scene_move"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("by", by);
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>scene_new</code>: A new scene: the floor and nothing else, the play range 0..10 s (the world's duration) */
    public static final class SceneNew implements Operation {
        public SceneNew() {}
        @Override public String opName() { return "scene_new"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>scene_open</code>: A scene file opened (one undo step back to the scene before) */
    public static final class SceneOpen implements Operation {
        public String file;
        public SceneOpen(String file) { this.file = file; }
        @Override public String opName() { return "scene_open"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("file", file);
            return o.end();
        }
    }

    /** <code>scene_pack</code>: Every model and picture the scene names by a path outside its folder - an importer's cache, a download, a scratch folder - copied with its materials into models/ beside the scene and named from there: the scene travels and outlives any cache (one undo step; the copies stay). Answers copied: each file's from and to. The scene needs a folder - opened or saved */
    public static final class ScenePack implements Operation {
        public ScenePack() {}
        @Override public String opName() { return "scene_pack"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>scene_put</code>: A block of the scene file in: a new object (id 0 or unused), or the one of its id replaced */
    public static final class ScenePut implements Operation {
        public String block;
        public ScenePut(String block) { this.block = block; }
        @Override public String opName() { return "scene_put"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("block", block);
            return o.end();
        }
    }

    /** <code>scene_remove</code>: One object out, with its joints; its children keep their place in the world (scene_delete: with everything under it) */
    public static final class SceneRemove implements Operation {
        public long id;
        public SceneRemove(long id) { this.id = id; }
        @Override public String opName() { return "scene_remove"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            return o.end();
        }
    }

    /** <code>scene_role</code>: A role given to the shapes or taken from them, as the role bar does; no `on`: switched as a click. A body a joint holds keeps its body: taking it is refused while the joint is there */
    public static final class SceneRole implements Operation {
        /** one of: rigid, collider */
        public String role;
        /** ids; none: the selection */
        public long[] ids;
        public Boolean independent;
        public Boolean on;
        public SceneRole(String role) { this.role = role; }
        public SceneRole ids(long... v) { this.ids = v; return this; }
        public SceneRole independent(boolean v) { this.independent = v; return this; }
        public SceneRole on(boolean v) { this.on = v; return this; }
        @Override public String opName() { return "scene_role"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("role", role);
            o.put("ids", ids);
            o.put("independent", independent);
            o.put("on", on);
            return o.end();
        }
    }

    /** <code>scene_save</code>: The scene saved to a file */
    public static final class SceneSave implements Operation {
        public String file;
        public SceneSave(String file) { this.file = file; }
        @Override public String opName() { return "scene_save"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("file", file);
            return o.end();
        }
    }

    /** <code>scene_scale</code>: Objects scaled by factors along their own axes, a group's spacing too (the cubes) */
    public static final class SceneScale implements Operation {
        /** [x,y,z] | number */
        public String by;
        /** ids; none: the selection */
        public long[] ids;
        public SceneScale(String by) { this.by = by; }
        public SceneScale ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "scene_scale"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("by", by, true);
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>scene_set</code>: One 'line key values' of an object's block, as in the scene file (a missing role line is added); the joints hold: what hangs on a body moved, turned or resized comes along (carried names it). line 'name' with one value renames an object of any kind - a shape, a joint, a sensor, a driver -, the name scene_get reads */
    public static final class SceneSet implements Operation {
        public long id;
        public String line;
        public String key;
        /** [number|str] */
        public String values;
        public SceneSet(long id, String line) { this.id = id; this.line = line; }
        public SceneSet key(String v) { this.key = v; return this; }
        public SceneSet values(String v) { this.values = v; return this; }
        @Override public String opName() { return "scene_set"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            o.put("line", line);
            o.put("key", key);
            o.put("values", values, true);
            return o.end();
        }
    }

    /** <code>scene_set_parent</code>: Objects hung under `parent` - 0: the scene's root -, each kept where it stands in the world, as a drag of their rows in the Scene list does: a member of a group, a lamp on a body, a sensor moved to another body or joint. A sensor goes onto a body or a joint, the rest onto an object that is no sensor; nothing under itself or its own child */
    public static final class SceneSetParent implements Operation {
        public long parent;
        /** ids; none: the selection */
        public long[] ids;
        public SceneSetParent(long parent) { this.parent = parent; }
        public SceneSetParent ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "scene_set_parent"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("parent", parent);
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>scene_show_all</code>: Every hidden object shown again (Alt+H), not the templates of arrays */
    public static final class SceneShowAll implements Operation {
        public SceneShowAll() {}
        @Override public String opName() { return "scene_show_all"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>scene_suggest</code>: What a person most likely does next after a shape (id; none: the newest), the likeliest first - each a ready call {op, args} with a note of its rule: body (a shape that does not move yet made a rigid body - half the shapes in the journal became one), then the next shape: step (the last two alike a step apart, the next one on), mirror x|z|xz (through the body it stands on: one leg of a table gives the other three, one wheel the others; a place taken or in the air left out). share: how often the rule's guess, shown first, was the step made on the edit journal. The window shows the first over the new shape with sim_preview's forecast: Tab does it */
    public static final class SceneSuggest implements Operation {
        public Long count;
        public Long id;
        public SceneSuggest() {}
        public SceneSuggest count(long v) { this.count = v; return this; }
        public SceneSuggest id(long v) { this.id = v; return this; }
        @Override public String opName() { return "scene_suggest"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("count", count);
            o.put("id", id);
            return o.end();
        }
    }

    /** <code>scene_tag</code>: A tag - one word, 'target', 'keep' - put on objects of any kind or taken off them; no `on`: switched. scene_list {tag} finds by it, scene_get says an object's tags. For a plugin or a script to find what it is to act on */
    public static final class SceneTag implements Operation {
        public String tag;
        /** ids; none: the selection */
        public long[] ids;
        public Boolean on;
        public SceneTag(String tag) { this.tag = tag; }
        public SceneTag ids(long... v) { this.ids = v; return this; }
        public SceneTag on(boolean v) { this.on = v; return this; }
        @Override public String opName() { return "scene_tag"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("tag", tag);
            o.put("ids", ids);
            o.put("on", on);
            return o.end();
        }
    }

    /** <code>scene_turn</code>: Objects turned about an axis by degrees around a pivot (no pivot: the last object's centre) - the rings */
    public static final class SceneTurn implements Operation {
        /** x|y|z|[x,y,z] */
        public String axis;
        public double degrees;
        /** ids; none: the selection */
        public long[] ids;
        public double[] pivot;
        public SceneTurn(String axis, double degrees) { this.axis = axis; this.degrees = degrees; }
        public SceneTurn ids(long... v) { this.ids = v; return this; }
        public SceneTurn pivot(double... v) { this.pivot = v; return this; }
        @Override public String opName() { return "scene_turn"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("axis", axis, true);
            o.put("degrees", degrees);
            o.put("ids", ids);
            o.put("pivot", pivot);
            return o.end();
        }
    }

    /** <code>scene_ungroup</code>: The groups dissolved, their members kept where they stand (Ctrl+Shift+G); the joints hold: what hangs on them comes along (carried names it) */
    public static final class SceneUngroup implements Operation {
        /** ids; none: the selection */
        public long[] ids;
        public SceneUngroup() {}
        public SceneUngroup ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "scene_ungroup"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>schema_get</code>: One kind of block of the scene file as the reader reads it: its lines (parts) - each its first word, what stands between it and its keys (lead), its keys with the form of their values and their unit. What scene_get and scene_set read and write by line and key; the very tables the scene file is read by */
    public static final class SchemaGet implements Operation {
        public String kind;
        public SchemaGet(String kind) { this.kind = kind; }
        @Override public String opName() { return "schema_get"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("kind", kind);
            return o.end();
        }
    }

    /** <code>schema_list</code>: The kinds of block the scene file holds - world, physics, entity, group, array, light, force, camera, joint, battery, driver, sensor, wheel, controller, sequence - each with the first words of its lines; schema_get tells one's keys */
    public static final class SchemaList implements Operation {
        public SchemaList() {}
        @Override public String opName() { return "schema_list"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>sensor_models</code>: The tables of sensor models (data/sensors/<kind>.csv, a row per model as its datasheet states it) and the fields of each kind's datasheet: key, words, unit, range, the value of a sensor no model gave one */
    public static final class SensorModels implements Operation {
        /** one of: imu, sonar, wrench, lidar, optical_flow, barometer, gnss, current */
        public String kind;
        public SensorModels() {}
        public SensorModels kind(String v) { this.kind = v; return this; }
        @Override public String opName() { return "sensor_models"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("kind", kind);
            return o.end();
        }
    }

    /** <code>sensor_read</code>: What the scene's sensors read now, as the robot reads them (their datasheets' devices): no truth - the input of a controller. The scene must be running or paused */
    public static final class SensorRead implements Operation {
        public long[] ids;
        public SensorRead() {}
        public SensorRead ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "sensor_read"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>sensor_spec</code>: A sensor's datasheet: a model's numbers from its table, and numbers given over them (the model's name stays as where they came from; as_model says whether they still are its). Answers the datasheet */
    public static final class SensorSpec implements Operation {
        public long sensor;
        public String model;
        /** {key: number} */
        public String spec;
        public SensorSpec(long sensor) { this.sensor = sensor; }
        public SensorSpec model(String v) { this.model = v; return this; }
        public SensorSpec spec(String v) { this.spec = v; return this; }
        @Override public String opName() { return "sensor_spec"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("sensor", sensor);
            o.put("model", model);
            o.put("spec", spec, true);
            return o.end();
        }
    }

    /** <code>sequence_add</code>: A sequence: an animation of objects of the scene, kept apart from them (the first one made, or `active`, is the one that plays) */
    public static final class SequenceAdd implements Operation {
        public Boolean active;
        public String name;
        public SequenceAdd() {}
        public SequenceAdd active(boolean v) { this.active = v; return this; }
        public SequenceAdd name(String v) { this.name = v; return this; }
        @Override public String opName() { return "sequence_add"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("active", active);
            o.put("name", name);
            return o.end();
        }
    }

    /** <code>sequence_clear</code>: The objects' tracks removed from the sequence (none named: all of them) */
    public static final class SequenceClear implements Operation {
        public long[] ids;
        public Long sequence;
        public SequenceClear() {}
        public SequenceClear ids(long... v) { this.ids = v; return this; }
        public SequenceClear sequence(long v) { this.sequence = v; return this; }
        @Override public String opName() { return "sequence_clear"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            o.put("sequence", sequence);
            return o.end();
        }
    }

    /** <code>sequence_delete_key</code>: The object's key at `time` removed (its last: its track goes); with line (and key): that field's key */
    public static final class SequenceDeleteKey implements Operation {
        public long id;
        /** s */
        public double time;
        public String key;
        public String line;
        public Long sequence;
        public SequenceDeleteKey(long id, double time) { this.id = id; this.time = time; }
        public SequenceDeleteKey key(String v) { this.key = v; return this; }
        public SequenceDeleteKey line(String v) { this.line = v; return this; }
        public SequenceDeleteKey sequence(long v) { this.sequence = v; return this; }
        @Override public String opName() { return "sequence_delete_key"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            o.put("time", time);
            o.put("key", key);
            o.put("line", line);
            o.put("sequence", sequence);
            return o.end();
        }
    }

    /** <code>sequence_get</code>: The sequences: each one's id, name, whether it is the Sequencer's and whether ▶ plays it, its playhead, length and loop, and its tracks - the object bound (lost: deleted) and its keys (time s, position m and rotation degrees on its parent) */
    public static final class SequenceGet implements Operation {
        public Long sequence;
        public SequenceGet() {}
        public SequenceGet sequence(long v) { this.sequence = v; return this; }
        @Override public String opName() { return "sequence_get"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("sequence", sequence);
            return o.end();
        }
    }

    /** <code>sequence_key</code>: A key of each object at `time` (the sequence's playhead when none) where it stands now - its place and turn on its parent (one at the same time replaced); no sequence yet: one is made. The Sequencer's K. With line (and key): that field's numbers instead, as scene_set names it - a colour, a light's intensity, a servo's target (line 'drive rx', key target), a motor's duty (line bridge, key duty) - played between keys too; values: the numbers to key instead of the field's own now */
    public static final class SequenceKey implements Operation {
        public long[] ids;
        public String interp;
        public String key;
        public String line;
        public Long sequence;
        /** s */
        public Double time;
        public String values;
        public SequenceKey() {}
        public SequenceKey ids(long... v) { this.ids = v; return this; }
        public SequenceKey interp(String v) { this.interp = v; return this; }
        public SequenceKey key(String v) { this.key = v; return this; }
        public SequenceKey line(String v) { this.line = v; return this; }
        public SequenceKey sequence(long v) { this.sequence = v; return this; }
        public SequenceKey time(double v) { this.time = v; return this; }
        public SequenceKey values(String v) { this.values = v; return this; }
        @Override public String opName() { return "sequence_key"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            o.put("interp", interp);
            o.put("key", key);
            o.put("line", line);
            o.put("sequence", sequence);
            o.put("time", time);
            o.put("values", values, true);
            return o.end();
        }
    }

    /** <code>sequence_key_set</code>: The object's key at `time` changed: moved to new_time, its place or turn on the parent, how it goes on to the next key (interp: linear, smooth - the cubic through the keys -, step - held), its velocity - the place's slope a smooth key goes through, m/s on the parent; its Bezier handles in the curves, the key ± velocity × a third of the time to the neighbour; given, the key goes on smooth unless interp says else; the bound objects then stand where the sequence has them at its playhead. The Sequencer's curves */
    public static final class SequenceKeySet implements Operation {
        public long id;
        /** s */
        public double time;
        public String interp;
        /** s */
        public Double newTime;
        public double[] position;
        public double[] rotation;
        public Long sequence;
        public double[] velocity;
        public SequenceKeySet(long id, double time) { this.id = id; this.time = time; }
        public SequenceKeySet interp(String v) { this.interp = v; return this; }
        public SequenceKeySet newTime(double v) { this.newTime = v; return this; }
        public SequenceKeySet position(double... v) { this.position = v; return this; }
        public SequenceKeySet rotation(double... v) { this.rotation = v; return this; }
        public SequenceKeySet sequence(long v) { this.sequence = v; return this; }
        public SequenceKeySet velocity(double... v) { this.velocity = v; return this; }
        @Override public String opName() { return "sequence_key_set"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("id", id);
            o.put("time", time);
            o.put("interp", interp);
            o.put("new_time", newTime);
            o.put("position", position);
            o.put("rotation", rotation);
            o.put("sequence", sequence);
            o.put("velocity", velocity);
            return o.end();
        }
    }

    /** <code>sequence_seek</code>: The sequence's playhead at `time`: every object it binds to its pose there (in a line between keys, the shortest turn) */
    public static final class SequenceSeek implements Operation {
        /** s */
        public double time;
        public Long sequence;
        public SequenceSeek(double time) { this.time = time; }
        public SequenceSeek sequence(long v) { this.sequence = v; return this; }
        @Override public String opName() { return "sequence_seek"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("time", time);
            o.put("sequence", sequence);
            return o.end();
        }
    }

    /** <code>sequence_set</code>: The sequence's name, its loop (past its last key it starts over), whether it is the Sequencer's (active), whether ▶ plays it when active (play: its bodies led along their tracks; off: shown only, the physics its own), and its speed (its time against the clock's in ▶ and the preview: 0.5 half as fast, 2 twice; 1 as keyed) */
    public static final class SequenceSet implements Operation {
        public Boolean active;
        public Boolean loop;
        public String name;
        public Boolean play;
        public Long sequence;
        public Double speed;
        public SequenceSet() {}
        public SequenceSet active(boolean v) { this.active = v; return this; }
        public SequenceSet loop(boolean v) { this.loop = v; return this; }
        public SequenceSet name(String v) { this.name = v; return this; }
        public SequenceSet play(boolean v) { this.play = v; return this; }
        public SequenceSet sequence(long v) { this.sequence = v; return this; }
        public SequenceSet speed(double v) { this.speed = v; return this; }
        @Override public String opName() { return "sequence_set"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("active", active);
            o.put("loop", loop);
            o.put("name", name);
            o.put("play", play);
            o.put("sequence", sequence);
            o.put("speed", speed);
            return o.end();
        }
    }

    /** <code>sim_contacts</code>: Last substep contacts, optionally touching ids or between ids and other in either order. 0 is the floor. Reports points, depth in m and normal force in N or null. Verification only. */
    public static final class SimContacts implements Operation {
        /** [int, ...] */
        public long[] ids;
        /** [int, ...] */
        public long[] other;
        public SimContacts() {}
        public SimContacts ids(long... v) { this.ids = v; return this; }
        public SimContacts other(long... v) { this.other = v; return this; }
        @Override public String opName() { return "sim_contacts"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            o.put("other", other);
            return o.end();
        }
    }

    /** <code>sim_impulse</code>: Apply one physical world-space impulse in N s to an already built dynamic rigid body addressed by scene entity id. Optional point is in world metres; omitted point applies at the centre of mass. Wakes a sleeping body; adds momentum without teleporting, resetting velocity or editing the graph. Available while playing or paused after sim_step(0). Missing or fixed bodies and malformed or nonfinite commands are refused. Returns only acceptance, not the body's pose or velocity: this is external actuation, not a sensor observation. */
    public static final class SimImpulse implements Operation {
        /** positive scene entity id */
        public long body;
        /** [x,y,z] N s */
        public double[] impulse;
        /** [x,y,z] world metres */
        public double[] point;
        public SimImpulse(long body, double[] impulse) { this.body = body; this.impulse = impulse; }
        public SimImpulse point(double... v) { this.point = v; return this; }
        @Override public String opName() { return "sim_impulse"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("body", body);
            o.put("impulse", impulse);
            o.put("point", point);
            return o.end();
        }
    }

    /** <code>sim_measure</code>: The plots' channels measured now (the physics engine's truth, for checks): scene - energy of motion, rotation and height, momentum, angular momentum, the deepest contact; objects - each body by entity id: mass, centre, height, velocity, energy, spin, sleep, contact force; group - several bodies as one; joints - each freedom's coordinate (0: the pose the joint was made in), a servo's target, the drive's effort; goals - an IK goal's miss (mm) and turn miss (°). Each channel: id ("<id>/<quantity>"), value, unit, name (the quantity's); names: the asked objects' names by id */
    public static final class SimMeasure implements Operation {
        public long[] goals;
        public long[] group;
        public long[] joints;
        public long[] objects;
        public Boolean scene;
        public SimMeasure() {}
        public SimMeasure goals(long... v) { this.goals = v; return this; }
        public SimMeasure group(long... v) { this.group = v; return this; }
        public SimMeasure joints(long... v) { this.joints = v; return this; }
        public SimMeasure objects(long... v) { this.objects = v; return this; }
        public SimMeasure scene(boolean v) { this.scene = v; return this; }
        @Override public String opName() { return "sim_measure"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("goals", goals);
            o.put("group", group);
            o.put("joints", joints);
            o.put("objects", objects);
            o.put("scene", scene);
            return o.end();
        }
    }

    /** <code>sim_preview</code>: What Play would do in its first seconds, the scene untouched: a copy of it, the core's edits of ops made on the copy first (a guess of scene_suggest: what would a body made of this shape do?), a world of its own stepped as Play steps it, and the path each body of ids takes (none: every body that moves) - its place from time 0 every 1/20 s, in paths by id. A forecast: the window draws it under the next-step hint */
    public static final class SimPreview implements Operation {
        public long[] ids;
        /** [{op, args}] */
        public String ops;
        /** number (1, up to 5) */
        public Double time;
        public SimPreview() {}
        public SimPreview ids(long... v) { this.ids = v; return this; }
        public SimPreview ops(String v) { this.ops = v; return this; }
        public SimPreview time(double v) { this.time = v; return this; }
        @Override public String opName() { return "sim_preview"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            o.put("ops", ops, true);
            o.put("time", time);
            return o.end();
        }
    }

    /** <code>sim_state</code>: The live state: time and frame, every body's pose (position of its frame, rotation: Euler degrees [x, y, z], the turn R = Ry Rx Rz - as the scene file), velocity and spin (asleep: at rest, put to sleep; fixed: a static body; kinematic: one led by its own velocity or by a sequence), every joint's coordinates, main angle or travel, its drive's effort (N m or N) and a DC motor's current and power, every sensor's reading as the robot reads it (its datasheet's device: an IMU's accel and gyro, a sonar's distance, an encoder's count, a wrench's force and torque, a pad's force) with its probe's truth beside it, which entities touch (contacts: a, b - 0 the floor -, points, normal force N, deepest overlap m), what the world could not build (notes); frame_timing: the last 120 frames' mean wall ms in posted commands, the wait for the plugins' on_tick (controllers_ms), the step and the snapshot, and the window's painting - its frames a second, one frame's ms and the renderer, a GPU or llvmpipe (the scene runs slower than the wall clock when they pass frame_dt_ms). ids: only those bodies' poses and velocities (shapes) - no joints, sensors or contacts, a cheap read each frame. The physics engine's truth, for checks - not a robot's sensors */
    public static final class SimState implements Operation {
        public long[] ids;
        public SimState() {}
        public SimState ids(long... v) { this.ids = v; return this; }
        @Override public String opName() { return "sim_state"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("ids", ids);
            return o.end();
        }
    }

    /** <code>sim_step</code>: Step N frames (1/60 s each) on pause and answer the live state, as sim_state gives it (frames 0: the scene built as play builds it, its state at time 0); state false: only the time, the frame and the frames stepped - for a client that steps often and reads what it needs by sensor_read or sim_measure; until {body, point, radius (0.3 m)}: it stops as soon as the body stands nearer the point than radius, frames the most it waits (6000: 100 s) - reached says whether it did */
    public static final class SimStep implements Operation {
        public Long frames;
        /** bool (true) */
        public Boolean state;
        /** {body: int, point: [x,y,z], radius?: m (0.3)} */
        public String until;
        public SimStep() {}
        public SimStep frames(long v) { this.frames = v; return this; }
        public SimStep state(boolean v) { this.state = v; return this; }
        public SimStep until(String v) { this.until = v; return this; }
        @Override public String opName() { return "sim_step"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("frames", frames);
            o.put("state", state);
            o.put("until", until, true);
            return o.end();
        }
    }

    /** <code>sim_stop</code>: Stop: the scene as it was before play */
    public static final class SimStop implements Operation {
        public SimStop() {}
        @Override public String opName() { return "sim_stop"; }
        @Override public String argsJson() {
            Json o = new Json();
            return o.end();
        }
    }

    /** <code>world_get</code>: The world's 'world' and 'physics' lines of the scene file: text, and engines - the physics engines built in, the first the one a scene that names none runs on (physics line, key engine); gpu_engines - those this build can run on the graphics card (physics line, key gpu); plugins - the plugins of the added folders the scene runs with (line plugins). With line (world, physics): values - the count words (1) after key on that line, as scene_get reads an object's (null: not there) */
    public static final class WorldGet implements Operation {
        public Long count;
        public String key;
        public String line;
        public WorldGet() {}
        public WorldGet count(long v) { this.count = v; return this; }
        public WorldGet key(String v) { this.key = v; return this; }
        public WorldGet line(String v) { this.line = v; return this; }
        @Override public String opName() { return "world_get"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("count", count);
            o.put("key", key);
            o.put("line", line);
            return o.end();
        }
    }

    /** <code>world_set</code>: The world's 'world' and 'physics' lines, as world_get gives them (gravity, box, the play range's end 'duration' in s - 0: none -, the take's start 'record_from' in s, before it, physics engine; a missing physics line: defaults) - or one 'line key values' of them, as scene_set sets an object's: line physics, key substeps. Line plugins, no key: values - the whole list of the added folders' plugins the scene runs with (the window starts those and the ones whose components its objects carry, no other); none - the line goes */
    public static final class WorldSet implements Operation {
        public String key;
        public String line;
        public String text;
        /** [number|str] */
        public String values;
        public WorldSet() {}
        public WorldSet key(String v) { this.key = v; return this; }
        public WorldSet line(String v) { this.line = v; return this; }
        public WorldSet text(String v) { this.text = v; return this; }
        public WorldSet values(String v) { this.values = v; return this; }
        @Override public String opName() { return "world_set"; }
        @Override public String argsJson() {
            Json o = new Json();
            o.put("key", key);
            o.put("line", line);
            o.put("text", text);
            o.put("values", values, true);
            return o.end();
        }
    }
}
