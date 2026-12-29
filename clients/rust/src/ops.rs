// Written by tools/gen_bindings.py from the core's ops_list - do not edit; run it again when an operation changes.
//! Level 2 of the bindings (docs/contracts/bindings.md): a struct per operation of the core; `Scene::run` sends it.
#![allow(clippy::all)]
use crate::json;

/// An operation with its arguments: what `Scene::run` sends.
pub trait Operation {
    /// Its name in ops_list.
    const NAME: &'static str;
    /// Its arguments as the JSON object `ke_call` takes.
    fn args_json(&self) -> String;
}

/// `assembly_actuator`: Join two shapes with a motor in one step: a hinge (rotary) or a slider (linear) along a world axis, put where they meet (anchor: else the middle of the face they touch by), with a servo tuned to what it carries - it holds the pose it is made in, drooping a degree at most, critically damped. Then assembly_drive target turns or slides it. Geometry alone becomes a body (the note says)
#[derive(Clone, Debug)]
pub struct AssemblyActuator {
    pub a: i64,
    pub anchor: Option<Vec<f64>>,
    pub axis: Option<Vec<f64>>,
    pub b: Option<i64>,
    /// one of: rotary, linear
    pub kind: Option<String>,
    pub name: Option<String>,
}

impl AssemblyActuator {
    pub fn new(a: i64) -> Self {
        AssemblyActuator { a: a, anchor: None, axis: None, b: None, kind: None, name: None }
    }
    pub fn anchor(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.anchor = Some(v.into());
        self
    }
    pub fn axis(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.axis = Some(v.into());
        self
    }
    pub fn b(mut self, v: i64) -> Self {
        self.b = Some(v);
        self
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
}

impl Operation for AssemblyActuator {
    const NAME: &'static str = "assembly_actuator";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("a", self.a);
        if let Some(v) = &self.anchor { o.reals("anchor", v); }
        if let Some(v) = &self.axis { o.reals("axis", v); }
        if let Some(v) = &self.b { o.int("b", *v); }
        if let Some(v) = &self.kind { o.str("kind", v); }
        if let Some(v) = &self.name { o.str("name", v); }
        o.end()
    }
}

/// `assembly_add`: An assembly put into the scene in one step: by its name (assembly_list), a file, or text - blocks of the scene file as scene_get gives them, with ids of their own (unused ones are given: whatever refers to whatever inside keeps doing so) - so a whole robot of shapes, joints, drives, sensors and a controller is one call. Under a group of its name standing at position (none: the origin) - the group moves and turns it whole. Answers the group's id and each id of the text with the one it got. overrides: its parts changed as it goes in, each a scene_set by the part's name - {name: "Батарея 1", line: cells, key: parallel, values: [2]} - so a ready robot takes another battery, motor or panel in the same call
#[derive(Clone, Debug, Default)]
pub struct AssemblyAdd {
    pub file: Option<String>,
    pub name: Option<String>,
    /// [{name: str, line: str, key?: str, values?: []}]
    pub overrides: Option<String>,
    pub position: Option<Vec<f64>>,
    pub text: Option<String>,
}

impl AssemblyAdd {
    pub fn new() -> Self {
        AssemblyAdd { file: None, name: None, overrides: None, position: None, text: None }
    }
    pub fn file(mut self, v: impl Into<String>) -> Self {
        self.file = Some(v.into());
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn overrides(mut self, v: impl Into<String>) -> Self {
        self.overrides = Some(v.into());
        self
    }
    pub fn position(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.position = Some(v.into());
        self
    }
    pub fn text(mut self, v: impl Into<String>) -> Self {
        self.text = Some(v.into());
        self
    }
}

impl Operation for AssemblyAdd {
    const NAME: &'static str = "assembly_add";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.file { o.str("file", v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.overrides { o.json("overrides", v); }
        if let Some(v) = &self.position { o.reals("position", v); }
        if let Some(v) = &self.text { o.str("text", v); }
        o.end()
    }
}

/// `assembly_attach`: A new link against a face of the target, joined to it at the face's centre (the magnet's click): shaped as the target, a body of its own - default density, friction and collider, nothing of what the target is made of. axis: 0 and 1 across the face, 2 along its normal (a wheel); the answer gives the joint's axis in the world. Answers id (the new link, as entity) and joint
#[derive(Clone, Debug)]
pub struct AssemblyAttach {
    /// one of: +x, -x, +y, -y, +z, -z
    pub face: String,
    pub target: i64,
    /// one of: 0, 1, 2
    pub axis: Option<i64>,
    /// one of: hinge, weld, slider, ball, cylinder, universal, planar
    pub joint: Option<String>,
    pub name: Option<String>,
    pub size: Option<Vec<f64>>,
}

impl AssemblyAttach {
    pub fn new(face: impl Into<String>, target: i64) -> Self {
        AssemblyAttach { face: face.into(), target: target, axis: None, joint: None, name: None, size: None }
    }
    pub fn axis(mut self, v: i64) -> Self {
        self.axis = Some(v);
        self
    }
    pub fn joint(mut self, v: impl Into<String>) -> Self {
        self.joint = Some(v.into());
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn size(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.size = Some(v.into());
        self
    }
}

impl Operation for AssemblyAttach {
    const NAME: &'static str = "assembly_attach";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("face", &self.face);
        o.int("target", self.target);
        if let Some(v) = &self.axis { o.int("axis", *v); }
        if let Some(v) = &self.joint { o.str("joint", v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.size { o.reals("size", v); }
        o.end()
    }
}

/// `assembly_camera`: A stereo camera with a body of its own, as one is bought: the housing (model: an OBJ or STL made in the mount's frame - +x out of the lenses, +y along the baseline, lenses on its mid-line, metres; none: a box about the lenses) and the stereo sensor its child on the lenses' axis, 1 mm before its front. On a face of a shape: its back on the face, looking out, welded to the shape when that moves. Free: fixed at position, looking at look_at, its baseline level. Answers the housing's, the sensor's and the weld's ids. housed false: the eyes alone - a sensor with a pose, free in the world or the child of the shape, no housing and no weld (housing 0). kind camera: one lens, no depth (baseline unused) - the same camera, placed the same way
#[derive(Clone, Debug, Default)]
pub struct AssemblyCamera {
    /// m (0.10)
    pub baseline: Option<f64>,
    /// one of: +x, -x, +y, -y, +z, -z
    pub face: Option<String>,
    /// degrees (65)
    pub fov: Option<f64>,
    /// px (240; a camera 360)
    pub height: Option<f64>,
    /// bool (true)
    pub housed: Option<bool>,
    /// one of: stereo, camera
    pub kind: Option<String>,
    pub look_at: Option<Vec<f64>>,
    pub model: Option<String>,
    pub name: Option<String>,
    pub normal: Option<Vec<f64>>,
    pub point: Option<Vec<f64>>,
    pub position: Option<Vec<f64>>,
    pub target: Option<i64>,
    /// px (320; a camera 640)
    pub width: Option<f64>,
}

impl AssemblyCamera {
    pub fn new() -> Self {
        AssemblyCamera { baseline: None, face: None, fov: None, height: None, housed: None, kind: None, look_at: None, model: None, name: None, normal: None, point: None, position: None, target: None, width: None }
    }
    pub fn baseline(mut self, v: f64) -> Self {
        self.baseline = Some(v);
        self
    }
    pub fn face(mut self, v: impl Into<String>) -> Self {
        self.face = Some(v.into());
        self
    }
    pub fn fov(mut self, v: f64) -> Self {
        self.fov = Some(v);
        self
    }
    pub fn height(mut self, v: f64) -> Self {
        self.height = Some(v);
        self
    }
    pub fn housed(mut self, v: bool) -> Self {
        self.housed = Some(v);
        self
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
    pub fn look_at(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.look_at = Some(v.into());
        self
    }
    pub fn model(mut self, v: impl Into<String>) -> Self {
        self.model = Some(v.into());
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn normal(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.normal = Some(v.into());
        self
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
    pub fn position(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.position = Some(v.into());
        self
    }
    pub fn target(mut self, v: i64) -> Self {
        self.target = Some(v);
        self
    }
    pub fn width(mut self, v: f64) -> Self {
        self.width = Some(v);
        self
    }
}

impl Operation for AssemblyCamera {
    const NAME: &'static str = "assembly_camera";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.baseline { o.real("baseline", *v); }
        if let Some(v) = &self.face { o.str("face", v); }
        if let Some(v) = &self.fov { o.real("fov", *v); }
        if let Some(v) = &self.height { o.real("height", *v); }
        if let Some(v) = &self.housed { o.bool("housed", *v); }
        if let Some(v) = &self.kind { o.str("kind", v); }
        if let Some(v) = &self.look_at { o.reals("look_at", v); }
        if let Some(v) = &self.model { o.str("model", v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.normal { o.reals("normal", v); }
        if let Some(v) = &self.point { o.reals("point", v); }
        if let Some(v) = &self.position { o.reals("position", v); }
        if let Some(v) = &self.target { o.int("target", *v); }
        if let Some(v) = &self.width { o.real("width", *v); }
        o.end()
    }
}

/// `assembly_can_reach`: Inverse kinematics as a question, nothing moved: whether the effector's frame can reach a point with a turn (as assembly_reach takes them), the errors left, the manipulability (zero at a singularity) and each limited joint's room to its nearest limit, the least of them tightest_room (m or rad)
#[derive(Clone, Debug)]
pub struct AssemblyCanReach {
    pub effector: i64,
    pub position: Vec<f64>,
    /// [[3],[3],[3]]
    pub basis: Option<String>,
    pub quaternion: Option<Vec<f64>>,
}

impl AssemblyCanReach {
    pub fn new(effector: i64, position: impl Into<Vec<f64>>) -> Self {
        AssemblyCanReach { effector: effector, position: position.into(), basis: None, quaternion: None }
    }
    pub fn basis(mut self, v: impl Into<String>) -> Self {
        self.basis = Some(v.into());
        self
    }
    pub fn quaternion(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.quaternion = Some(v.into());
        self
    }
}

impl Operation for AssemblyCanReach {
    const NAME: &'static str = "assembly_can_reach";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("effector", self.effector);
        o.reals("position", &self.position);
        if let Some(v) = &self.basis { o.json("basis", v); }
        if let Some(v) = &self.quaternion { o.reals("quaternion", v); }
        o.end()
    }
}

/// `assembly_check`: The mechanism checked before it plays (the scene untouched): a joint whose links are not where it holds them (a locked freedom off zero: its coordinate, mm or degrees), a joint with a link gone, bodies of a mechanism whose bounding boxes cross by more than 5 mm. Answers clean (nothing found; the answer's own ok only says the check ran) and problems: kind (joint_apart, joint_link, overlap, joint_weak, mass_ratio, no_collider, wheel_axis, mesh_missing), id, with (the other body), text; a joint_apart also dof (tx..rz) and off (m or rad), its coordinate as a number; an overlap off (m), how deep; a joint_weak (a driven turn whose most torque - the servo's limit, a DC motor's stall K U / R - is below the weight past it at its worst lever; not said when a model past it has no mass of its own) dof, off (N m, the torque it needs) and most (N m, what it gives); a mass_ratio (a joint whose links' masses differ over 20 000 times: from about 40 000 the light one is thrown about) with (the light link) and off (the ratio); a no_collider: a free body (no joint holds it) with no collider - it falls through everything; a wheel_axis: a hinge turning its one round link (a cylinder shape or collider, held by no other joint - a wheel, not a column) more than 10° off that link's own axis - with (the wheel), off (rad); a mesh_missing: a model file that cannot be read - a box of its size stands in for it
#[derive(Clone, Debug, Default)]
pub struct AssemblyCheck {
}

impl AssemblyCheck {
    pub fn new() -> Self {
        AssemblyCheck {  }
    }
}

impl Operation for AssemblyCheck {
    const NAME: &'static str = "assembly_check";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `assembly_connect`: Joints among the shapes at once, one step: each pair that touches (pattern touching) or each to the next in the order given (chain: the first is the base, each hangs on the one before) - each as assembly_joint makes it with no place given: where the two meet, of `type` (hinge). Pairs joined already are left. The joints are the answer
#[derive(Clone, Debug, Default)]
pub struct AssemblyConnect {
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
    pub independent: Option<bool>,
    /// one of: touching, chain
    pub pattern: Option<String>,
    /// one of: hinge, weld, slider, ball, cylinder, universal, planar, shock
    pub r#type: Option<String>,
}

impl AssemblyConnect {
    pub fn new() -> Self {
        AssemblyConnect { ids: None, independent: None, pattern: None, r#type: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn independent(mut self, v: bool) -> Self {
        self.independent = Some(v);
        self
    }
    pub fn pattern(mut self, v: impl Into<String>) -> Self {
        self.pattern = Some(v.into());
        self
    }
    pub fn r#type(mut self, v: impl Into<String>) -> Self {
        self.r#type = Some(v.into());
        self
    }
}

impl Operation for AssemblyConnect {
    const NAME: &'static str = "assembly_connect";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.independent { o.bool("independent", *v); }
        if let Some(v) = &self.pattern { o.str("pattern", v); }
        if let Some(v) = &self.r#type { o.str("type", v); }
        o.end()
    }
}

/// `assembly_describe`: An assembly studied before one's own is built - how a ready car, arm or stand is made: its bodies as a tree of joints with shapes, masses and roles, the drives, motors, sensors and batteries, in words as scene_describe gives the scene (by its name, assembly_list, or a file); nothing is put into the scene
#[derive(Clone, Debug, Default)]
pub struct AssemblyDescribe {
    pub file: Option<String>,
    pub name: Option<String>,
}

impl AssemblyDescribe {
    pub fn new() -> Self {
        AssemblyDescribe { file: None, name: None }
    }
    pub fn file(mut self, v: impl Into<String>) -> Self {
        self.file = Some(v.into());
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
}

impl Operation for AssemblyDescribe {
    const NAME: &'static str = "assembly_describe";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.file { o.str("file", v); }
        if let Some(v) = &self.name { o.str("name", v); }
        o.end()
    }
}

/// `assembly_drive`: A drive on a joint's freedom (none: its main one - a hinge's turn, a slider's travel), its output a generalised force the robot's own code puts on the joint: servo (stiffness > 0, damping, target, velocity, force), velocity motor (velocity, force) or DC motor (voltage, resistance, constant, ratio - its gearbox, motor turns per turn of the joint: torque and back EMF times ratio; a driver feeds it: assembly_power); a turn in rad and N m, a travel in m and N. The kind: as given, else as the fields given say (stiffness or target: servo; voltage, resistance or constant or ratio: DC motor), else the drive's own. Fields not given keep their values; the answer gives the drive as it now stands; joints: several at once, in the same step of a running scene (a gripper's fingers)
#[derive(Clone, Debug, Default)]
pub struct AssemblyDrive {
    /// number (N m/A)
    pub constant: Option<f64>,
    /// number (N m s/rad or N s/m)
    pub damping: Option<f64>,
    /// one of: tx, ty, tz, rx, ry, rz
    pub dof: Option<String>,
    /// number (N m or N)
    pub force: Option<f64>,
    pub joint: Option<i64>,
    pub joints: Option<Vec<i64>>,
    /// one of: servo, velocity, dcmotor
    pub kind: Option<String>,
    pub on: Option<bool>,
    /// number (motor turns per joint turn; 1)
    pub ratio: Option<f64>,
    /// number (ohm)
    pub resistance: Option<f64>,
    /// number (N m/rad or N/m)
    pub stiffness: Option<f64>,
    /// number (rad or m)
    pub target: Option<f64>,
    /// number (rad/s or m/s)
    pub velocity: Option<f64>,
    /// number (V)
    pub voltage: Option<f64>,
}

impl AssemblyDrive {
    pub fn new() -> Self {
        AssemblyDrive { constant: None, damping: None, dof: None, force: None, joint: None, joints: None, kind: None, on: None, ratio: None, resistance: None, stiffness: None, target: None, velocity: None, voltage: None }
    }
    pub fn constant(mut self, v: f64) -> Self {
        self.constant = Some(v);
        self
    }
    pub fn damping(mut self, v: f64) -> Self {
        self.damping = Some(v);
        self
    }
    pub fn dof(mut self, v: impl Into<String>) -> Self {
        self.dof = Some(v.into());
        self
    }
    pub fn force(mut self, v: f64) -> Self {
        self.force = Some(v);
        self
    }
    pub fn joint(mut self, v: i64) -> Self {
        self.joint = Some(v);
        self
    }
    pub fn joints(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.joints = Some(v.into());
        self
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
    pub fn on(mut self, v: bool) -> Self {
        self.on = Some(v);
        self
    }
    pub fn ratio(mut self, v: f64) -> Self {
        self.ratio = Some(v);
        self
    }
    pub fn resistance(mut self, v: f64) -> Self {
        self.resistance = Some(v);
        self
    }
    pub fn stiffness(mut self, v: f64) -> Self {
        self.stiffness = Some(v);
        self
    }
    pub fn target(mut self, v: f64) -> Self {
        self.target = Some(v);
        self
    }
    pub fn velocity(mut self, v: f64) -> Self {
        self.velocity = Some(v);
        self
    }
    pub fn voltage(mut self, v: f64) -> Self {
        self.voltage = Some(v);
        self
    }
}

impl Operation for AssemblyDrive {
    const NAME: &'static str = "assembly_drive";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.constant { o.real("constant", *v); }
        if let Some(v) = &self.damping { o.real("damping", *v); }
        if let Some(v) = &self.dof { o.str("dof", v); }
        if let Some(v) = &self.force { o.real("force", *v); }
        if let Some(v) = &self.joint { o.int("joint", *v); }
        if let Some(v) = &self.joints { o.ints("joints", v); }
        if let Some(v) = &self.kind { o.str("kind", v); }
        if let Some(v) = &self.on { o.bool("on", *v); }
        if let Some(v) = &self.ratio { o.real("ratio", *v); }
        if let Some(v) = &self.resistance { o.real("resistance", *v); }
        if let Some(v) = &self.stiffness { o.real("stiffness", *v); }
        if let Some(v) = &self.target { o.real("target", *v); }
        if let Some(v) = &self.velocity { o.real("velocity", *v); }
        if let Some(v) = &self.voltage { o.real("voltage", *v); }
        o.end()
    }
}

/// `assembly_encoder`: An incremental encoder on the joint's main freedom. A line gives four quadrature counts. reference explicitly supplies the calibrated joint coordinate at count zero, in rad or m; omitting it leaves absolute position unreferenced. No automatic homing or true-pose lookup.
#[derive(Clone, Debug)]
pub struct AssemblyEncoder {
    pub joint: i64,
    pub lines: Option<i64>,
    pub name: Option<String>,
    pub reference: Option<f64>,
}

impl AssemblyEncoder {
    pub fn new(joint: i64) -> Self {
        AssemblyEncoder { joint: joint, lines: None, name: None, reference: None }
    }
    pub fn lines(mut self, v: i64) -> Self {
        self.lines = Some(v);
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn reference(mut self, v: f64) -> Self {
        self.reference = Some(v);
        self
    }
}

impl Operation for AssemblyEncoder {
    const NAME: &'static str = "assembly_encoder";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("joint", self.joint);
        if let Some(v) = &self.lines { o.int("lines", *v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.reference { o.real("reference", *v); }
        o.end()
    }
}

/// `assembly_goal`: A goal for an effector: a see-through cube around it, at its pose; moving or turning the cube drives the effector there by inverse kinematics, the chain's servos following (a window's gizmo moves it while the scene plays); on a moving body with no joints (a drone, a cart) the cube is what its own controller - a plugin's component - leads it to
#[derive(Clone, Debug)]
pub struct AssemblyGoal {
    pub effector: i64,
}

impl AssemblyGoal {
    pub fn new(effector: i64) -> Self {
        AssemblyGoal { effector: effector }
    }
}

impl Operation for AssemblyGoal {
    const NAME: &'static str = "assembly_goal";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("effector", self.effector);
        o.end()
    }
}

/// `assembly_goal_pose`: A goal put at a pose at once: a position (world metres) and a turn - Euler degrees, or a quaternion; what is left out stays. While the scene plays the arm leads its effector there in a straight line (a controller's linear move) and its servos hold it - a script's way to try the arm's IK and how it settles; a goal walking a path leaves it. Answers the goal's position and turn
#[derive(Clone, Debug)]
pub struct AssemblyGoalPose {
    pub goal: i64,
    pub position: Option<Vec<f64>>,
    pub quaternion: Option<Vec<f64>>,
    /// [rx,ry,rz] degrees
    pub turn: Option<Vec<f64>>,
}

impl AssemblyGoalPose {
    pub fn new(goal: i64) -> Self {
        AssemblyGoalPose { goal: goal, position: None, quaternion: None, turn: None }
    }
    pub fn position(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.position = Some(v.into());
        self
    }
    pub fn quaternion(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.quaternion = Some(v.into());
        self
    }
    pub fn turn(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.turn = Some(v.into());
        self
    }
}

impl Operation for AssemblyGoalPose {
    const NAME: &'static str = "assembly_goal_pose";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("goal", self.goal);
        if let Some(v) = &self.position { o.reals("position", v); }
        if let Some(v) = &self.quaternion { o.reals("quaternion", v); }
        if let Some(v) = &self.turn { o.reals("turn", v); }
        o.end()
    }
}

/// `assembly_grip`: A gripper closed (close: true, the default) or opened: each finger - a slider on the effector of the IK goal given (or of the effector itself) - slides to its far end with its drive capped at force N (default 2), so it stops on what it meets and presses with that force; opening, back to its near end with open_force (default 40); travel: to that many metres from open, capped at force (a wheel's step). All the fingers in one step
#[derive(Clone, Debug)]
pub struct AssemblyGrip {
    pub goal: i64,
    pub close: Option<bool>,
    pub force: Option<f64>,
    pub open_force: Option<f64>,
    pub travel: Option<f64>,
}

impl AssemblyGrip {
    pub fn new(goal: i64) -> Self {
        AssemblyGrip { goal: goal, close: None, force: None, open_force: None, travel: None }
    }
    pub fn close(mut self, v: bool) -> Self {
        self.close = Some(v);
        self
    }
    pub fn force(mut self, v: f64) -> Self {
        self.force = Some(v);
        self
    }
    pub fn open_force(mut self, v: f64) -> Self {
        self.open_force = Some(v);
        self
    }
    pub fn travel(mut self, v: f64) -> Self {
        self.travel = Some(v);
        self
    }
}

impl Operation for AssemblyGrip {
    const NAME: &'static str = "assembly_grip";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("goal", self.goal);
        if let Some(v) = &self.close { o.bool("close", *v); }
        if let Some(v) = &self.force { o.real("force", *v); }
        if let Some(v) = &self.open_force { o.real("open_force", *v); }
        if let Some(v) = &self.travel { o.real("travel", *v); }
        o.end()
    }
}

/// `assembly_joint`: A joint between two shapes (b 0: the world) at a world point along a world direction - none given, where the two meet, about the likeliest of three axes (jointAxes: the faces' normal and the two along them; a slider or a shock along the weight, a round part on its own axis, never coaxial with a hinge next in the chain) - the answer's axes lists them, the likeliest first; the answer says both (a shock: a slider whose own spring (its line spring: stiffness, damping, rest - no servo) carries a weight at 4 Hz, damping ratio 0.5, its rest set short by its sag so the weight stands where it was made from Play on - a's when b is fixed or the world, else the heavier one's shared by its shocks, the earlier ones set to the new share unless changed by hand). A shape that is geometry only becomes a body - a, the moving link, rigid; b, what it hangs on, rigid, and fixed when the joint starts a mechanism (neither joined yet), free when it adds to one - since a joint holds bodies; the answer's note says which. A rope or a spring ties point anchor of a to point to of b instead, turning freely at both: a rope holds them at most length apart (none: as far as they are), slack nearer; a spring pulls them to length at rest with stiffness N/m and damping N s/m (none: a's weight hangs on it at 1.5 Hz, damping ratio 0.1)
#[derive(Clone, Debug)]
pub struct AssemblyJoint {
    pub a: i64,
    pub b: i64,
    pub anchor: Option<Vec<f64>>,
    pub axis: Option<Vec<f64>>,
    /// number (N s/m)
    pub damping: Option<f64>,
    pub independent: Option<bool>,
    /// number (m)
    pub length: Option<f64>,
    pub name: Option<String>,
    /// number (N/m)
    pub stiffness: Option<f64>,
    pub to: Option<Vec<f64>>,
    /// one of: hinge, weld, slider, ball, cylinder, universal, planar, shock, rope, spring
    pub r#type: Option<String>,
}

impl AssemblyJoint {
    pub fn new(a: i64, b: i64) -> Self {
        AssemblyJoint { a: a, b: b, anchor: None, axis: None, damping: None, independent: None, length: None, name: None, stiffness: None, to: None, r#type: None }
    }
    pub fn anchor(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.anchor = Some(v.into());
        self
    }
    pub fn axis(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.axis = Some(v.into());
        self
    }
    pub fn damping(mut self, v: f64) -> Self {
        self.damping = Some(v);
        self
    }
    pub fn independent(mut self, v: bool) -> Self {
        self.independent = Some(v);
        self
    }
    pub fn length(mut self, v: f64) -> Self {
        self.length = Some(v);
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn stiffness(mut self, v: f64) -> Self {
        self.stiffness = Some(v);
        self
    }
    pub fn to(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.to = Some(v.into());
        self
    }
    pub fn r#type(mut self, v: impl Into<String>) -> Self {
        self.r#type = Some(v.into());
        self
    }
}

impl Operation for AssemblyJoint {
    const NAME: &'static str = "assembly_joint";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("a", self.a);
        o.int("b", self.b);
        if let Some(v) = &self.anchor { o.reals("anchor", v); }
        if let Some(v) = &self.axis { o.reals("axis", v); }
        if let Some(v) = &self.damping { o.real("damping", *v); }
        if let Some(v) = &self.independent { o.bool("independent", *v); }
        if let Some(v) = &self.length { o.real("length", *v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.stiffness { o.real("stiffness", *v); }
        if let Some(v) = &self.to { o.reals("to", v); }
        if let Some(v) = &self.r#type { o.str("type", v); }
        o.end()
    }
}

/// `assembly_list`: The assemblies (сборки) - parts of scenes kept as scene files, a car, a gripper, a stand: the program's own and the user's (assembly_save), each its name and file
#[derive(Clone, Debug, Default)]
pub struct AssemblyList {
}

impl AssemblyList {
    pub fn new() -> Self {
        AssemblyList {  }
    }
}

impl Operation for AssemblyList {
    const NAME: &'static str = "assembly_list";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `assembly_path`: A goal's trajectory: from where the goal stands through the points (world metres) at a speed, while the scene plays - from the start, or from the moment it is set; held at the end, or round again (loop). Each point may have a turn: between two points the goal turns by slerp in step with its travel; smooth: a camera's flight - a centripetal Catmull-Rom spline through the points at constant speed, the turns by SQUAD. The arm follows by inverse kinematics every frame. A new path starts where the last one ends, or at start (turned start_turn): a way re-planned on the walk from where the goal is now (sim_state's goals); no points: the goal stays there. Answers its length and how long it takes
#[derive(Clone, Debug)]
pub struct AssemblyPath {
    pub goal: i64,
    /// [[x,y,z], ...]
    pub points: String,
    /// bool (its front, +x, turned level along the way at every point and at the start - a vehicle's heading)
    pub face_travel: Option<bool>,
    pub r#loop: Option<bool>,
    /// [[w,x,y,z], ...]
    pub quaternions: Option<String>,
    pub smooth: Option<bool>,
    /// m/s
    pub speed: Option<f64>,
    pub start: Option<Vec<f64>>,
    pub start_quaternion: Option<Vec<f64>>,
    /// [rx,ry,rz] degrees
    pub start_turn: Option<Vec<f64>>,
    /// m a radian (a turn walked as so much length)
    pub turn_length: Option<f64>,
    /// [[rx,ry,rz] degrees, ...]
    pub turns: Option<String>,
}

impl AssemblyPath {
    pub fn new(goal: i64, points: impl Into<String>) -> Self {
        AssemblyPath { goal: goal, points: points.into(), face_travel: None, r#loop: None, quaternions: None, smooth: None, speed: None, start: None, start_quaternion: None, start_turn: None, turn_length: None, turns: None }
    }
    pub fn face_travel(mut self, v: bool) -> Self {
        self.face_travel = Some(v);
        self
    }
    pub fn r#loop(mut self, v: bool) -> Self {
        self.r#loop = Some(v);
        self
    }
    pub fn quaternions(mut self, v: impl Into<String>) -> Self {
        self.quaternions = Some(v.into());
        self
    }
    pub fn smooth(mut self, v: bool) -> Self {
        self.smooth = Some(v);
        self
    }
    pub fn speed(mut self, v: f64) -> Self {
        self.speed = Some(v);
        self
    }
    pub fn start(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.start = Some(v.into());
        self
    }
    pub fn start_quaternion(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.start_quaternion = Some(v.into());
        self
    }
    pub fn start_turn(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.start_turn = Some(v.into());
        self
    }
    pub fn turn_length(mut self, v: f64) -> Self {
        self.turn_length = Some(v);
        self
    }
    pub fn turns(mut self, v: impl Into<String>) -> Self {
        self.turns = Some(v.into());
        self
    }
}

impl Operation for AssemblyPath {
    const NAME: &'static str = "assembly_path";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("goal", self.goal);
        o.json("points", &self.points);
        if let Some(v) = &self.face_travel { o.bool("face_travel", *v); }
        if let Some(v) = &self.r#loop { o.bool("loop", *v); }
        if let Some(v) = &self.quaternions { o.json("quaternions", v); }
        if let Some(v) = &self.smooth { o.bool("smooth", *v); }
        if let Some(v) = &self.speed { o.real("speed", *v); }
        if let Some(v) = &self.start { o.reals("start", v); }
        if let Some(v) = &self.start_quaternion { o.reals("start_quaternion", v); }
        if let Some(v) = &self.start_turn { o.reals("start_turn", v); }
        if let Some(v) = &self.turn_length { o.real("turn_length", *v); }
        if let Some(v) = &self.turns { o.json("turns", v); }
        o.end()
    }
}

/// `assembly_power`: Power a DC motor with a driver at duty 0. Default: first battery or a new 3S pack. Pass battery for an existing pack or new_battery=true for a separate one. Returns id and battery.
#[derive(Clone, Debug)]
pub struct AssemblyPower {
    pub joint: i64,
    pub battery: Option<i64>,
    pub new_battery: Option<bool>,
}

impl AssemblyPower {
    pub fn new(joint: i64) -> Self {
        AssemblyPower { joint: joint, battery: None, new_battery: None }
    }
    pub fn battery(mut self, v: i64) -> Self {
        self.battery = Some(v);
        self
    }
    pub fn new_battery(mut self, v: bool) -> Self {
        self.new_battery = Some(v);
        self
    }
}

impl Operation for AssemblyPower {
    const NAME: &'static str = "assembly_power";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("joint", self.joint);
        if let Some(v) = &self.battery { o.int("battery", *v); }
        if let Some(v) = &self.new_battery { o.bool("new_battery", *v); }
        o.end()
    }
}

/// `assembly_preset`: Put a ready link (assembly_presets) at a place: wheels, a hinge about the normal, a slider...
#[derive(Clone, Debug)]
pub struct AssemblyPreset {
    pub preset: String,
    pub target: i64,
    /// one of: 0, 1, 2
    pub axis: Option<i64>,
    /// one of: +x, -x, +y, -y, +z, -z
    pub face: Option<String>,
    pub flip: Option<bool>,
    pub mirror: Option<bool>,
    pub normal: Option<Vec<f64>>,
    pub point: Option<Vec<f64>>,
}

impl AssemblyPreset {
    pub fn new(preset: impl Into<String>, target: i64) -> Self {
        AssemblyPreset { preset: preset.into(), target: target, axis: None, face: None, flip: None, mirror: None, normal: None, point: None }
    }
    pub fn axis(mut self, v: i64) -> Self {
        self.axis = Some(v);
        self
    }
    pub fn face(mut self, v: impl Into<String>) -> Self {
        self.face = Some(v.into());
        self
    }
    pub fn flip(mut self, v: bool) -> Self {
        self.flip = Some(v);
        self
    }
    pub fn mirror(mut self, v: bool) -> Self {
        self.mirror = Some(v);
        self
    }
    pub fn normal(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.normal = Some(v.into());
        self
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
}

impl Operation for AssemblyPreset {
    const NAME: &'static str = "assembly_preset";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("preset", &self.preset);
        o.int("target", self.target);
        if let Some(v) = &self.axis { o.int("axis", *v); }
        if let Some(v) = &self.face { o.str("face", v); }
        if let Some(v) = &self.flip { o.bool("flip", *v); }
        if let Some(v) = &self.mirror { o.bool("mirror", *v); }
        if let Some(v) = &self.normal { o.reals("normal", v); }
        if let Some(v) = &self.point { o.reals("point", v); }
        o.end()
    }
}

/// `assembly_presets`: The ready links in the pie menu's order (clockwise from the top): word, name
#[derive(Clone, Debug, Default)]
pub struct AssemblyPresets {
}

impl AssemblyPresets {
    pub fn new() -> Self {
        AssemblyPresets {  }
    }
}

impl Operation for AssemblyPresets {
    const NAME: &'static str = "assembly_presets";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `assembly_reach`: Inverse kinematics: the effector's frame to a point with a turn (quaternion, or basis - a rotation matrix by rows; none: the point only), the chain from the body it hangs from solved by damped least squares; the coordinates become the targets of the chain's servos (set: pose - the links posed there at once, the servos holding it). Answers whether it reached, the errors left, the coordinates, the joints with no servo
#[derive(Clone, Debug)]
pub struct AssemblyReach {
    pub effector: i64,
    pub position: Vec<f64>,
    /// [[3],[3],[3]]
    pub basis: Option<String>,
    pub quaternion: Option<Vec<f64>>,
    /// one of: targets, pose
    pub set: Option<String>,
}

impl AssemblyReach {
    pub fn new(effector: i64, position: impl Into<Vec<f64>>) -> Self {
        AssemblyReach { effector: effector, position: position.into(), basis: None, quaternion: None, set: None }
    }
    pub fn basis(mut self, v: impl Into<String>) -> Self {
        self.basis = Some(v.into());
        self
    }
    pub fn quaternion(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.quaternion = Some(v.into());
        self
    }
    pub fn set(mut self, v: impl Into<String>) -> Self {
        self.set = Some(v.into());
        self
    }
}

impl Operation for AssemblyReach {
    const NAME: &'static str = "assembly_reach";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("effector", self.effector);
        o.reals("position", &self.position);
        if let Some(v) = &self.basis { o.json("basis", v); }
        if let Some(v) = &self.quaternion { o.reals("quaternion", v); }
        if let Some(v) = &self.set { o.str("set", v); }
        o.end()
    }
}

/// `assembly_save`: The objects ids with all under them and what belongs to them - joints between them, their sensors, drivers and batteries, the controllers that drive only them - kept as the user's assembly of this name (a scene file standing about the origin on the floor). Answers its file
#[derive(Clone, Debug)]
pub struct AssemblySave {
    pub name: String,
    pub ids: Option<Vec<i64>>,
}

impl AssemblySave {
    pub fn new(name: impl Into<String>) -> Self {
        AssemblySave { name: name.into(), ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for AssemblySave {
    const NAME: &'static str = "assembly_save";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("name", &self.name);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `assembly_sensor`: A sensor put on a thing, no shape of its own: on a face of a shape a sonar looks out of it (x along the normal), an IMU lies flat on it (z out; no face: on top), a touch pad reads the contacts' normal force through it, a stereo camera looks out of it (its two lenses across the face; sensor_frame takes its pair), a camera too with one lens (a picture, no depth), a lidar sends its pattern of rays out of it - a beam, a ring, a sphere, a narrow grid, by its spec's rays_h, fov_h_deg, rays_v, fov_v_deg (its ring level on a side face), an optical_flow looks out of it at the surface sliding by (on the bottom: how fast the floor goes past, rad/s - times the height, the speed), a barometer reads the air's pressure of its height, a gnss its fix - position, velocity, lat, lon, alt (both with no face: on top); on a joint a wrench reads the force and torque it passes to its link, an effort its drive's force along a freedom (the truth: no device measures it so), a current its DC motor's winding current through a current sensor's datasheet (A; the torque is the motor's K N times it)
#[derive(Clone, Debug)]
pub struct AssemblySensor {
    /// one of: imu, sonar, touch, stereo, camera, lidar, optical_flow, barometer, gnss, wrench, effort, current
    pub kind: String,
    /// one of: tx, ty, tz, rx, ry, rz
    pub dof: Option<String>,
    /// one of: +x, -x, +y, -y, +z, -z
    pub face: Option<String>,
    pub joint: Option<i64>,
    /// str (a row of its table, sensor_models; none: the table's first)
    pub model: Option<String>,
    pub normal: Option<Vec<f64>>,
    pub point: Option<Vec<f64>>,
    /// {key: number, name?: str} over it
    pub spec: Option<String>,
    pub target: Option<i64>,
}

impl AssemblySensor {
    pub fn new(kind: impl Into<String>) -> Self {
        AssemblySensor { kind: kind.into(), dof: None, face: None, joint: None, model: None, normal: None, point: None, spec: None, target: None }
    }
    pub fn dof(mut self, v: impl Into<String>) -> Self {
        self.dof = Some(v.into());
        self
    }
    pub fn face(mut self, v: impl Into<String>) -> Self {
        self.face = Some(v.into());
        self
    }
    pub fn joint(mut self, v: i64) -> Self {
        self.joint = Some(v);
        self
    }
    pub fn model(mut self, v: impl Into<String>) -> Self {
        self.model = Some(v.into());
        self
    }
    pub fn normal(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.normal = Some(v.into());
        self
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
    pub fn spec(mut self, v: impl Into<String>) -> Self {
        self.spec = Some(v.into());
        self
    }
    pub fn target(mut self, v: i64) -> Self {
        self.target = Some(v);
        self
    }
}

impl Operation for AssemblySensor {
    const NAME: &'static str = "assembly_sensor";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("kind", &self.kind);
        if let Some(v) = &self.dof { o.str("dof", v); }
        if let Some(v) = &self.face { o.str("face", v); }
        if let Some(v) = &self.joint { o.int("joint", *v); }
        if let Some(v) = &self.model { o.str("model", v); }
        if let Some(v) = &self.normal { o.reals("normal", v); }
        if let Some(v) = &self.point { o.reals("point", v); }
        if let Some(v) = &self.spec { o.json("spec", v); }
        if let Some(v) = &self.target { o.int("target", *v); }
        o.end()
    }
}

/// `assembly_snap`: Where a link of `size` goes against a face of the target (a face, or the one nearest a world point)
#[derive(Clone, Debug)]
pub struct AssemblySnap {
    pub target: i64,
    /// one of: +x, -x, +y, -y, +z, -z
    pub face: Option<String>,
    pub normal: Option<Vec<f64>>,
    pub point: Option<Vec<f64>>,
    pub size: Option<Vec<f64>>,
}

impl AssemblySnap {
    pub fn new(target: i64) -> Self {
        AssemblySnap { target: target, face: None, normal: None, point: None, size: None }
    }
    pub fn face(mut self, v: impl Into<String>) -> Self {
        self.face = Some(v.into());
        self
    }
    pub fn normal(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.normal = Some(v.into());
        self
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
    pub fn size(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.size = Some(v.into());
        self
    }
}

impl Operation for AssemblySnap {
    const NAME: &'static str = "assembly_snap";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("target", self.target);
        if let Some(v) = &self.face { o.str("face", v); }
        if let Some(v) = &self.normal { o.reals("normal", v); }
        if let Some(v) = &self.point { o.reals("point", v); }
        if let Some(v) = &self.size { o.reals("size", v); }
        o.end()
    }
}

/// `assembly_suggest`: The ready link a click most likely means at a place (a face, or point + normal of the polygon hit)
#[derive(Clone, Debug)]
pub struct AssemblySuggest {
    pub target: i64,
    /// one of: +x, -x, +y, -y, +z, -z
    pub face: Option<String>,
    pub normal: Option<Vec<f64>>,
    pub point: Option<Vec<f64>>,
}

impl AssemblySuggest {
    pub fn new(target: i64) -> Self {
        AssemblySuggest { target: target, face: None, normal: None, point: None }
    }
    pub fn face(mut self, v: impl Into<String>) -> Self {
        self.face = Some(v.into());
        self
    }
    pub fn normal(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.normal = Some(v.into());
        self
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
}

impl Operation for AssemblySuggest {
    const NAME: &'static str = "assembly_suggest";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("target", self.target);
        if let Some(v) = &self.face { o.str("face", v); }
        if let Some(v) = &self.normal { o.reals("normal", v); }
        if let Some(v) = &self.point { o.reals("point", v); }
        o.end()
    }
}

/// `assembly_wheel`: A wheel module at a side of a body (forward +x, left -z of its own frame): a shock absorber, a motor wheel whose positive duty drives forward, an encoder counting forward as positive, a driver at duty 0 on the battery
#[derive(Clone, Debug)]
pub struct AssemblyWheel {
    /// one of: front_left, front_right, rear_left, rear_right, left, right
    pub side: String,
    pub target: i64,
    pub battery: Option<i64>,
    /// lines (0: none)
    pub encoder: Option<f64>,
    /// one of: bodies, point
    pub model: Option<String>,
    pub power: Option<bool>,
    /// m (0.002 to 5; none: from the body)
    pub radius: Option<f64>,
    /// number (C_rr of a point wheel)
    pub rolling: Option<f64>,
    pub suspension: Option<bool>,
}

impl AssemblyWheel {
    pub fn new(side: impl Into<String>, target: i64) -> Self {
        AssemblyWheel { side: side.into(), target: target, battery: None, encoder: None, model: None, power: None, radius: None, rolling: None, suspension: None }
    }
    pub fn battery(mut self, v: i64) -> Self {
        self.battery = Some(v);
        self
    }
    pub fn encoder(mut self, v: f64) -> Self {
        self.encoder = Some(v);
        self
    }
    pub fn model(mut self, v: impl Into<String>) -> Self {
        self.model = Some(v.into());
        self
    }
    pub fn power(mut self, v: bool) -> Self {
        self.power = Some(v);
        self
    }
    pub fn radius(mut self, v: f64) -> Self {
        self.radius = Some(v);
        self
    }
    pub fn rolling(mut self, v: f64) -> Self {
        self.rolling = Some(v);
        self
    }
    pub fn suspension(mut self, v: bool) -> Self {
        self.suspension = Some(v);
        self
    }
}

impl Operation for AssemblyWheel {
    const NAME: &'static str = "assembly_wheel";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("side", &self.side);
        o.int("target", self.target);
        if let Some(v) = &self.battery { o.int("battery", *v); }
        if let Some(v) = &self.encoder { o.real("encoder", *v); }
        if let Some(v) = &self.model { o.str("model", v); }
        if let Some(v) = &self.power { o.bool("power", *v); }
        if let Some(v) = &self.radius { o.real("radius", *v); }
        if let Some(v) = &self.rolling { o.real("rolling", *v); }
        if let Some(v) = &self.suspension { o.bool("suspension", *v); }
        o.end()
    }
}

/// `camera_aim`: A target camera: it always looks at object `at` (wherever the running world takes it) or at `point`, or (neither) at where it looks now; free: true - a free camera again, looking where it looked
#[derive(Clone, Debug)]
pub struct CameraAim {
    pub camera: i64,
    pub at: Option<i64>,
    pub free: Option<bool>,
    pub point: Option<Vec<f64>>,
}

impl CameraAim {
    pub fn new(camera: i64) -> Self {
        CameraAim { camera: camera, at: None, free: None, point: None }
    }
    pub fn at(mut self, v: i64) -> Self {
        self.at = Some(v);
        self
    }
    pub fn free(mut self, v: bool) -> Self {
        self.free = Some(v);
        self
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
}

impl Operation for CameraAim {
    const NAME: &'static str = "camera_aim";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("camera", self.camera);
        if let Some(v) = &self.at { o.int("at", *v); }
        if let Some(v) = &self.free { o.bool("free", *v); }
        if let Some(v) = &self.point { o.reals("point", v); }
        o.end()
    }
}

/// `component_list`: Every plugin component in the scene (of one type: <plugin>.<component>): its object and values; an instance of a shape is a row too, with its master's values
#[derive(Clone, Debug, Default)]
pub struct ComponentList {
    pub r#type: Option<String>,
}

impl ComponentList {
    pub fn new() -> Self {
        ComponentList { r#type: None }
    }
    pub fn r#type(mut self, v: impl Into<String>) -> Self {
        self.r#type = Some(v.into());
        self
    }
}

impl Operation for ComponentList {
    const NAME: &'static str = "component_list";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.r#type { o.str("type", v); }
        o.end()
    }
}

/// `component_remove`: A plugin's component taken off an object
#[derive(Clone, Debug)]
pub struct ComponentRemove {
    pub id: i64,
    pub r#type: String,
}

impl ComponentRemove {
    pub fn new(id: i64, r#type: impl Into<String>) -> Self {
        ComponentRemove { id: id, r#type: r#type.into() }
    }
}

impl Operation for ComponentRemove {
    const NAME: &'static str = "component_remove";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        o.str("type", &self.r#type);
        o.end()
    }
}

/// `component_set`: A plugin's component on an object of any kind - a shape, a joint, a light - added if it has none, with these values (a number, [x, y, z], a flag, a word); the plugin's schema says what they mean and draws its card. One undo step
#[derive(Clone, Debug)]
pub struct ComponentSet {
    pub id: i64,
    pub r#type: String,
    /// {}
    pub values: Option<String>,
}

impl ComponentSet {
    pub fn new(id: i64, r#type: impl Into<String>) -> Self {
        ComponentSet { id: id, r#type: r#type.into(), values: None }
    }
    pub fn values(mut self, v: impl Into<String>) -> Self {
        self.values = Some(v.into());
        self
    }
}

impl Operation for ComponentSet {
    const NAME: &'static str = "component_set";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        o.str("type", &self.r#type);
        if let Some(v) = &self.values { o.json("values", v); }
        o.end()
    }
}

/// `controller_add`: A named empty controller (add actions and bindings with scene_set), or a controller for an arm's IK goal (preset 'arm') actions move (across the floor), lift, turn and - when the goal's effector has fingers - grip, bound to W S A D, R F, Z X, Space and the left mouse button, and to a game controller's sticks, right trigger and A; for a joint with a servo one axis action (`action`, default 'move') that moves its target at speed (rad/s or m/s) while its value is held (-1..1). Its actions and bindings are then the scene's data (scene_get / scene_put); controller_input sets its values while the scene runs
#[derive(Clone, Debug, Default)]
pub struct ControllerAdd {
    pub action: Option<String>,
    pub goal: Option<i64>,
    pub joint: Option<i64>,
    pub name: Option<String>,
    /// one of: arm
    pub preset: Option<String>,
    pub speed: Option<f64>,
}

impl ControllerAdd {
    pub fn new() -> Self {
        ControllerAdd { action: None, goal: None, joint: None, name: None, preset: None, speed: None }
    }
    pub fn action(mut self, v: impl Into<String>) -> Self {
        self.action = Some(v.into());
        self
    }
    pub fn goal(mut self, v: i64) -> Self {
        self.goal = Some(v);
        self
    }
    pub fn joint(mut self, v: i64) -> Self {
        self.joint = Some(v);
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn preset(mut self, v: impl Into<String>) -> Self {
        self.preset = Some(v.into());
        self
    }
    pub fn speed(mut self, v: f64) -> Self {
        self.speed = Some(v);
        self
    }
}

impl Operation for ControllerAdd {
    const NAME: &'static str = "controller_add";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.action { o.str("action", v); }
        if let Some(v) = &self.goal { o.int("goal", *v); }
        if let Some(v) = &self.joint { o.int("joint", *v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.preset { o.str("preset", v); }
        if let Some(v) = &self.speed { o.real("speed", *v); }
        o.end()
    }
}

/// `controller_input`: The values of a controller's actions while the scene runs, held until set again: a vector2 [x, y] (move: x along the floor's x, y away), an axis or a button a number, -1..1 (lift, turn, grip 0..1); the scene's first controller when no id - the UR5e's panel moves its IK goal and the arm follows
#[derive(Clone, Debug)]
pub struct ControllerInput {
    /// {action: number | [x, y]}
    pub values: String,
    pub id: Option<i64>,
}

impl ControllerInput {
    pub fn new(values: impl Into<String>) -> Self {
        ControllerInput { values: values.into(), id: None }
    }
    pub fn id(mut self, v: i64) -> Self {
        self.id = Some(v);
        self
    }
}

impl Operation for ControllerInput {
    const NAME: &'static str = "controller_input";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.json("values", &self.values);
        if let Some(v) = &self.id { o.int("id", *v); }
        o.end()
    }
}

/// `edit_redo`: Redo the step undone last. Answers what it changed, as edit_undo
#[derive(Clone, Debug, Default)]
pub struct EditRedo {
}

impl EditRedo {
    pub fn new() -> Self {
        EditRedo {  }
    }
}

impl Operation for EditRedo {
    const NAME: &'static str = "edit_redo";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `edit_undo`: Undo the last step. Answers what it changed: the objects' ids, whether the world did; undone false: nothing left to undo
#[derive(Clone, Debug, Default)]
pub struct EditUndo {
}

impl EditUndo {
    pub fn new() -> Self {
        EditUndo {  }
    }
}

impl Operation for EditUndo {
    const NAME: &'static str = "edit_undo";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `force_fire`: Fires an impulse force now in the running world, as the «Сработать» button does; a constant force acts on its own
#[derive(Clone, Debug)]
pub struct ForceFire {
    pub id: i64,
}

impl ForceFire {
    pub fn new(id: i64) -> Self {
        ForceFire { id: id }
    }
}

impl Operation for ForceFire {
    const NAME: &'static str = "force_fire";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        o.end()
    }
}

/// `graph_compile`: Export or validate document {nodes,wires} and revision. Ports use names or indices. Only apply:true replaces the graph in Edit. Pass revision to reject stale edits. Code execution requires separate authorization. The editor also accepts a literal ed.graph_compile(document={...}, apply=True) as source, returns python and mechanics, and supports undo.
#[derive(Clone, Debug, Default)]
pub struct GraphCompile {
    pub apply: Option<bool>,
    /// {}
    pub document: Option<String>,
    pub revision: Option<String>,
    pub source: Option<String>,
}

impl GraphCompile {
    pub fn new() -> Self {
        GraphCompile { apply: None, document: None, revision: None, source: None }
    }
    pub fn apply(mut self, v: bool) -> Self {
        self.apply = Some(v);
        self
    }
    pub fn document(mut self, v: impl Into<String>) -> Self {
        self.document = Some(v.into());
        self
    }
    pub fn revision(mut self, v: impl Into<String>) -> Self {
        self.revision = Some(v.into());
        self
    }
    pub fn source(mut self, v: impl Into<String>) -> Self {
        self.source = Some(v.into());
        self
    }
}

impl Operation for GraphCompile {
    const NAME: &'static str = "graph_compile";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.apply { o.bool("apply", *v); }
        if let Some(v) = &self.document { o.json("document", v); }
        if let Some(v) = &self.revision { o.str("revision", v); }
        if let Some(v) = &self.source { o.str("source", v); }
        o.end()
    }
}

/// `graph_get`: Read nodes, typed ports, sampled wires and errors. The editor also returns physical mounts, overlays, selection, focus and compact view. In the editor use id, side and index to query compatible ports, or python for assembly commands. Use graph_compile for a reversible document.
#[derive(Clone, Debug, Default)]
pub struct GraphGet {
    pub id: Option<i64>,
    pub index: Option<i64>,
    pub python: Option<bool>,
    /// one of: in, out
    pub side: Option<String>,
}

impl GraphGet {
    pub fn new() -> Self {
        GraphGet { id: None, index: None, python: None, side: None }
    }
    pub fn id(mut self, v: i64) -> Self {
        self.id = Some(v);
        self
    }
    pub fn index(mut self, v: i64) -> Self {
        self.index = Some(v);
        self
    }
    pub fn python(mut self, v: bool) -> Self {
        self.python = Some(v);
        self
    }
    pub fn side(mut self, v: impl Into<String>) -> Self {
        self.side = Some(v.into());
        self
    }
}

impl Operation for GraphGet {
    const NAME: &'static str = "graph_get";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.id { o.int("id", *v); }
        if let Some(v) = &self.index { o.int("index", *v); }
        if let Some(v) = &self.python { o.bool("python", *v); }
        if let Some(v) = &self.side { o.str("side", v); }
        o.end()
    }
}

/// `ops_list`: Look up operations by exact names or families (first word, e.g. assembly). Filters intersect. brief:true returns name, args and kind only. Omit brief for help and JSON Schema. Without filters returns the entire catalog.
#[derive(Clone, Debug, Default)]
pub struct OpsList {
    pub brief: Option<bool>,
    pub families: Option<String>,
    pub names: Option<String>,
}

impl OpsList {
    pub fn new() -> Self {
        OpsList { brief: None, families: None, names: None }
    }
    pub fn brief(mut self, v: bool) -> Self {
        self.brief = Some(v);
        self
    }
    pub fn families(mut self, v: impl Into<String>) -> Self {
        self.families = Some(v.into());
        self
    }
    pub fn names(mut self, v: impl Into<String>) -> Self {
        self.names = Some(v.into());
        self
    }
}

impl Operation for OpsList {
    const NAME: &'static str = "ops_list";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.brief { o.bool("brief", *v); }
        if let Some(v) = &self.families { o.json("families", v); }
        if let Some(v) = &self.names { o.json("names", v); }
        o.end()
    }
}

/// `relation_list`: The scene's links as one list, both ways: each {kind, from, to} - kind is the part and the key of the scene file that write it (object.parent, object.instance, goal.effector, target.camera, target.object, pattern.template, link.a, link.b, bridge.joint, bridge.battery, encoder.against, action.target - with its action -, track.object), from the object that holds it, to the object it names (0: the world). from, to, kind: only those - to gives what refers to an object
#[derive(Clone, Debug, Default)]
pub struct RelationList {
    pub from: Option<i64>,
    pub kind: Option<String>,
    pub to: Option<i64>,
}

impl RelationList {
    pub fn new() -> Self {
        RelationList { from: None, kind: None, to: None }
    }
    pub fn from(mut self, v: i64) -> Self {
        self.from = Some(v);
        self
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
    pub fn to(mut self, v: i64) -> Self {
        self.to = Some(v);
        self
    }
}

impl Operation for RelationList {
    const NAME: &'static str = "relation_list";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.from { o.int("from", *v); }
        if let Some(v) = &self.kind { o.str("kind", v); }
        if let Some(v) = &self.to { o.int("to", *v); }
        o.end()
    }
}

/// `robot_command`: Commands to the running world, not edits of the scene: a joint's target (its servo, rad or m) or velocity (its velocity motor); a servo's stiffness, damping and effort (N m or N added to its pull) - with them MIT's motor command (q, q', Kp, Kd, tau_ff): stiffness 0 and damping 0 leave the effort alone, a torque; a driver's duty (-1..1), a force's strength (a thruster's throttle), held until commanded again; a body's force and torque ([x, y, z] N, N m, world, at its centre of mass) over the next frame. Stop forgets them (the scene as authored is untouched, no undo step, no journal line). E.g. {commands: {"7": {"target": 0.8}, "23": {"force": [0, 2, 0]}}}
#[derive(Clone, Debug)]
pub struct RobotCommand {
    /// {}
    pub commands: String,
}

impl RobotCommand {
    pub fn new(commands: impl Into<String>) -> Self {
        RobotCommand { commands: commands.into() }
    }
}

impl Operation for RobotCommand {
    const NAME: &'static str = "robot_command";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.json("commands", &self.commands);
        o.end()
    }
}

/// `scene_add`: A shape as the toolbar's button adds it: in the air over a free spot, named after its shape; role: a moving body (rigid, with its collider) or a static obstacle (collider), as scene_role gives it; fixed: a rigid body held still in the world; kinematic: one that moves as its velocity and spin say and pushes what it meets, itself pushed by nothing; density: a rigid body's kg/m³ (500 unless given; a light crate 150). A cylinder's axis is its own y; rotation: Euler degrees. anchor: the point it stands on - its centre half its height above it; axis: where its own y looks (up unless given) - a face's point and normal stand it on that face, as the window's magnet «На грань» does, and a joint there takes the same anchor and axis. Position or anchor, rotation or axis
#[derive(Clone, Debug)]
pub struct SceneAdd {
    /// one of: box, sphere, cylinder, cone, plane
    pub shape: String,
    pub anchor: Option<Vec<f64>>,
    pub axis: Option<Vec<f64>>,
    pub density: Option<f64>,
    pub fixed: Option<bool>,
    pub kinematic: Option<bool>,
    pub name: Option<String>,
    pub position: Option<Vec<f64>>,
    /// one of: rigid, collider
    pub role: Option<String>,
    pub rotation: Option<Vec<f64>>,
    pub size: Option<Vec<f64>>,
}

impl SceneAdd {
    pub fn new(shape: impl Into<String>) -> Self {
        SceneAdd { shape: shape.into(), anchor: None, axis: None, density: None, fixed: None, kinematic: None, name: None, position: None, role: None, rotation: None, size: None }
    }
    pub fn anchor(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.anchor = Some(v.into());
        self
    }
    pub fn axis(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.axis = Some(v.into());
        self
    }
    pub fn density(mut self, v: f64) -> Self {
        self.density = Some(v);
        self
    }
    pub fn fixed(mut self, v: bool) -> Self {
        self.fixed = Some(v);
        self
    }
    pub fn kinematic(mut self, v: bool) -> Self {
        self.kinematic = Some(v);
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn position(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.position = Some(v.into());
        self
    }
    pub fn role(mut self, v: impl Into<String>) -> Self {
        self.role = Some(v.into());
        self
    }
    pub fn rotation(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.rotation = Some(v.into());
        self
    }
    pub fn size(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.size = Some(v.into());
        self
    }
}

impl Operation for SceneAdd {
    const NAME: &'static str = "scene_add";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("shape", &self.shape);
        if let Some(v) = &self.anchor { o.reals("anchor", v); }
        if let Some(v) = &self.axis { o.reals("axis", v); }
        if let Some(v) = &self.density { o.real("density", *v); }
        if let Some(v) = &self.fixed { o.bool("fixed", *v); }
        if let Some(v) = &self.kinematic { o.bool("kinematic", *v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.position { o.reals("position", v); }
        if let Some(v) = &self.role { o.str("role", v); }
        if let Some(v) = &self.rotation { o.reals("rotation", v); }
        if let Some(v) = &self.size { o.reals("size", v); }
        o.end()
    }
}

/// `scene_add_camera`: A camera at `eye`, looking at `target` (else the scene's centre); kind target: a target camera that always looks there - at object `at` (wherever it goes) or the point
#[derive(Clone, Debug, Default)]
pub struct SceneAddCamera {
    pub at: Option<i64>,
    pub eye: Option<Vec<f64>>,
    /// one of: free, target
    pub kind: Option<String>,
    pub name: Option<String>,
    pub target: Option<Vec<f64>>,
}

impl SceneAddCamera {
    pub fn new() -> Self {
        SceneAddCamera { at: None, eye: None, kind: None, name: None, target: None }
    }
    pub fn at(mut self, v: i64) -> Self {
        self.at = Some(v);
        self
    }
    pub fn eye(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.eye = Some(v.into());
        self
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn target(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.target = Some(v.into());
        self
    }
}

impl Operation for SceneAddCamera {
    const NAME: &'static str = "scene_add_camera";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.at { o.int("at", *v); }
        if let Some(v) = &self.eye { o.reals("eye", v); }
        if let Some(v) = &self.kind { o.str("kind", v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.target { o.reals("target", v); }
        o.end()
    }
}

/// `scene_add_force`: A force as the menu adds it: a push along its own +Y axis or a radial burst or pull, once (impulse) or all the time (constant). A force with no body is a field: it acts on the bodies whose centres are within its radius (a new directional one: 1.5 m; 0: every body) alike, whatever they weigh - strength: m/s of velocity for an impulse, m/s^2 of acceleration for a constant one; a new one stands at 'at' or in the scene centre. body: a directional force made that shape's own - its child at its centre of mass (or at 'at'), acting on it alone at the force's own point, so off the centre it turns the body; its strength is N s or N and, unless given, is sized by the body's mass (an impulse: 3 m/s of velocity; a constant one: 12 m/s^2). axis: its own +Y in the world - the way a push goes, the axis a torque turns about (else up; a face's point and its inward normal: a push into the face). space: a body's own force turns with the body (local, as a thruster on it), or keeps the world's way it had at the play (world, as a wind)
#[derive(Clone, Debug)]
pub struct SceneAddForce {
    /// one of: impulse, constant
    pub mode: String,
    /// one of: directional, radial, torque
    pub shape: String,
    pub at: Option<Vec<f64>>,
    pub axis: Option<Vec<f64>>,
    pub body: Option<i64>,
    pub name: Option<String>,
    /// m
    pub radius: Option<f64>,
    /// one of: local, world
    pub space: Option<String>,
    pub strength: Option<f64>,
}

impl SceneAddForce {
    pub fn new(mode: impl Into<String>, shape: impl Into<String>) -> Self {
        SceneAddForce { mode: mode.into(), shape: shape.into(), at: None, axis: None, body: None, name: None, radius: None, space: None, strength: None }
    }
    pub fn at(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.at = Some(v.into());
        self
    }
    pub fn axis(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.axis = Some(v.into());
        self
    }
    pub fn body(mut self, v: i64) -> Self {
        self.body = Some(v);
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn radius(mut self, v: f64) -> Self {
        self.radius = Some(v);
        self
    }
    pub fn space(mut self, v: impl Into<String>) -> Self {
        self.space = Some(v.into());
        self
    }
    pub fn strength(mut self, v: f64) -> Self {
        self.strength = Some(v);
        self
    }
}

impl Operation for SceneAddForce {
    const NAME: &'static str = "scene_add_force";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("mode", &self.mode);
        o.str("shape", &self.shape);
        if let Some(v) = &self.at { o.reals("at", v); }
        if let Some(v) = &self.axis { o.reals("axis", v); }
        if let Some(v) = &self.body { o.int("body", *v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.radius { o.real("radius", *v); }
        if let Some(v) = &self.space { o.str("space", v); }
        if let Some(v) = &self.strength { o.real("strength", *v); }
        o.end()
    }
}

/// `scene_add_light`: A light as the menu adds it: the sun high at a slant, a lamp or a spot over `at` (else the scene's centre); with `position` it stands there shining at `target` (else at `at`)
#[derive(Clone, Debug)]
pub struct SceneAddLight {
    /// one of: sun, point, spot
    pub kind: String,
    pub at: Option<Vec<f64>>,
    pub name: Option<String>,
    pub position: Option<Vec<f64>>,
    pub target: Option<Vec<f64>>,
}

impl SceneAddLight {
    pub fn new(kind: impl Into<String>) -> Self {
        SceneAddLight { kind: kind.into(), at: None, name: None, position: None, target: None }
    }
    pub fn at(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.at = Some(v.into());
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn position(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.position = Some(v.into());
        self
    }
    pub fn target(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.target = Some(v.into());
        self
    }
}

impl Operation for SceneAddLight {
    const NAME: &'static str = "scene_add_light";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("kind", &self.kind);
        if let Some(v) = &self.at { o.reals("at", v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.position { o.reals("position", v); }
        if let Some(v) = &self.target { o.reals("target", v); }
        o.end()
    }
}

/// `scene_array`: Each shape becomes the hidden template of a row of copies: count of them (5), a step apart (its width and a gap, along x). The row is an object of its own - its pattern line holds the rest (a grid, a circle, a turn a copy: scene_set); the joints hold: what hangs on them comes along (carried names it)
#[derive(Clone, Debug, Default)]
pub struct SceneArray {
    pub count: Option<i64>,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
    pub step: Option<Vec<f64>>,
}

impl SceneArray {
    pub fn new() -> Self {
        SceneArray { count: None, ids: None, step: None }
    }
    pub fn count(mut self, v: i64) -> Self {
        self.count = Some(v);
        self
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn step(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.step = Some(v.into());
        self
    }
}

impl Operation for SceneArray {
    const NAME: &'static str = "scene_array";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.count { o.int("count", *v); }
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.step { o.reals("step", v); }
        o.end()
    }
}

/// `scene_batch`: Several edits as one undo step, all or none. A step named by as - {as: "chassis", op, args} - is referred to as "$chassis" (the id it made) or "$chassis.key" (that key of its answer); "$n" is step n from 0. So one batch builds a whole robot: shapes, then the joints, drives and sensors between them, e.g. [{as: body, op: scene_add, args: {shape: box}}, {as: wheel, op: scene_add, args: {shape: cylinder}}, {op: assembly_joint, args: {a: "$wheel", b: "$body", type: hinge}}]
#[derive(Clone, Debug)]
pub struct SceneBatch {
    /// [{op: str, args: {}, as?: str}]
    pub ops: String,
}

impl SceneBatch {
    pub fn new(ops: impl Into<String>) -> Self {
        SceneBatch { ops: ops.into() }
    }
}

impl Operation for SceneBatch {
    const NAME: &'static str = "scene_batch";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.json("ops", &self.ops);
        o.end()
    }
}

/// `scene_bounds`: Measure the authored meshes of explicit entities in metres: local_size, world-axis bounds per entity and their union. No implicit children, no live poses or collider approximation.
#[derive(Clone, Debug)]
pub struct SceneBounds {
    /// [int, ...]
    pub ids: Vec<i64>,
}

impl SceneBounds {
    pub fn new(ids: impl Into<Vec<i64>>) -> Self {
        SceneBounds { ids: ids.into() }
    }
}

impl Operation for SceneBounds {
    const NAME: &'static str = "scene_bounds";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.ints("ids", &self.ids);
        o.end()
    }
}

/// `scene_collider`: A shape's collider by numbers, apart from what it looks like: the kind; a box's size, a sphere's diameter, a capsule's or a cylinder's diameter and height; its centre (offset) and turn (rotation) on the shape, in the shape's frame. What is not given stays as the collider is now (a fitted one's numbers from the geometry); fitting is off after. What it touches: trigger - a zone that touches nothing and tells what is inside it (sim_state triggers); ignores - the tags (scene_tag) of what it has no contact with. No form given (id alone, trigger, ignores) leaves the collider's form as it is, a fitted one fitted. kind convex_parts - the geometry cut into convex parts, a body that moves or stands (a convex decomposition); mesh - the geometry's own triangles on a body that stands, hollows and all, convex parts on one that moves: hulls - at most so many parts (1..64, 32), concavity - how far a part may stand out into the air, a share of the body's diagonal (0.005..0.5, 0.05); cut at once, hulls_made says how many came
#[derive(Clone, Debug)]
pub struct SceneCollider {
    pub id: i64,
    pub concavity: Option<f64>,
    /// m
    pub diameter: Option<f64>,
    /// m
    pub height: Option<f64>,
    pub hulls: Option<i64>,
    pub ignores: Option<String>,
    /// one of: box, sphere, capsule, cylinder, convex_parts, mesh
    pub kind: Option<String>,
    pub offset: Option<Vec<f64>>,
    pub rotation: Option<Vec<f64>>,
    pub size: Option<Vec<f64>>,
    pub trigger: Option<bool>,
}

impl SceneCollider {
    pub fn new(id: i64) -> Self {
        SceneCollider { id: id, concavity: None, diameter: None, height: None, hulls: None, ignores: None, kind: None, offset: None, rotation: None, size: None, trigger: None }
    }
    pub fn concavity(mut self, v: f64) -> Self {
        self.concavity = Some(v);
        self
    }
    pub fn diameter(mut self, v: f64) -> Self {
        self.diameter = Some(v);
        self
    }
    pub fn height(mut self, v: f64) -> Self {
        self.height = Some(v);
        self
    }
    pub fn hulls(mut self, v: i64) -> Self {
        self.hulls = Some(v);
        self
    }
    pub fn ignores(mut self, v: impl Into<String>) -> Self {
        self.ignores = Some(v.into());
        self
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
    pub fn offset(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.offset = Some(v.into());
        self
    }
    pub fn rotation(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.rotation = Some(v.into());
        self
    }
    pub fn size(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.size = Some(v.into());
        self
    }
    pub fn trigger(mut self, v: bool) -> Self {
        self.trigger = Some(v);
        self
    }
}

impl Operation for SceneCollider {
    const NAME: &'static str = "scene_collider";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        if let Some(v) = &self.concavity { o.real("concavity", *v); }
        if let Some(v) = &self.diameter { o.real("diameter", *v); }
        if let Some(v) = &self.height { o.real("height", *v); }
        if let Some(v) = &self.hulls { o.int("hulls", *v); }
        if let Some(v) = &self.ignores { o.json("ignores", v); }
        if let Some(v) = &self.kind { o.str("kind", v); }
        if let Some(v) = &self.offset { o.reals("offset", v); }
        if let Some(v) = &self.rotation { o.reals("rotation", v); }
        if let Some(v) = &self.size { o.reals("size", v); }
        if let Some(v) = &self.trigger { o.bool("trigger", *v); }
        o.end()
    }
}

/// `scene_delete`: Objects deleted as Del does: with everything under them, the joints and sensors they hold (scene_remove: one object, its children kept); a joint named goes alone, its links stay; the joints hold: what hangs on them comes along (carried names it)
#[derive(Clone, Debug, Default)]
pub struct SceneDelete {
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
}

impl SceneDelete {
    pub fn new() -> Self {
        SceneDelete { ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SceneDelete {
    const NAME: &'static str = "scene_delete";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `scene_describe`: The scene in words: the bodies as a tree of joints with their shapes, masses, roles and drives; sensors and where they look; the batteries - for a person or a language model building by text
#[derive(Clone, Debug, Default)]
pub struct SceneDescribe {
}

impl SceneDescribe {
    pub fn new() -> Self {
        SceneDescribe {  }
    }
}

impl Operation for SceneDescribe {
    const NAME: &'static str = "scene_describe";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `scene_duplicate`: Copies a little above the originals (Ctrl+D), or each `by` metres from its original in the world ([0,0,0]: in its place); the copies are the answer; the joints hold: what hangs on them comes along (carried names it)
#[derive(Clone, Debug, Default)]
pub struct SceneDuplicate {
    pub by: Option<Vec<f64>>,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
}

impl SceneDuplicate {
    pub fn new() -> Self {
        SceneDuplicate { by: None, ids: None }
    }
    pub fn by(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.by = Some(v.into());
        self
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SceneDuplicate {
    const NAME: &'static str = "scene_duplicate";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.by { o.reals("by", v); }
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `scene_get`: One object's block of the scene file: text, and the same read - kind, name, tags, lines (each line as its words, a number as a number); the whole file without an id, and folder - where its relative file paths (models, textures) are found ("": the program's working folder). With line: values - the count words (1) after key on the object's line that starts with the words of line, as scene_set names them (no key: right after the line's own; null: not there)
#[derive(Clone, Debug, Default)]
pub struct SceneGet {
    pub count: Option<i64>,
    pub id: Option<i64>,
    pub key: Option<String>,
    pub line: Option<String>,
}

impl SceneGet {
    pub fn new() -> Self {
        SceneGet { count: None, id: None, key: None, line: None }
    }
    pub fn count(mut self, v: i64) -> Self {
        self.count = Some(v);
        self
    }
    pub fn id(mut self, v: i64) -> Self {
        self.id = Some(v);
        self
    }
    pub fn key(mut self, v: impl Into<String>) -> Self {
        self.key = Some(v.into());
        self
    }
    pub fn line(mut self, v: impl Into<String>) -> Self {
        self.line = Some(v.into());
        self
    }
}

impl Operation for SceneGet {
    const NAME: &'static str = "scene_get";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.count { o.int("count", *v); }
        if let Some(v) = &self.id { o.int("id", *v); }
        if let Some(v) = &self.key { o.str("key", v); }
        if let Some(v) = &self.line { o.str("line", v); }
        o.end()
    }
}

/// `scene_group`: A group at the centre of the objects, their poses kept in the world (Ctrl+G); the joints hold: what hangs on them comes along (carried names it)
#[derive(Clone, Debug, Default)]
pub struct SceneGroup {
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
}

impl SceneGroup {
    pub fn new() -> Self {
        SceneGroup { ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SceneGroup {
    const NAME: &'static str = "scene_group";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `scene_import`: A model's file (OBJ, STL) as a new shape, as «Файл → Импорт…» brings it: named after the file, at its own size - a unit of the file is a metre; a file over 50 units at its largest is read as millimetres and answers scale 0.001 (scene_set shape size, or scene_scale, to change it) -, standing on the floor over a free spot; position puts its centre. A geometry only: its role (scene_role) and collider (scene_collider - convex_parts for any shape that moves) come after. A relative path is from where the program started
#[derive(Clone, Debug)]
pub struct SceneImport {
    pub file: String,
    pub name: Option<String>,
    pub position: Option<Vec<f64>>,
}

impl SceneImport {
    pub fn new(file: impl Into<String>) -> Self {
        SceneImport { file: file.into(), name: None, position: None }
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn position(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.position = Some(v.into());
        self
    }
}

impl Operation for SceneImport {
    const NAME: &'static str = "scene_import";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("file", &self.file);
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.position { o.reals("position", v); }
        o.end()
    }
}

/// `scene_list`: The objects of the scene: id, kind, name. With kind - only those: a row's kind (entity, group, array, light, camera, joint, battery, driver, sensor, force, wheel, controller, sequence), a sensor's own (encoder, imu, sonar, touch, wrench, effort, stereo), or body - an entity with the rigid role. With tag - only those marked with it (scene_tag); a row says its tags when it has any, and its parent when it hangs under one. With parent - only those right under that object (deep: anywhere under it - a chassis's wheels, their tyres): a robot walked from its root. What a plugin's field of a scene object chooses from
#[derive(Clone, Debug, Default)]
pub struct SceneList {
    pub deep: Option<bool>,
    pub kind: Option<String>,
    pub parent: Option<i64>,
    pub tag: Option<String>,
}

impl SceneList {
    pub fn new() -> Self {
        SceneList { deep: None, kind: None, parent: None, tag: None }
    }
    pub fn deep(mut self, v: bool) -> Self {
        self.deep = Some(v);
        self
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
    pub fn parent(mut self, v: i64) -> Self {
        self.parent = Some(v);
        self
    }
    pub fn tag(mut self, v: impl Into<String>) -> Self {
        self.tag = Some(v.into());
        self
    }
}

impl Operation for SceneList {
    const NAME: &'static str = "scene_list";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.deep { o.bool("deep", *v); }
        if let Some(v) = &self.kind { o.str("kind", v); }
        if let Some(v) = &self.parent { o.int("parent", *v); }
        if let Some(v) = &self.tag { o.str("tag", v); }
        o.end()
    }
}

/// `scene_mirror`: Mirror images of the objects - copies, a symmetric shape turned to stand as its image - in the plane across `normal` through `point` (none: through the centre of what their joints hang them on at the end - a car's chassis -, else the origin), with their joints seen in the mirror, those to links not copied too: one hub with its shock and wheel makes the other side's. The copies are the answer
#[derive(Clone, Debug)]
pub struct SceneMirror {
    pub normal: Vec<f64>,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
    pub point: Option<Vec<f64>>,
}

impl SceneMirror {
    pub fn new(normal: impl Into<Vec<f64>>) -> Self {
        SceneMirror { normal: normal.into(), ids: None, point: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
}

impl Operation for SceneMirror {
    const NAME: &'static str = "scene_mirror";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.reals("normal", &self.normal);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.point { o.reals("point", v); }
        o.end()
    }
}

/// `scene_move`: Objects moved by a step in the world, their angles kept (the gizmo's arrows)
#[derive(Clone, Debug)]
pub struct SceneMove {
    pub by: Vec<f64>,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
}

impl SceneMove {
    pub fn new(by: impl Into<Vec<f64>>) -> Self {
        SceneMove { by: by.into(), ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SceneMove {
    const NAME: &'static str = "scene_move";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.reals("by", &self.by);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `scene_new`: A new scene: the floor and nothing else, the play range 0..10 s (the world's duration)
#[derive(Clone, Debug, Default)]
pub struct SceneNew {
}

impl SceneNew {
    pub fn new() -> Self {
        SceneNew {  }
    }
}

impl Operation for SceneNew {
    const NAME: &'static str = "scene_new";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `scene_open`: A scene file opened (one undo step back to the scene before)
#[derive(Clone, Debug)]
pub struct SceneOpen {
    pub file: String,
}

impl SceneOpen {
    pub fn new(file: impl Into<String>) -> Self {
        SceneOpen { file: file.into() }
    }
}

impl Operation for SceneOpen {
    const NAME: &'static str = "scene_open";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("file", &self.file);
        o.end()
    }
}

/// `scene_pack`: Every model and picture the scene names by a path outside its folder - an importer's cache, a download, a scratch folder - copied with its materials into models/ beside the scene and named from there: the scene travels and outlives any cache (one undo step; the copies stay). Answers copied: each file's from and to. The scene needs a folder - opened or saved
#[derive(Clone, Debug, Default)]
pub struct ScenePack {
}

impl ScenePack {
    pub fn new() -> Self {
        ScenePack {  }
    }
}

impl Operation for ScenePack {
    const NAME: &'static str = "scene_pack";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `scene_put`: A block of the scene file in: a new object (id 0 or unused), or the one of its id replaced
#[derive(Clone, Debug)]
pub struct ScenePut {
    pub block: String,
}

impl ScenePut {
    pub fn new(block: impl Into<String>) -> Self {
        ScenePut { block: block.into() }
    }
}

impl Operation for ScenePut {
    const NAME: &'static str = "scene_put";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("block", &self.block);
        o.end()
    }
}

/// `scene_remove`: One object out, with its joints; its children keep their place in the world (scene_delete: with everything under it)
#[derive(Clone, Debug)]
pub struct SceneRemove {
    pub id: i64,
}

impl SceneRemove {
    pub fn new(id: i64) -> Self {
        SceneRemove { id: id }
    }
}

impl Operation for SceneRemove {
    const NAME: &'static str = "scene_remove";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        o.end()
    }
}

/// `scene_role`: A role given to the shapes or taken from them, as the role bar does; no `on`: switched as a click. A body a joint holds keeps its body: taking it is refused while the joint is there
#[derive(Clone, Debug)]
pub struct SceneRole {
    /// one of: rigid, collider
    pub role: String,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
    pub independent: Option<bool>,
    pub on: Option<bool>,
}

impl SceneRole {
    pub fn new(role: impl Into<String>) -> Self {
        SceneRole { role: role.into(), ids: None, independent: None, on: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn independent(mut self, v: bool) -> Self {
        self.independent = Some(v);
        self
    }
    pub fn on(mut self, v: bool) -> Self {
        self.on = Some(v);
        self
    }
}

impl Operation for SceneRole {
    const NAME: &'static str = "scene_role";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("role", &self.role);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.independent { o.bool("independent", *v); }
        if let Some(v) = &self.on { o.bool("on", *v); }
        o.end()
    }
}

/// `scene_save`: The scene saved to a file
#[derive(Clone, Debug)]
pub struct SceneSave {
    pub file: String,
}

impl SceneSave {
    pub fn new(file: impl Into<String>) -> Self {
        SceneSave { file: file.into() }
    }
}

impl Operation for SceneSave {
    const NAME: &'static str = "scene_save";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("file", &self.file);
        o.end()
    }
}

/// `scene_scale`: Objects scaled by factors along their own axes, a group's spacing too (the cubes)
#[derive(Clone, Debug)]
pub struct SceneScale {
    /// [x,y,z] | number
    pub by: String,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
}

impl SceneScale {
    pub fn new(by: impl Into<String>) -> Self {
        SceneScale { by: by.into(), ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SceneScale {
    const NAME: &'static str = "scene_scale";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.json("by", &self.by);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `scene_set`: One 'line key values' of an object's block, as in the scene file (a missing role line is added); the joints hold: what hangs on a body moved, turned or resized comes along (carried names it). line 'name' with one value renames an object of any kind - a shape, a joint, a sensor, a driver -, the name scene_get reads
#[derive(Clone, Debug)]
pub struct SceneSet {
    pub id: i64,
    pub line: String,
    pub key: Option<String>,
    /// [number|str]
    pub values: Option<String>,
}

impl SceneSet {
    pub fn new(id: i64, line: impl Into<String>) -> Self {
        SceneSet { id: id, line: line.into(), key: None, values: None }
    }
    pub fn key(mut self, v: impl Into<String>) -> Self {
        self.key = Some(v.into());
        self
    }
    pub fn values(mut self, v: impl Into<String>) -> Self {
        self.values = Some(v.into());
        self
    }
}

impl Operation for SceneSet {
    const NAME: &'static str = "scene_set";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        o.str("line", &self.line);
        if let Some(v) = &self.key { o.str("key", v); }
        if let Some(v) = &self.values { o.json("values", v); }
        o.end()
    }
}

/// `scene_set_parent`: Objects hung under `parent` - 0: the scene's root -, each kept where it stands in the world, as a drag of their rows in the Scene list does: a member of a group, a lamp on a body, a sensor moved to another body or joint. A sensor goes onto a body or a joint, the rest onto an object that is no sensor; nothing under itself or its own child
#[derive(Clone, Debug)]
pub struct SceneSetParent {
    pub parent: i64,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
}

impl SceneSetParent {
    pub fn new(parent: i64) -> Self {
        SceneSetParent { parent: parent, ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SceneSetParent {
    const NAME: &'static str = "scene_set_parent";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("parent", self.parent);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `scene_show_all`: Every hidden object shown again (Alt+H), not the templates of arrays
#[derive(Clone, Debug, Default)]
pub struct SceneShowAll {
}

impl SceneShowAll {
    pub fn new() -> Self {
        SceneShowAll {  }
    }
}

impl Operation for SceneShowAll {
    const NAME: &'static str = "scene_show_all";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `scene_suggest`: What a person most likely does next after a shape (id; none: the newest), the likeliest first - each a ready call {op, args} with a note of its rule: body (a shape that does not move yet made a rigid body - half the shapes in the journal became one), then the next shape: step (the last two alike a step apart, the next one on), mirror x|z|xz (through the body it stands on: one leg of a table gives the other three, one wheel the others; a place taken or in the air left out). share: how often the rule's guess, shown first, was the step made on the edit journal. The window shows the first over the new shape with sim_preview's forecast: Tab does it
#[derive(Clone, Debug, Default)]
pub struct SceneSuggest {
    pub count: Option<i64>,
    pub id: Option<i64>,
}

impl SceneSuggest {
    pub fn new() -> Self {
        SceneSuggest { count: None, id: None }
    }
    pub fn count(mut self, v: i64) -> Self {
        self.count = Some(v);
        self
    }
    pub fn id(mut self, v: i64) -> Self {
        self.id = Some(v);
        self
    }
}

impl Operation for SceneSuggest {
    const NAME: &'static str = "scene_suggest";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.count { o.int("count", *v); }
        if let Some(v) = &self.id { o.int("id", *v); }
        o.end()
    }
}

/// `scene_tag`: A tag - one word, 'target', 'keep' - put on objects of any kind or taken off them; no `on`: switched. scene_list {tag} finds by it, scene_get says an object's tags. For a plugin or a script to find what it is to act on
#[derive(Clone, Debug)]
pub struct SceneTag {
    pub tag: String,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
    pub on: Option<bool>,
}

impl SceneTag {
    pub fn new(tag: impl Into<String>) -> Self {
        SceneTag { tag: tag.into(), ids: None, on: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn on(mut self, v: bool) -> Self {
        self.on = Some(v);
        self
    }
}

impl Operation for SceneTag {
    const NAME: &'static str = "scene_tag";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("tag", &self.tag);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.on { o.bool("on", *v); }
        o.end()
    }
}

/// `scene_turn`: Objects turned about an axis by degrees around a pivot (no pivot: the last object's centre) - the rings
#[derive(Clone, Debug)]
pub struct SceneTurn {
    /// x|y|z|[x,y,z]
    pub axis: String,
    pub degrees: f64,
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
    pub pivot: Option<Vec<f64>>,
}

impl SceneTurn {
    pub fn new(axis: impl Into<String>, degrees: f64) -> Self {
        SceneTurn { axis: axis.into(), degrees: degrees, ids: None, pivot: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn pivot(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.pivot = Some(v.into());
        self
    }
}

impl Operation for SceneTurn {
    const NAME: &'static str = "scene_turn";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.json("axis", &self.axis);
        o.real("degrees", self.degrees);
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.pivot { o.reals("pivot", v); }
        o.end()
    }
}

/// `scene_ungroup`: The groups dissolved, their members kept where they stand (Ctrl+Shift+G); the joints hold: what hangs on them comes along (carried names it)
#[derive(Clone, Debug, Default)]
pub struct SceneUngroup {
    /// ids; none: the selection
    pub ids: Option<Vec<i64>>,
}

impl SceneUngroup {
    pub fn new() -> Self {
        SceneUngroup { ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SceneUngroup {
    const NAME: &'static str = "scene_ungroup";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `schema_get`: One kind of block of the scene file as the reader reads it: its lines (parts) - each its first word, what stands between it and its keys (lead), its keys with the form of their values and their unit. What scene_get and scene_set read and write by line and key; the very tables the scene file is read by
#[derive(Clone, Debug)]
pub struct SchemaGet {
    pub kind: String,
}

impl SchemaGet {
    pub fn new(kind: impl Into<String>) -> Self {
        SchemaGet { kind: kind.into() }
    }
}

impl Operation for SchemaGet {
    const NAME: &'static str = "schema_get";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.str("kind", &self.kind);
        o.end()
    }
}

/// `schema_list`: The kinds of block the scene file holds - world, physics, entity, group, array, light, force, camera, joint, battery, driver, sensor, wheel, controller, sequence - each with the first words of its lines; schema_get tells one's keys
#[derive(Clone, Debug, Default)]
pub struct SchemaList {
}

impl SchemaList {
    pub fn new() -> Self {
        SchemaList {  }
    }
}

impl Operation for SchemaList {
    const NAME: &'static str = "schema_list";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `sensor_models`: The tables of sensor models (data/sensors/<kind>.csv, a row per model as its datasheet states it) and the fields of each kind's datasheet: key, words, unit, range, the value of a sensor no model gave one
#[derive(Clone, Debug, Default)]
pub struct SensorModels {
    /// one of: imu, sonar, wrench, lidar, optical_flow, barometer, gnss, current
    pub kind: Option<String>,
}

impl SensorModels {
    pub fn new() -> Self {
        SensorModels { kind: None }
    }
    pub fn kind(mut self, v: impl Into<String>) -> Self {
        self.kind = Some(v.into());
        self
    }
}

impl Operation for SensorModels {
    const NAME: &'static str = "sensor_models";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.kind { o.str("kind", v); }
        o.end()
    }
}

/// `sensor_read`: What the scene's sensors read now, as the robot reads them (their datasheets' devices): no truth - the input of a controller. The scene must be running or paused
#[derive(Clone, Debug, Default)]
pub struct SensorRead {
    pub ids: Option<Vec<i64>>,
}

impl SensorRead {
    pub fn new() -> Self {
        SensorRead { ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SensorRead {
    const NAME: &'static str = "sensor_read";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `sensor_spec`: A sensor's datasheet: a model's numbers from its table, and numbers given over them (the model's name stays as where they came from; as_model says whether they still are its). Answers the datasheet
#[derive(Clone, Debug)]
pub struct SensorSpec {
    pub sensor: i64,
    pub model: Option<String>,
    /// {key: number}
    pub spec: Option<String>,
}

impl SensorSpec {
    pub fn new(sensor: i64) -> Self {
        SensorSpec { sensor: sensor, model: None, spec: None }
    }
    pub fn model(mut self, v: impl Into<String>) -> Self {
        self.model = Some(v.into());
        self
    }
    pub fn spec(mut self, v: impl Into<String>) -> Self {
        self.spec = Some(v.into());
        self
    }
}

impl Operation for SensorSpec {
    const NAME: &'static str = "sensor_spec";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("sensor", self.sensor);
        if let Some(v) = &self.model { o.str("model", v); }
        if let Some(v) = &self.spec { o.json("spec", v); }
        o.end()
    }
}

/// `sequence_add`: A sequence: an animation of objects of the scene, kept apart from them (the first one made, or `active`, is the one that plays)
#[derive(Clone, Debug, Default)]
pub struct SequenceAdd {
    pub active: Option<bool>,
    pub name: Option<String>,
}

impl SequenceAdd {
    pub fn new() -> Self {
        SequenceAdd { active: None, name: None }
    }
    pub fn active(mut self, v: bool) -> Self {
        self.active = Some(v);
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
}

impl Operation for SequenceAdd {
    const NAME: &'static str = "sequence_add";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.active { o.bool("active", *v); }
        if let Some(v) = &self.name { o.str("name", v); }
        o.end()
    }
}

/// `sequence_clear`: The objects' tracks removed from the sequence (none named: all of them)
#[derive(Clone, Debug, Default)]
pub struct SequenceClear {
    pub ids: Option<Vec<i64>>,
    pub sequence: Option<i64>,
}

impl SequenceClear {
    pub fn new() -> Self {
        SequenceClear { ids: None, sequence: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn sequence(mut self, v: i64) -> Self {
        self.sequence = Some(v);
        self
    }
}

impl Operation for SequenceClear {
    const NAME: &'static str = "sequence_clear";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.sequence { o.int("sequence", *v); }
        o.end()
    }
}

/// `sequence_delete_key`: The object's key at `time` removed (its last: its track goes); with line (and key): that field's key
#[derive(Clone, Debug)]
pub struct SequenceDeleteKey {
    pub id: i64,
    /// s
    pub time: f64,
    pub key: Option<String>,
    pub line: Option<String>,
    pub sequence: Option<i64>,
}

impl SequenceDeleteKey {
    pub fn new(id: i64, time: f64) -> Self {
        SequenceDeleteKey { id: id, time: time, key: None, line: None, sequence: None }
    }
    pub fn key(mut self, v: impl Into<String>) -> Self {
        self.key = Some(v.into());
        self
    }
    pub fn line(mut self, v: impl Into<String>) -> Self {
        self.line = Some(v.into());
        self
    }
    pub fn sequence(mut self, v: i64) -> Self {
        self.sequence = Some(v);
        self
    }
}

impl Operation for SequenceDeleteKey {
    const NAME: &'static str = "sequence_delete_key";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        o.real("time", self.time);
        if let Some(v) = &self.key { o.str("key", v); }
        if let Some(v) = &self.line { o.str("line", v); }
        if let Some(v) = &self.sequence { o.int("sequence", *v); }
        o.end()
    }
}

/// `sequence_get`: The sequences: each one's id, name, whether it is the Sequencer's and whether ▶ plays it, its playhead, length and loop, and its tracks - the object bound (lost: deleted) and its keys (time s, position m and rotation degrees on its parent)
#[derive(Clone, Debug, Default)]
pub struct SequenceGet {
    pub sequence: Option<i64>,
}

impl SequenceGet {
    pub fn new() -> Self {
        SequenceGet { sequence: None }
    }
    pub fn sequence(mut self, v: i64) -> Self {
        self.sequence = Some(v);
        self
    }
}

impl Operation for SequenceGet {
    const NAME: &'static str = "sequence_get";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.sequence { o.int("sequence", *v); }
        o.end()
    }
}

/// `sequence_key`: A key of each object at `time` (the sequence's playhead when none) where it stands now - its place and turn on its parent (one at the same time replaced); no sequence yet: one is made. The Sequencer's K. With line (and key): that field's numbers instead, as scene_set names it - a colour, a light's intensity, a servo's target (line 'drive rx', key target), a motor's duty (line bridge, key duty) - played between keys too; values: the numbers to key instead of the field's own now
#[derive(Clone, Debug, Default)]
pub struct SequenceKey {
    pub ids: Option<Vec<i64>>,
    pub interp: Option<String>,
    pub key: Option<String>,
    pub line: Option<String>,
    pub sequence: Option<i64>,
    /// s
    pub time: Option<f64>,
    pub values: Option<String>,
}

impl SequenceKey {
    pub fn new() -> Self {
        SequenceKey { ids: None, interp: None, key: None, line: None, sequence: None, time: None, values: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn interp(mut self, v: impl Into<String>) -> Self {
        self.interp = Some(v.into());
        self
    }
    pub fn key(mut self, v: impl Into<String>) -> Self {
        self.key = Some(v.into());
        self
    }
    pub fn line(mut self, v: impl Into<String>) -> Self {
        self.line = Some(v.into());
        self
    }
    pub fn sequence(mut self, v: i64) -> Self {
        self.sequence = Some(v);
        self
    }
    pub fn time(mut self, v: f64) -> Self {
        self.time = Some(v);
        self
    }
    pub fn values(mut self, v: impl Into<String>) -> Self {
        self.values = Some(v.into());
        self
    }
}

impl Operation for SequenceKey {
    const NAME: &'static str = "sequence_key";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.interp { o.str("interp", v); }
        if let Some(v) = &self.key { o.str("key", v); }
        if let Some(v) = &self.line { o.str("line", v); }
        if let Some(v) = &self.sequence { o.int("sequence", *v); }
        if let Some(v) = &self.time { o.real("time", *v); }
        if let Some(v) = &self.values { o.json("values", v); }
        o.end()
    }
}

/// `sequence_key_set`: The object's key at `time` changed: moved to new_time, its place or turn on the parent, how it goes on to the next key (interp: linear, smooth - the cubic through the keys -, step - held), its velocity - the place's slope a smooth key goes through, m/s on the parent; its Bezier handles in the curves, the key ± velocity × a third of the time to the neighbour; given, the key goes on smooth unless interp says else; the bound objects then stand where the sequence has them at its playhead. The Sequencer's curves
#[derive(Clone, Debug)]
pub struct SequenceKeySet {
    pub id: i64,
    /// s
    pub time: f64,
    pub interp: Option<String>,
    /// s
    pub new_time: Option<f64>,
    pub position: Option<Vec<f64>>,
    pub rotation: Option<Vec<f64>>,
    pub sequence: Option<i64>,
    pub velocity: Option<Vec<f64>>,
}

impl SequenceKeySet {
    pub fn new(id: i64, time: f64) -> Self {
        SequenceKeySet { id: id, time: time, interp: None, new_time: None, position: None, rotation: None, sequence: None, velocity: None }
    }
    pub fn interp(mut self, v: impl Into<String>) -> Self {
        self.interp = Some(v.into());
        self
    }
    pub fn new_time(mut self, v: f64) -> Self {
        self.new_time = Some(v);
        self
    }
    pub fn position(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.position = Some(v.into());
        self
    }
    pub fn rotation(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.rotation = Some(v.into());
        self
    }
    pub fn sequence(mut self, v: i64) -> Self {
        self.sequence = Some(v);
        self
    }
    pub fn velocity(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.velocity = Some(v.into());
        self
    }
}

impl Operation for SequenceKeySet {
    const NAME: &'static str = "sequence_key_set";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("id", self.id);
        o.real("time", self.time);
        if let Some(v) = &self.interp { o.str("interp", v); }
        if let Some(v) = &self.new_time { o.real("new_time", *v); }
        if let Some(v) = &self.position { o.reals("position", v); }
        if let Some(v) = &self.rotation { o.reals("rotation", v); }
        if let Some(v) = &self.sequence { o.int("sequence", *v); }
        if let Some(v) = &self.velocity { o.reals("velocity", v); }
        o.end()
    }
}

/// `sequence_seek`: The sequence's playhead at `time`: every object it binds to its pose there (in a line between keys, the shortest turn)
#[derive(Clone, Debug)]
pub struct SequenceSeek {
    /// s
    pub time: f64,
    pub sequence: Option<i64>,
}

impl SequenceSeek {
    pub fn new(time: f64) -> Self {
        SequenceSeek { time: time, sequence: None }
    }
    pub fn sequence(mut self, v: i64) -> Self {
        self.sequence = Some(v);
        self
    }
}

impl Operation for SequenceSeek {
    const NAME: &'static str = "sequence_seek";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.real("time", self.time);
        if let Some(v) = &self.sequence { o.int("sequence", *v); }
        o.end()
    }
}

/// `sequence_set`: The sequence's name, its loop (past its last key it starts over), whether it is the Sequencer's (active), whether ▶ plays it when active (play: its bodies led along their tracks; off: shown only, the physics its own), and its speed (its time against the clock's in ▶ and the preview: 0.5 half as fast, 2 twice; 1 as keyed)
#[derive(Clone, Debug, Default)]
pub struct SequenceSet {
    pub active: Option<bool>,
    pub r#loop: Option<bool>,
    pub name: Option<String>,
    pub play: Option<bool>,
    pub sequence: Option<i64>,
    pub speed: Option<f64>,
}

impl SequenceSet {
    pub fn new() -> Self {
        SequenceSet { active: None, r#loop: None, name: None, play: None, sequence: None, speed: None }
    }
    pub fn active(mut self, v: bool) -> Self {
        self.active = Some(v);
        self
    }
    pub fn r#loop(mut self, v: bool) -> Self {
        self.r#loop = Some(v);
        self
    }
    pub fn name(mut self, v: impl Into<String>) -> Self {
        self.name = Some(v.into());
        self
    }
    pub fn play(mut self, v: bool) -> Self {
        self.play = Some(v);
        self
    }
    pub fn sequence(mut self, v: i64) -> Self {
        self.sequence = Some(v);
        self
    }
    pub fn speed(mut self, v: f64) -> Self {
        self.speed = Some(v);
        self
    }
}

impl Operation for SequenceSet {
    const NAME: &'static str = "sequence_set";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.active { o.bool("active", *v); }
        if let Some(v) = &self.r#loop { o.bool("loop", *v); }
        if let Some(v) = &self.name { o.str("name", v); }
        if let Some(v) = &self.play { o.bool("play", *v); }
        if let Some(v) = &self.sequence { o.int("sequence", *v); }
        if let Some(v) = &self.speed { o.real("speed", *v); }
        o.end()
    }
}

/// `sim_contacts`: Last substep contacts, optionally touching ids or between ids and other in either order. 0 is the floor. Reports points, depth in m and normal force in N or null. Verification only.
#[derive(Clone, Debug, Default)]
pub struct SimContacts {
    /// [int, ...]
    pub ids: Option<Vec<i64>>,
    /// [int, ...]
    pub other: Option<Vec<i64>>,
}

impl SimContacts {
    pub fn new() -> Self {
        SimContacts { ids: None, other: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn other(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.other = Some(v.into());
        self
    }
}

impl Operation for SimContacts {
    const NAME: &'static str = "sim_contacts";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.other { o.ints("other", v); }
        o.end()
    }
}

/// `sim_impulse`: Apply one physical world-space impulse in N s to an already built dynamic rigid body addressed by scene entity id. Optional point is in world metres; omitted point applies at the centre of mass. Wakes a sleeping body; adds momentum without teleporting, resetting velocity or editing the graph. Available while playing or paused after sim_step(0). Missing or fixed bodies and malformed or nonfinite commands are refused. Returns only acceptance, not the body's pose or velocity: this is external actuation, not a sensor observation.
#[derive(Clone, Debug)]
pub struct SimImpulse {
    /// positive scene entity id
    pub body: i64,
    /// [x,y,z] N s
    pub impulse: Vec<f64>,
    /// [x,y,z] world metres
    pub point: Option<Vec<f64>>,
}

impl SimImpulse {
    pub fn new(body: i64, impulse: impl Into<Vec<f64>>) -> Self {
        SimImpulse { body: body, impulse: impulse.into(), point: None }
    }
    pub fn point(mut self, v: impl Into<Vec<f64>>) -> Self {
        self.point = Some(v.into());
        self
    }
}

impl Operation for SimImpulse {
    const NAME: &'static str = "sim_impulse";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        o.int("body", self.body);
        o.reals("impulse", &self.impulse);
        if let Some(v) = &self.point { o.reals("point", v); }
        o.end()
    }
}

/// `sim_measure`: The plots' channels measured now (the physics engine's truth, for checks): scene - energy of motion, rotation and height, momentum, angular momentum, the deepest contact; objects - each body by entity id: mass, centre, height, velocity, energy, spin, sleep, contact force; group - several bodies as one; joints - each freedom's coordinate (0: the pose the joint was made in), a servo's target, the drive's effort; goals - an IK goal's miss (mm) and turn miss (°). Each channel: id ("<id>/<quantity>"), value, unit, name (the quantity's); names: the asked objects' names by id
#[derive(Clone, Debug, Default)]
pub struct SimMeasure {
    pub goals: Option<Vec<i64>>,
    pub group: Option<Vec<i64>>,
    pub joints: Option<Vec<i64>>,
    pub objects: Option<Vec<i64>>,
    pub scene: Option<bool>,
}

impl SimMeasure {
    pub fn new() -> Self {
        SimMeasure { goals: None, group: None, joints: None, objects: None, scene: None }
    }
    pub fn goals(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.goals = Some(v.into());
        self
    }
    pub fn group(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.group = Some(v.into());
        self
    }
    pub fn joints(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.joints = Some(v.into());
        self
    }
    pub fn objects(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.objects = Some(v.into());
        self
    }
    pub fn scene(mut self, v: bool) -> Self {
        self.scene = Some(v);
        self
    }
}

impl Operation for SimMeasure {
    const NAME: &'static str = "sim_measure";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.goals { o.ints("goals", v); }
        if let Some(v) = &self.group { o.ints("group", v); }
        if let Some(v) = &self.joints { o.ints("joints", v); }
        if let Some(v) = &self.objects { o.ints("objects", v); }
        if let Some(v) = &self.scene { o.bool("scene", *v); }
        o.end()
    }
}

/// `sim_preview`: What Play would do in its first seconds, the scene untouched: a copy of it, the core's edits of ops made on the copy first (a guess of scene_suggest: what would a body made of this shape do?), a world of its own stepped as Play steps it, and the path each body of ids takes (none: every body that moves) - its place from time 0 every 1/20 s, in paths by id. A forecast: the window draws it under the next-step hint
#[derive(Clone, Debug, Default)]
pub struct SimPreview {
    pub ids: Option<Vec<i64>>,
    /// [{op, args}]
    pub ops: Option<String>,
    /// number (1, up to 5)
    pub time: Option<f64>,
}

impl SimPreview {
    pub fn new() -> Self {
        SimPreview { ids: None, ops: None, time: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
    pub fn ops(mut self, v: impl Into<String>) -> Self {
        self.ops = Some(v.into());
        self
    }
    pub fn time(mut self, v: f64) -> Self {
        self.time = Some(v);
        self
    }
}

impl Operation for SimPreview {
    const NAME: &'static str = "sim_preview";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        if let Some(v) = &self.ops { o.json("ops", v); }
        if let Some(v) = &self.time { o.real("time", *v); }
        o.end()
    }
}

/// `sim_state`: The live state: time and frame, every body's pose (position of its frame, rotation: Euler degrees [x, y, z], the turn R = Ry Rx Rz - as the scene file), velocity and spin (asleep: at rest, put to sleep; fixed: a static body; kinematic: one led by its own velocity or by a sequence), every joint's coordinates, main angle or travel, its drive's effort (N m or N) and a DC motor's current and power, every sensor's reading as the robot reads it (its datasheet's device: an IMU's accel and gyro, a sonar's distance, an encoder's count, a wrench's force and torque, a pad's force) with its probe's truth beside it, which entities touch (contacts: a, b - 0 the floor -, points, normal force N, deepest overlap m), what the world could not build (notes); frame_timing: the last 120 frames' mean wall ms in posted commands, the wait for the plugins' on_tick (controllers_ms), the step and the snapshot, and the window's painting - its frames a second, one frame's ms and the renderer, a GPU or llvmpipe (the scene runs slower than the wall clock when they pass frame_dt_ms). ids: only those bodies' poses and velocities (shapes) - no joints, sensors or contacts, a cheap read each frame. The physics engine's truth, for checks - not a robot's sensors
#[derive(Clone, Debug, Default)]
pub struct SimState {
    pub ids: Option<Vec<i64>>,
}

impl SimState {
    pub fn new() -> Self {
        SimState { ids: None }
    }
    pub fn ids(mut self, v: impl Into<Vec<i64>>) -> Self {
        self.ids = Some(v.into());
        self
    }
}

impl Operation for SimState {
    const NAME: &'static str = "sim_state";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.ids { o.ints("ids", v); }
        o.end()
    }
}

/// `sim_step`: Step N frames (1/60 s each) on pause and answer the live state, as sim_state gives it (frames 0: the scene built as play builds it, its state at time 0); state false: only the time, the frame and the frames stepped - for a client that steps often and reads what it needs by sensor_read or sim_measure; until {body, point, radius (0.3 m)}: it stops as soon as the body stands nearer the point than radius, frames the most it waits (6000: 100 s) - reached says whether it did
#[derive(Clone, Debug, Default)]
pub struct SimStep {
    pub frames: Option<i64>,
    /// bool (true)
    pub state: Option<bool>,
    /// {body: int, point: [x,y,z], radius?: m (0.3)}
    pub until: Option<String>,
}

impl SimStep {
    pub fn new() -> Self {
        SimStep { frames: None, state: None, until: None }
    }
    pub fn frames(mut self, v: i64) -> Self {
        self.frames = Some(v);
        self
    }
    pub fn state(mut self, v: bool) -> Self {
        self.state = Some(v);
        self
    }
    pub fn until(mut self, v: impl Into<String>) -> Self {
        self.until = Some(v.into());
        self
    }
}

impl Operation for SimStep {
    const NAME: &'static str = "sim_step";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.frames { o.int("frames", *v); }
        if let Some(v) = &self.state { o.bool("state", *v); }
        if let Some(v) = &self.until { o.json("until", v); }
        o.end()
    }
}

/// `sim_stop`: Stop: the scene as it was before play
#[derive(Clone, Debug, Default)]
pub struct SimStop {
}

impl SimStop {
    pub fn new() -> Self {
        SimStop {  }
    }
}

impl Operation for SimStop {
    const NAME: &'static str = "sim_stop";
    fn args_json(&self) -> String {
        json::Object::default().end()
    }
}

/// `world_get`: The world's 'world' and 'physics' lines of the scene file: text, and engines - the physics engines built in, the first the one a scene that names none runs on (physics line, key engine); gpu_engines - those this build can run on the graphics card (physics line, key gpu); plugins - the plugins of the added folders the scene runs with (line plugins). With line (world, physics): values - the count words (1) after key on that line, as scene_get reads an object's (null: not there)
#[derive(Clone, Debug, Default)]
pub struct WorldGet {
    pub count: Option<i64>,
    pub key: Option<String>,
    pub line: Option<String>,
}

impl WorldGet {
    pub fn new() -> Self {
        WorldGet { count: None, key: None, line: None }
    }
    pub fn count(mut self, v: i64) -> Self {
        self.count = Some(v);
        self
    }
    pub fn key(mut self, v: impl Into<String>) -> Self {
        self.key = Some(v.into());
        self
    }
    pub fn line(mut self, v: impl Into<String>) -> Self {
        self.line = Some(v.into());
        self
    }
}

impl Operation for WorldGet {
    const NAME: &'static str = "world_get";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.count { o.int("count", *v); }
        if let Some(v) = &self.key { o.str("key", v); }
        if let Some(v) = &self.line { o.str("line", v); }
        o.end()
    }
}

/// `world_set`: The world's 'world' and 'physics' lines, as world_get gives them (gravity, box, the play range's end 'duration' in s - 0: none -, the take's start 'record_from' in s, before it, physics engine; a missing physics line: defaults) - or one 'line key values' of them, as scene_set sets an object's: line physics, key substeps. Line plugins, no key: values - the whole list of the added folders' plugins the scene runs with (the window starts those and the ones whose components its objects carry, no other); none - the line goes
#[derive(Clone, Debug, Default)]
pub struct WorldSet {
    pub key: Option<String>,
    pub line: Option<String>,
    pub text: Option<String>,
    /// [number|str]
    pub values: Option<String>,
}

impl WorldSet {
    pub fn new() -> Self {
        WorldSet { key: None, line: None, text: None, values: None }
    }
    pub fn key(mut self, v: impl Into<String>) -> Self {
        self.key = Some(v.into());
        self
    }
    pub fn line(mut self, v: impl Into<String>) -> Self {
        self.line = Some(v.into());
        self
    }
    pub fn text(mut self, v: impl Into<String>) -> Self {
        self.text = Some(v.into());
        self
    }
    pub fn values(mut self, v: impl Into<String>) -> Self {
        self.values = Some(v.into());
        self
    }
}

impl Operation for WorldSet {
    const NAME: &'static str = "world_set";
    fn args_json(&self) -> String {
        let mut o = json::Object::default();
        if let Some(v) = &self.key { o.str("key", v); }
        if let Some(v) = &self.line { o.str("line", v); }
        if let Some(v) = &self.text { o.str("text", v); }
        if let Some(v) = &self.values { o.json("values", v); }
        o.end()
    }
}
