// «Сустав» (JointTool.h): the guess at the place, the two clicks or the two selected parts, the alignment, Play's forecast,
// the drawing.
#include "JointTool.h"

#include "EditorOps.h"
#include "Icons.h"
#include "JointGlyphs.h"
#include "SceneBuilder.h"
#include "UiLanguage.h"
#include "Viewport.h"

#include "math/ElementaryFunctions.h"
#include "scene/Assembly.h"
#include "scene/SceneOps.h"

#include <QAction>
#include <QActionGroup>
#include <QGuiApplication>
#include <QJsonArray>
#include <QMenu>
#include <QRegularExpression>
#include <QTimer>

#include <algorithm>
#include <cmath>

using ke::Vector3;

namespace {

const char* jointWord(ke::JointType t) {
    return t == ke::JointType::Slider ? "slider" : t == ke::JointType::Ball ? "ball" : t == ke::JointType::Fixed ? "weld" : "hinge";
}

QString jointText(ke::JointType t) {
    return t == ke::JointType::Slider ? uiText("Kinetica", "ползун") : t == ke::JointType::Ball ? uiText("Kinetica", "шар")
           : t == ke::JointType::Fixed ? uiText("Kinetica", "сварка") : uiText("Kinetica", "шарнир");
}

} // namespace

JointTool::JointTool(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent)
    : QObject(parent), ops_(ops), builder_(builder), view_(view), animation_(new QTimer(this)) {
    action_ = new QAction(svgIcon("joints/hinge", 48), uiText("Kinetica", "Сустав"), this);
    action_->setObjectName("jointTool");
    action_->setCheckable(true);
    action_->setToolTip(uiText("Kinetica", "<b>Сустав</b>: соединить две детали.<br>"
                        "Выделите две и выберите вид — сустав встанет, где они сходятся; Enter — готово, щелчок по одной из них — туда.<br>"
                        "Или наведите: центр грани — вал, ребро — петля, угол — шар; щелчок — ось, щелчок по второй детали — готово.<br>"
                        "1–7 вид, A ось, Tab перевернуть, M кто движется, Ctrl без привязки; инструмент остаётся включённым — Esc.<br>"
                        "Мотор, пружина и пределы — в карточке сустава: выделите его в дереве или в виде"));
    auto* kinds = new QMenu(view_); // the view's child: the API's ui_actions and ui_trigger find its items
    auto* kindGroup = new QActionGroup(kinds);
    const std::pair<const char*, const char*> joinKinds[] = {{"auto", uiText("Kinetica", "0  ★ по месту: центр — вал, ребро — петля, угол — шар")},
                                                             {"hinge", uiText("Kinetica", "1  Шарнир — качается")}, {"slider", uiText("Kinetica", "2  Ползун — скользит; с пружиной в карточке — амортизатор")},
                                                             {"ball", uiText("Kinetica", "3  Шар — во все стороны")}, {"weld", uiText("Kinetica", "4  Сварка — намертво")},
                                                             {"cylinder", uiText("Kinetica", "5  Цилиндрическое — крутится и скользит вдоль оси")},
                                                             {"universal", uiText("Kinetica", "6  Карданное — две оси крест-накрест")},
                                                             {"planar", uiText("Kinetica", "7  Плоское — скользит по плоскости")}};
    for (const auto& kind : joinKinds) {
        QAction* a = kinds->addAction(svgIcon(QString("joints/") + kind.first, 24), kind.second);
        a->setObjectName(QString("joint_") + kind.first);
        a->setCheckable(true);
        a->setChecked(QString(kind.first) == joinType_);
        kindGroup->addAction(a);
        connect(a, &QAction::triggered, this, [this, word = QString(kind.first)] {
            joinType_ = word;
            if (!joining_ && holdFor_ && holdFor_()) return hold(word); // a word of the command on: «На грань + Шарнир»
            if (action_->isChecked() && !joinFrom_.at.found) action_->setChecked(false); // on, nothing begun (it stays on after a
            if (!action_->isChecked()) action_->setChecked(true);                       // joint): anew - two parts selected since taken
            else redraw();
        });
    }
    QList<QAction*> batch = {kinds->addSection(uiText("Kinetica", "Все выделенные сразу"))};
    for (const bool chain : {false, true}) {
        QAction* a = kinds->addAction(chain ? uiText("Kinetica", "Связать цепочкой — по порядку выделения, первая — опора")
                                            : uiText("Kinetica", "Связать касающиеся — каждую пару, где сходятся"));
        batch.push_back(a);
        a->setObjectName(chain ? "joint_chain" : "joint_connect");
        a->setToolTip(uiText("Kinetica", "Вид — отмеченный выше (★ — шарнир); держит та деталь, что уже в механизме. Один шаг отмены"));
        connect(a, &QAction::triggered, this, [this, chain] { connectSelected(chain); });
    }
    const auto updateBatch = [this, batch] {
        const auto& ids = builder_->orderedSelection();
        const bool applicable = builder_->editing() && ids.size() >= 2 &&
            std::all_of(ids.begin(), ids.end(), [this](uint32_t id) { return ke::findEntity(builder_->graph(), id); });
        for (auto* a : batch) a->setVisible(applicable);
    };
    connect(builder_, &SceneBuilder::selectionChanged, kinds, updateBatch);
    connect(builder_, &SceneBuilder::modeChanged, kinds, updateBatch);
    connect(kinds, &QMenu::aboutToShow, kinds, updateBatch);
    updateBatch();
    action_->setMenu(kinds);
    animation_->setInterval(33);
    connect(animation_, &QTimer::timeout, this, [this] { phase_ += 0.033f, view_->setMagnetPreview(ghostLines(ghost_, phase_), glyphs_); });
    connect(action_, &QAction::toggled, this, &JointTool::setActive);
    connect(view_, &Viewport::magnetMoved, this, &JointTool::preview);
    connect(view_, &Viewport::magnetPressed, this, &JointTool::press);
    connect(view_, &Viewport::magnetReleased, this, &JointTool::release);
    connect(view_, &Viewport::magnetKey, this, &JointTool::key);
    connect(builder_, &SceneBuilder::modeChanged, this, [this] {
        if (!builder_->editing()) action_->setChecked(false);
    });
}

void JointTool::hold(const QString& kind) {
    held_ = kind;
    holding_ = true;
    action_->setChecked(!kind.isEmpty());
    holding_ = false;
    emit heldChanged(kind);
}

void JointTool::setActive(bool on) {
    if (holding_) return;
    if (!joining_ && (!held_.isEmpty() || (on && holdFor_ && holdFor_()))) return hold(on ? joinType_ : QString()); // pressed with the command on
    if (on && !builder_->editing()) {
        action_->setChecked(false);
        return emit statusMessage(uiText("Kinetica", "Сустав ставится в режиме правки — остановите сцену"));
    }
    if (on && !joining_) emit started(); // the magnet off first: then the view's mode is this tool's
    if (!on && !joining_) return;
    joining_ = on;
    joinFrom_ = JoinSnap();
    repick_ = 0;
    joinAxis_ = 0, swapMover_ = false, flip_ = false, hasLast_ = false;
    const bool pair = on && takePair();
    if (action_->isChecked() != on) action_->setChecked(on);
    view_->setMagnetMode(on);
    ghost_.clear();
    animation_->stop();
    view_->setMagnetPreview({}, {});
    if (on) view_->setFocus();
    if (pair) return redraw();
    emit statusMessage(on ? uiText("Kinetica", "Сустав: наведите на грань — центр, ребро или угол подскажут вид; или выделите две детали и включите") : QString());
}

// The selected parts joined at once (assembly_connect, the window's selection its ids in the order picked): each touching pair,
// or a chain - of the kind ticked above (★: a hinge). Made: the tool goes off.
void JointTool::connectSelected(bool chain) {
    if (!builder_->editing()) return emit statusMessage(uiText("Kinetica", "Сустав ставится в режиме правки — остановите сцену"));
    QJsonObject args{{"independent", true}, {"pattern", chain ? "chain" : "touching"}};
    if (joinType_ != "auto") args.insert("type", joinType_);
    const QJsonObject done = ops_->runNow("assembly_connect", args);
    if (done.value("ok").toBool() && action_->isChecked()) action_->setChecked(false);
    emit statusMessage(done.value("ok").toBool() ? uiText("Kinetica", "Связано. ") + done.value("note").toString()
                                                 : uiText("Kinetica", "Связать: ") + done.value("error").toString());
}

void JointTool::redraw() { showJoint(hasLast_ ? placeUnder(builder_, view_, last_) : ToolPlace()); }

// Two parts selected before the tool: the joint between them, first where they meet - assembly_joint given no place guesses
// it (between their nearest points, about the normal of the faces that meet), on a copy of the scene.
bool JointTool::takePair() {
    pair_[0] = pair_[1] = 0;
    const std::vector<uint32_t>& chosen = builder_->selection();
    if (chosen.size() != 2 || chosen[0] == chosen[1] || !ke::findEntity(builder_->graph(), chosen[0]) || !ke::findEntity(builder_->graph(), chosen[1]))
        return false;
    ke::JointVis v;
    if (!made(QJsonObject{{"a", int(chosen[0])}, {"b", int(chosen[1])}}, v)) return false;
    pair_[0] = chosen[0], pair_[1] = chosen[1];
    const Vector3 axis = ke::normalize(v.axis), side = across(axis);
    joinFrom_.at.found = true, joinFrom_.at.target = chosen[0], joinFrom_.at.point = v.anchorB, joinFrom_.at.normal = axis;
    joinFrom_.axes = {axis, side, ke::cross(axis, side)}, joinFrom_.kind = 6, joinFrom_.type = ke::JointType::Hinge;
    return true;
}

// Why the two selected parts cannot be joined - said instead of a joint that would do nothing or fight another.
QString JointTool::pairProblem() const {
    const ke::SceneGraph& g = builder_->graph();
    const ke::Entity* one = ke::findEntity(g, pair_[0]);
    const ke::Entity* two = ke::findEntity(g, pair_[1]);
    if (!one || !two) return uiText("Kinetica", "Выделенных деталей больше нет — Esc и выделите две");
    const QString a = QString::fromStdString(one->name), b = QString::fromStdString(two->name);
    const auto fixed = [](const ke::Entity& e) { return e.rigid.enabled && e.rigid.fixed; };
    if (fixed(*one) && fixed(*two))
        return QString(uiText("Kinetica", "«%1» и «%2» закреплены — сустав не сдвинет ни одну; снимите «Закреплено» у одной")).arg(a, b);
    for (const ke::JointObject& j : g.joints)
        if ((j.a == pair_[0] && j.b == pair_[1]) || (j.a == pair_[1] && j.b == pair_[0]))
            return QString(uiText("Kinetica", "«%1» и «%2» уже соединены суставом «%3» — второй их заклинит; выберите его, чтобы править"))
                .arg(a, b, QString::fromStdString(j.name));
    return QString();
}

void JointTool::joinPair(const JoinSnap& s) {
    if (const QString problem = pairProblem(); !problem.isEmpty()) return emit statusMessage(problem);
    const uint32_t a = moverOf(pair_[0], pair_[1]);
    finish(ops_->runNow("assembly_joint", joinArgs(s, a, a == pair_[0] ? pair_[1] : pair_[0])), s, s.at);
}

void JointTool::preview(QPointF pos) {
    if (!joining_) return;
    last_ = pos;
    hasLast_ = true;
    showJoint(placeUnder(builder_, view_, pos));
}

void JointTool::press(QPointF pos) {
    if (!joining_) return;
    refused_.clear(); // a new press: the refusal said, the hints again
    const ToolPlace p = placeUnder(builder_, view_, pos);
    if (!pair_[0]) return joinPress(p);
    if (p.found && (p.target == pair_[0] || p.target == pair_[1])) return joinPair(joinSnap(p)); // there, on one of the two
    emit statusMessage(uiText("Kinetica", "Сустав соединяет две выделенные детали: щёлкните одну из них, Enter — где сходятся, Esc — выйти"));
}

void JointTool::release(QPointF pos) {
    if (joining_) preview(pos);
}

void JointTool::key(int key) {
    if (!joining_) return;
    if (key == Qt::Key_Escape) { // step 2: back to step 1; step 1 or two selected parts: out
        if (!joinFrom_.at.found || pair_[0]) return action_->setChecked(false);
        joinFrom_ = JoinSnap();
        return redraw();
    }
    if ((key == Qt::Key_Return || key == Qt::Key_Enter) && pair_[0]) return joinPair(joinFrom_);
    if (key >= Qt::Key_0 && key <= Qt::Key_7)
        if (QAction* a = action_->menu()->actions().value(key - Qt::Key_0)) a->trigger();
    if (key == Qt::Key_A) ++joinAxis_;
    if (key == Qt::Key_Tab) flip_ = !flip_;
    if (key == Qt::Key_M) swapMover_ = !swapMover_;
    redraw();
}

JointTool::JoinSnap JointTool::joinSnap(const ToolPlace& p) const {
    JoinSnap s;
    s.at = p;
    if (!p.found) return s;
    s.axes = {p.normal};
    const ke::Entity* e = ke::findEntity(builder_->graph(), p.target);
    if (!e) return s;
    const ke::Quaternion q = ke::entityRotation(*e);
    const Vector3 local = q.conjugate().rotate(p.normal), unit[3] = {Vector3(1, 0, 0), Vector3(0, 1, 0), Vector3(0, 0, 1)};
    const float half[3] = {0.5f * float(e->size.x), 0.5f * float(e->size.y), 0.5f * float(e->size.z)};
    const auto world = [&](const Vector3& v) { return e->position + q.rotate(v); };
    if (e->shape == ke::ShapeKind::Cylinder) { // its axis is its own y: the side snaps onto the axis, a cap to its centre
        const Vector3 axis = q.rotate(unit[1]);
        const bool cap = std::fabs(float(local.y)) > 0.7f;
        const float along = cap ? (local.y < 0 ? -half[1] : half[1]) : float(ke::dot(q.conjugate().rotate(p.point - e->position), unit[1]));
        s.at.point = world(unit[1] * along), s.axes = {axis, across(axis), ke::cross(axis, across(axis))}, s.kind = 4;
        s.marks = {world(unit[1] * -half[1]), world(Vector3(0.0f)), world(unit[1] * half[1])};
        return s;
    }
    if (e->shape == ke::ShapeKind::Sphere) {
        s.at.point = e->position, s.type = ke::JointType::Ball, s.kind = 5, s.marks = {e->position};
        return s;
    }
    std::array<Vector3, 2> face{};
    const std::vector<SnapCandidate> candidates = snapCandidates(builder_, ops_, p, &face);
    if (e->shape == ke::ShapeKind::Box) s.axes = {p.normal, p.normal, face[0], face[1]};
    for (const SnapCandidate& c : candidates) s.marks.push_back(c.point);
    Vector3 point(0.0f);
    const SnapCandidate* best = nearestSnap(candidates, view_->gizmoView(), p.point, 24.0f, point);
    if (best && !(view_->mouseKeys() & Qt::ControlModifier)) {
        s.at.point = point, s.type = best->kind == SnapCandidate::Corner ? ke::JointType::Ball : ke::JointType::Hinge, s.kind = int(best->kind);
        s.axes.front() = best->axis;
    }
    // A round part by its collider (a wheel's model): an axis within 20° of its own is its own, the point on that axis -
    // a mesh's facet once gave a wheel a hinge 15° off, and it spun like a weathervane.
    Vector3 centre, own;
    if (!(view_->mouseKeys() & Qt::ControlModifier) && ke::roundAxis(builder_->graph(), p.target, centre, own) &&
        std::fabs(float(ke::dot(ke::normalize(s.axes.front()), own))) > std::cos(20.0f * 3.14159265f / 180.0f)) {
        s.axes.front() = ke::dot(s.axes.front(), own) < 0 ? own * -1.0f : own;
        s.at.point = centre + own * float(ke::dot(s.at.point - centre, own)), s.type = ke::JointType::Hinge;
    }
    return s;
}

Vector3 JointTool::joinAxis(const JoinSnap& s) const {
    const Vector3 a = s.axes.empty() ? s.at.normal : s.axes[size_t(joinAxis_) % s.axes.size()];
    return ke::normalize(a) * (flip_ ? -1.0f : 1.0f);
}

// The kind drawn and forecast: a cylinder's as a hinge (it also slides), a universal's as a ball (it turns two ways), a planar's
// as a slider (it slides in the plane square to the axis).
ke::JointType JointTool::joinKind(const JoinSnap& s) const {
    return joinType_ == "hinge" || joinType_ == "cylinder" ? ke::JointType::Hinge : joinType_ == "slider" || joinType_ == "planar" ? ke::JointType::Slider
           : joinType_ == "ball" || joinType_ == "universal" ? ke::JointType::Ball : joinType_ == "weld" ? ke::JointType::Fixed : s.type;
}

QJsonObject JointTool::joinArgs(const JoinSnap& s, uint32_t a, uint32_t b) const {
    return {{"independent", true}, {"a", int(a)}, {"b", int(b)}, {"type", joinWord(s)}, {"anchor", jsonOf(s.at.point)}, {"axis", jsonOf(joinAxis(s))}};
}

// The joint a click would make, made by the core on a copy of the scene (assembly_joint): its glyph and its ghost's motion
// are the scene's to be. False: no joint there.
bool JointTool::made(const QJsonObject& args, ke::JointVis& out) const {
    ke::SceneGraph copy = builder_->graph();
    ke::Value answer;
    std::string error;
    const ke::SceneOp* op = ke::findSceneOp("assembly_joint");
    if (!op || !op->edit(copy, coreValue(args), answer, error)) return false;
    const uint32_t id = uint32_t(answer["joint"].integer());
    for (const ke::JointVis& v : ke::jointVisuals(copy))
        if (v.id == id) return out = v, true;
    return false;
}

// The word assembly_joint takes: the menu's, or the place's guess.
QString JointTool::joinWord(const JoinSnap& s) const { return joinType_ == "auto" ? QString(jointWord(s.type)) : joinType_; }

QString JointTool::joinText(const JoinSnap& s) const {
    return joinType_ == "cylinder" ? uiText("Kinetica", "цилиндрическое") : joinType_ == "universal" ? uiText("Kinetica", "карданное")
           : joinType_ == "planar" ? uiText("Kinetica", "плоское") : jointText(joinKind(s));
}

// What Play will do with the joint about to be made, said before the click (the ghost shows only what the joint lets): a base
// that is no body yet becomes a fixed one; a mover that is fixed stays; gravity turns a hinge's mover only if its centre is
// off the axis and the axis is not upright, slides a slider's only along a not-level axis.
QString JointTool::playForecast(const JoinSnap& s, uint32_t second, const Vector3* centre) const {
    const uint32_t mover = moverOf(s.at.target, second), base = mover == second ? s.at.target : second;
    const ke::Entity* m = ke::findEntity(builder_->graph(), mover);
    const ke::Entity* b = ke::findEntity(builder_->graph(), base);
    if (!m || !b) return QString();
    QStringList said;
    const auto joined = [this](uint32_t id) {
        const std::vector<ke::JointObject>& all = builder_->graph().joints;
        return std::any_of(all.begin(), all.end(), [id](const ke::JointObject& j) { return j.a == id || j.b == id; });
    };
    if (!b->rigid.enabled) // the core's rule (bodiesForJoint): a new mechanism's base is fixed, a part added to one is free
        said << (joined(mover) || joined(base) ? QString(uiText("Kinetica", "«%1» — не тело: станет телом, свободным")).arg(QString::fromStdString(b->name))
                                               : QString(uiText("Kinetica", "«%1» — не тело: станет неподвижной опорой")).arg(QString::fromStdString(b->name)));
    const Vector3 g = builder_->graph().world.gravity, axis = joinAxis(s), r = (centre ? *centre : m->position) - s.at.point;
    const ke::JointType type = joinKind(s);
    const float weight = float(ke::length(g)) + 1e-6f;
    const QString name = QString::fromStdString(m->name);
    if (m->rigid.enabled && m->rigid.fixed) said << QString(uiText("Kinetica", "«%1» закреплено — двигаться не будет")).arg(name);
    else if (type == ke::JointType::Fixed) said << QString(uiText("Kinetica", "в Пуске: «%1» держится намертво")).arg(name);
    else if (type == ke::JointType::Hinge) {
        const float turn = std::fabs(float(ke::dot(axis, ke::cross(r, g)))) / weight; // the lever gravity has about the axis, m
        said << (turn > 0.01f * float(ke::maxComp(m->size)) ? QString(uiText("Kinetica", "в Пуске: «%1» качнётся вниз")).arg(name)
                 : std::fabs(float(ke::dot(axis, g))) > 0.9f * weight ? QString(uiText("Kinetica", "в Пуске стоит: ось вертикальна — тяжесть не крутит; A — другая ось, или толчок"))
                                                                       : QString(uiText("Kinetica", "в Пуске стоит: ось через центр масс — щёлкните ближе к краю детали или A — другая ось")));
    } else if (joinType_ == "planar")
        said << (std::fabs(float(ke::dot(axis, g))) < 0.95f * weight ? QString(uiText("Kinetica", "в Пуске: «%1» поедет вниз по плоскости")).arg(name)
                                                                      : QString(uiText("Kinetica", "в Пуске стоит: плоскость горизонтальна — нужен толчок")));
    else if (type == ke::JointType::Slider)
        said << (std::fabs(float(ke::dot(axis, g))) > 0.05f * weight ? QString(uiText("Kinetica", "в Пуске: «%1» поедет вниз по оси")).arg(name)
                                                                      : QString(uiText("Kinetica", "в Пуске стоит: ход горизонтален — A — другая ось, или толчок")));
    else said << QString(uiText("Kinetica", "в Пуске: «%1» повиснет, болтаясь")).arg(name);
    if (m->rigid.dynamic() && !centre && m->position.y - 0.5f * m->size.y < 0.05f) // its bottom on the floor: the floor may hold it
        said << QString(uiText("Kinetica", "«%1» стоит на полу — пол может удержать")).arg(name);
    return said.join("\n");
}

namespace {

// How far apart two shapes' boxes (turned with them) stand, m; 0 or less: they touch or overlap.
float gapOf(const ke::Entity& a, const ke::Entity& b) {
    const auto bounds = [](const ke::Entity& e, Vector3& lo, Vector3& hi) {
        const ke::Quaternion q = ke::entityRotation(e);
        lo = Vector3(1e9f), hi = Vector3(-1e9f);
        for (int k = 0; k < 8; ++k) {
            const Vector3 c = e.position + q.rotate(Vector3(k & 1 ? 0.5f : -0.5f, k & 2 ? 0.5f : -0.5f, k & 4 ? 0.5f : -0.5f) * e.size);
            lo = ke::vmin(lo, c), hi = ke::vmax(hi, c);
        }
    };
    Vector3 la, ha, lb, hb;
    bounds(a, la, ha), bounds(b, lb, hb);
    return float(ke::maxComp(ke::vmax(lb - ha, la - hb)));
}

} // namespace

JointTool::Align JointTool::alignTo(const JoinSnap& second) const {
    Align a;
    const JoinSnap& first = joinFrom_;
    if (!first.at.found || !second.at.found || second.at.target == first.at.target || second.kind == 3) return a; // a plain point: as built
    if (float(ke::length(second.at.point - first.at.point)) < 0.005f) return a; // they meet already
    const ke::Entity* one = ke::findEntity(builder_->graph(), first.at.target);
    const ke::Entity* two = ke::findEntity(builder_->graph(), second.at.target);
    if (!one || !two || gapOf(*one, *two) < 0.01f) return a; // parts that touch stand where they belong: joined as they are
    a.mover = moverOf(first.at.target, second.at.target);
    a.base = a.mover == first.at.target ? second.at.target : first.at.target;
    const JoinSnap& own = a.mover == first.at.target ? first : second;
    const JoinSnap& other = a.mover == first.at.target ? second : first;
    const Vector3 from = ke::normalize(own.at.normal), want = ke::normalize(other.at.normal) * -1.0f; // face to face
    a.turn = ke::Quaternion::fromTwoVectors(from, want);
    a.from = own.at.point, a.to = other.at.point;
    const Vector3 axis = joinAxis(first);
    a.axis = a.mover == first.at.target ? a.turn.rotate(axis) : axis;
    a.on = true;
    return a;
}

// The smaller of the two moves (a part on a base); a shape that is no body yet stays, a fixed body stays first of all; M swaps.
uint32_t JointTool::moverOf(uint32_t first, uint32_t second) const {
    const auto volume = [this](uint32_t id) {
        const ke::Entity* e = ke::findEntity(builder_->graph(), id);
        return e ? float(e->size.x * e->size.y * e->size.z) * (!e->rigid.enabled ? 1e9f : e->rigid.fixed ? 1e12f : 1.0f) : 1e12f;
    };
    const bool firstMoves = volume(first) < volume(second);
    return firstMoves != swapMover_ ? first : second;
}

void JointTool::pickJoint(uint32_t joint) {
    action_->setChecked(true);
    if (!joining_) return;
    repick_ = joint, pair_[0] = pair_[1] = 0;
    emit statusMessage(uiText("Kinetica", "Сустав: щёлкните грань, ребро или угол — его точка и ось встанут туда · Esc — отмена"));
}

void JointTool::joinPress(const ToolPlace& p) {
    if (!p.found) return;
    if (repick_) { // the card's «Указать в виде»: one click puts that joint there
        const JoinSnap s = joinSnap(p);
        const uint32_t joint = repick_;
        const bool done = builder_->placeJointAt(joint, s.at.point, joinAxis(s));
        setActive(false);
        builder_->select(joint);
        return emit statusMessage(done ? uiText("Kinetica", "Сустав перенесён") : uiText("Kinetica", "Сустав: перенести не вышло"));
    }
    if (!joinFrom_.at.found || joinFrom_.at.target == p.target) { // the first click, or the first again elsewhere on the same shape
        joinFrom_ = joinSnap(p);
        return showJoint(p);
    }
    const uint32_t mover = moverOf(joinFrom_.at.target, p.target), base = mover == p.target ? joinFrom_.at.target : p.target;
    const auto nameOf = [this](uint32_t id) {
        const ke::Entity* e = ke::findEntity(builder_->graph(), id);
        return e ? QString::fromStdString(e->name) : QString::number(id);
    };
    // Two parts joined already: a second joint would jam them - said, not made (a tester's extra click added «Шарнир 2»).
    for (const ke::JointObject& j : builder_->graph().joints)
        if ((j.a == mover && j.b == base) || (j.a == base && j.b == mover)) {
            joinFrom_ = JoinSnap();
            refused_ = QString(uiText("Kinetica", "«%1» и «%2» уже соединены суставом «%3» — второй их заклинит; выберите его, чтобы править"))
                           .arg(nameOf(mover), nameOf(base), QString::fromStdString(j.name));
            redraw();
            return emit statusMessage(refused_);
        }
    const Align align = alignTo(joinSnap(p));
    QJsonObject done;
    const JoinSnap from = joinFrom_;
    if (align.on) { // turned face to face about its own point, moved onto the other's, joined there: one undo step
        QJsonArray steps;
        if (align.turn.angle() > 1e-4f)
            steps.append(QJsonObject{{"op", "scene_turn"}, {"args", QJsonObject{{"ids", QJsonArray{int(align.mover)}}, {"axis", jsonOf(align.turn.axis())},
                                                                                {"degrees", double(align.turn.angle()) * 57.29577951}, {"pivot", jsonOf(align.from)}}}});
        steps.append(QJsonObject{{"op", "scene_move"}, {"args", QJsonObject{{"ids", QJsonArray{int(align.mover)}}, {"by", jsonOf(align.to - align.from)}}}});
        steps.append(QJsonObject{{"op", "assembly_joint"}, {"args", QJsonObject{{"independent", true}, {"a", int(align.mover)}, {"b", int(align.base)}, {"type", joinWord(joinFrom_)},
                                                                               {"anchor", jsonOf(align.to)}, {"axis", jsonOf(align.axis)}}}});
        done = ops_->runNow("scene_batch", {{"ops", steps}});
    } else {
        done = ops_->runNow("assembly_joint", joinArgs(from, mover, base));
    }
    joinFrom_ = JoinSnap();
    finish(done, from, p);
}

// The answer of the joining call in the status bar. Made: one joint, and the tool waits for the next (two selected parts:
// they are joined, the tool is done).
void JointTool::finish(const QJsonObject& done, const JoinSnap& s, const ToolPlace& p) {
    const QString note = done.value("note").toString();
    const bool ok = done.value("ok").toBool();
    emit statusMessage(ok ? uiText("Kinetica", "Соединено: ") + joinText(s) + (note.isEmpty() ? QString() : ". " + note) +
                                (pair_[0] ? QString() : uiText("Kinetica", " · следующий — щелчок, Esc — выйти"))
                          : uiText("Kinetica", "Сустав: ") + done.value("error").toString());
    if (ok && pair_[0]) setActive(false); // two selected parts: joined, done; else the tool stays on for the next, as the magnet
    else showJoint(p);
}

// What a click would make: the snap points of the face as dots, at the chosen one the joint's glyph as the scene will draw it
// (the core makes it on a copy); after the first click - or with two parts selected, at once - the part that will move going
// every way the joint lets it: the motion seen before the joint is made.
void JointTool::showJoint(const ToolPlace& p) {
    const JoinSnap hover = joinSnap(p);
    const bool pair = pair_[0], onPair = pair && p.found && (p.target == pair_[0] || p.target == pair_[1]);
    const JoinSnap& s = pair ? (onPair ? hover : joinFrom_) : joinFrom_.at.found ? joinFrom_ : hover;
    const QString problem = pair ? pairProblem() : QString();
    ke::JointVis v; // the joint the click makes, as the core makes it
    glyphs_.clear();
    ghost_.clear();
    const GizmoView view = view_->gizmoView();
    Vector3 right, up;
    view.screenAxes(right, up);
    const auto dots = [&](const std::vector<Vector3>& marks) { // a dot: a small cross, 4 px
        for (const Vector3& m : marks) {
            const float r = 4.0f * view.worldPerPixel(m);
            for (const Vector3& d : {right * r, up * r})
                glyphs_.insert(glyphs_.end(), {m.x - d.x, m.y - d.y, m.z - d.z, 0.0f, m.x + d.x, m.y + d.y, m.z + d.z, 0.0f});
        }
    };
    const bool other = !pair && joinFrom_.at.found && p.found && p.target != joinFrom_.at.target;
    uint32_t a = s.at.target, b = 0;
    if (pair) a = moverOf(pair_[0], pair_[1]), b = a == pair_[0] ? pair_[1] : pair_[0];
    else if (other) a = moverOf(joinFrom_.at.target, p.target), b = a == p.target ? joinFrom_.at.target : p.target;
    if (s.at.found && problem.isEmpty()) {
        if (!pair || onPair) dots(pair || !joinFrom_.at.found ? hover.marks : joinFrom_.marks);
        if (made(joinArgs(s, a, b), v)) {
            JointGlyphLines lines; // the glyph the joint will have in the scene, at the size it will be drawn
            appendJointGlyph(lines, v, std::max(float(v.size), 28.0f * view.worldPerPixel(s.at.point)));
            for (const auto* part : {&lines.shape, &lines.limit}) glyphs_.insert(glyphs_.end(), part->begin(), part->end());
        }
        const float size = 26.0f * view.worldPerPixel(s.at.point);
        const Vector3 eye = view.eye(), o = s.at.point;
        if (!pair && joinFrom_.at.found) { // a rubber band from the axis to the mouse, wherever it is: to the part under it, else in the air
            Vector3 to = p.point;
            if (!p.found || p.target == joinFrom_.at.target) {
                const Ray r = view_->camera().screenRay(last_, view_->size());
                const Vector3 n = view.forward();
                const float d = float(ke::dot(r.dir, n));
                to = std::fabs(d) > 1e-4f ? r.at(float(ke::dot(o - r.origin, n)) / d) : o;
            }
            appendArrow(glyphs_, o, to, eye, 0.6f * size);
        }
        if (other) dots(hover.marks); // the other part's snap points too: one of them, and the part comes to it
        const Align align = other ? alignTo(hover) : Align();
        const uint32_t mover = align.on ? align.mover : a;
        if (const ke::Entity* e = pair || other ? ke::findEntity(builder_->graph(), mover) : nullptr) {
            std::vector<Vector3> edges = ghostEdges(builder_->graph(), *e);
            if (align.on)
                for (Vector3& x : edges) x = align.to + align.turn.rotate(x - align.from); // where it will stand
            ke::JointVis moved = v; // brought face to face first: the joint where it will stand
            if (align.on) moved.anchorA = moved.anchorB = align.to, moved.frameB = ke::Quaternion::fromTwoVectors(v.axis, ke::normalize(align.axis)) * v.frameB;
            ghost_.push_back({std::move(edges), moved, false, 0.5f * float(ke::maxComp(e->size))});
        }
    }
    if (ghost_.empty()) animation_->stop(), view_->setMagnetPreview({}, glyphs_);
    else if (!animation_->isActive()) animation_->start(), view_->setMagnetPreview(ghostLines(ghost_, phase_), glyphs_);
    static const char* const kinds[] = {"центр грани", "ребро", "угол", "точка", "ось цилиндра", "центр шара", "где сходятся"};
    const QString where = s.at.found ? QString("%1 · %2").arg(uiText("Kinetica", kinds[s.kind]), joinText(s)) : QString();
    if (pair) return showPair(s, onPair, where, problem);
    QString forecastLabel;
    if (other) {
        const Align align = alignTo(hover);
        const ke::Entity* m = align.on ? ke::findEntity(builder_->graph(), align.mover) : nullptr;
        const Vector3 centre = m ? align.to + align.turn.rotate(m->position - align.from) : Vector3(0.0f);
        forecastLabel = m ? QString(uiText("Kinetica", "2/2 · щёлкните — «%1» подъедет сюда, грань к грани, и встанет на сустав"))
                                    .arg(QString::fromStdString(m->name)) + "\n" + playForecast(joinFrom_, p.target, &centre) + "\n" +
                                uiText("Kinetica", "Ctrl — соединить там, где стоят, ничего не двигая") // a tester's pendulum: its bob came over unasked
                          : QString(uiText("Kinetica", "2/2 · щёлкните — соединить, где стоят")) + "\n" + playForecast(joinFrom_, p.target) + "\n" +
                                uiText("Kinetica", "M — двигать другую · крестик детали, стоящей поодаль, — подвести её");
    }
    view_->setMagnetLabel(repick_ ? (s.at.found ? QString(uiText("Kinetica", "%1 · щёлкните — сустав встанет сюда\nA — другая ось · Tab — перевернуть · Ctrl — без привязки")).arg(where)
                                                : QString(uiText("Kinetica", "наведите на деталь — куда перенести сустав")))
                          : !joinFrom_.at.found ? (s.at.found ? QString(uiText("Kinetica", "1/2 · %1 · щёлкните — здесь ось\nA — другая ось · Tab — перевернуть · Ctrl — без привязки")).arg(where)
                                                            : QString(uiText("Kinetica", "1/2 · наведите на деталь")))
                          : other ? forecastLabel : QString(uiText("Kinetica", "2/2 · ведите на вторую деталь")));
    if (!refused_.isEmpty()) return emit statusMessage(refused_); // the refusal stays read, the label by the cursor moves on
    emit statusMessage(!joinFrom_.at.found
                           ? (s.at.found ? QString(uiText("Kinetica", "Сустав, шаг 1/2 · %1: щёлкните — здесь будет ось · 0–8 вид, A ось, Tab, Ctrl без привязки, Esc выход")).arg(where)
                                         : QString(uiText("Kinetica", "Сустав, шаг 1/2: наведите на деталь — центр грани, ребро или угол подскажут вид")))
                       : other ? QString(uiText("Kinetica", "Сустав, шаг 2/2 · %1: щёлкните — детали соединятся; призрак показывает, как пойдёт · M — двигать другую")).arg(where)
                               : QString(uiText("Kinetica", "Сустав, шаг 2/2: ведите стрелку на ВТОРУЮ деталь и щёлкните · Esc — заново")));
}

// The words for two selected parts, by the cursor and once in the status bar: what Enter or a click makes now, what Play
// will do, a warning when they stand apart, the keys muted; or why they cannot be joined.
void JointTool::showPair(const JoinSnap& s, bool onPair, const QString& where, const QString& problem) {
    const ke::Entity* one = ke::findEntity(builder_->graph(), pair_[0]);
    const ke::Entity* two = ke::findEntity(builder_->graph(), pair_[1]);
    const QString names = one && two ? QString("«%1» + «%2»").arg(QString::fromStdString(one->name), QString::fromStdString(two->name)) : QString();
    const ke::Vector2 joint = view_->gizmoView().project(s.at.point); // the mouse not in the view yet: the words by the joint
    const QPointF at = hasLast_ ? QPointF(-1, -1) : QPointF(joint.x, joint.y);
    if (!problem.isEmpty()) {
        view_->setMagnetLabel(problem + "\n" + uiText("Kinetica", "Esc — выйти"), at);
        return emit statusMessage(problem);
    }
    QStringList said{onPair ? QString(uiText("Kinetica", "%1 · щёлкните — сустав здесь")).arg(where)
                            : QString(uiText("Kinetica", "%1 · Enter — поставить")).arg(where)};
    if (!onPair) said << uiText("Kinetica", "или щёлкните грань, ребро или угол одной из двух");
    said << playForecast(s, s.at.target == pair_[0] ? pair_[1] : pair_[0]);
    const float gap = one && two ? gapOf(*one, *two) : 0.0f;
    if (gap > 0.01f) said << QString(uiText("Kinetica", "стоят поодаль на %1 см — сустав повиснет между ними")).arg(double(gap) * 100.0, 0, 'f', 0);
    said << uiText("Kinetica", "1–7 вид · A ось · Tab перевернуть · M кто движется · Esc");
    view_->setMagnetLabel(said.join("\n"), at);
    emit statusMessage(QString(uiText("Kinetica", "Сустав %1 · %2: Enter — поставить, щелчок по одной из двух — туда · 1–7 вид, A ось, Tab, M, Esc")).arg(names, where));
}
