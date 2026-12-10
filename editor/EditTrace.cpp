// The trace of an edit (EditTrace.h): the scene before and after, what changed beyond the named, a glow and a word.
#include "EditTrace.h"

#include "EditorOps.h"
#include "SceneBuilder.h"
#include "UiLanguage.h"
#include "Viewport.h"

#include "scene/Assembly.h"
#include "scene/SceneOps.h"

#include <QJsonArray>
#include <QTimer>

#include <map>

#include <set>

namespace {

const QColor kTouched(110, 205, 255); // what the edit moved along with: calm, not the selection's orange
const QColor kRefused(240, 96, 80);
constexpr int kTickMs = 40, kHoldTicks = 30, kFadeTicks = 15; // 1.2 s as it is, 0.6 s fading

// Every id the call named: what it was asked to act on is no surprise.
std::set<uint32_t> named(const QJsonObject& args) {
    std::set<uint32_t> ids;
    for (const char* key : {"id", "target", "a", "b", "body", "joint", "entity"})
        if (args.value(key).isDouble()) ids.insert(uint32_t(args.value(key).toInt()));
    for (const QJsonValue& v : args.value("ids").toArray()) ids.insert(uint32_t(v.toInt()));
    return ids;
}

bool samePlace(const ke::SceneGraph& g0, const ke::Entity& e0, const ke::SceneGraph& g1, const ke::Entity& e1) {
    ke::Vector3 p0, p1;
    ke::Quaternion q0, q1;
    ke::worldPose(g0, e0, p0, q0), ke::worldPose(g1, e1, p1, q1);
    const float turn = 1.0f - std::fabs(q0.w * q1.w + q0.x * q1.x + q0.y * q1.y + q0.z * q1.z);
    return ke::length(p1 - p0) < 1e-4f && turn < 1e-7f && ke::length(e1.size - e0.size) < 1e-4f;
}

// The operations whose own business a role is: a role they give is what was asked.
bool givesRoles(const QString& op) { return op == "scene_role" || op == "scene_add" || op == "scene_set" || op == "scene_put" || op == "scene_batch"; }

// The word for what an edit did to a shape beyond what was asked: a body made by a joint (named or not), a shape moved that
// it did not name; empty: nothing worth a word.
QString wordFor(const QString& op, bool asked, const ke::SceneGraph& g0, const ke::Entity& was, const ke::SceneGraph& g1, const ke::Entity& now) {
    if (!givesRoles(op) && !was.rigid.enabled && now.rigid.enabled) return uiText("Kinetica", now.rigid.fixed ? "стало телом, закреплено" : "стало телом");
    if (!givesRoles(op) && !was.rigid.fixed && now.rigid.fixed) return uiText("Kinetica", "закреплено");
    if (!asked && !samePlace(g0, was, g1, now)) return uiText("Kinetica", "следом");
    return {};
}

} // namespace

EditTrace::EditTrace(EditorOps* ops, SceneBuilder* builder, Viewport* view, QObject* parent)
    : QObject(parent), builder_(builder), view_(view), timer_(new QTimer(this)), last_(builder->graph()) {
    timer_->setInterval(kTickMs);
    connect(timer_, &QTimer::timeout, this, &EditTrace::fade);
    ops->addListener([this, ops](const QString&, const QString& name, const QJsonObject& args, const QJsonObject& answer, bool query) {
        if (name == "sim_play" || name == "sim_stop") return status(); // the status is the edited graph's: gone at ▶, back at ■
        if (query || ops->kind(name) != "edit") return;
        edited(name, args, answer);
    });
}

void EditTrace::edited(const QString& op, const QJsonObject& args, const QJsonObject& answer) {
    const ke::SceneGraph& now = builder_->graph();
    const std::set<uint32_t> asked = named(args);
    view_->clearDrawings("trace:"), keys_.clear(), timer_->stop();
    const auto mark = [&](uint32_t id, const QString& words, const QColor& colour, float glow) {
        const ke::Entity* e = ke::findEntity(now, id);
        if (!e) return;
        Viewport::Drawing halo, label; // the shape's silhouette glowing, and one word over it on a plate
        halo.object = id, halo.glow = glow, halo.colour = colour;
        label.object = id, label.text = words, label.space = Viewport::Drawing::Space::Label, label.size = 10;
        label.at = ke::Vector3(0.0f, 0.5f * e->size.y + 0.08f, 0.0f), label.colour = colour, label.background = QColor(20, 22, 28, 190);
        for (auto& [key, d] : {std::pair<QString, Viewport::Drawing*>{"trace:glow " + QString::number(id), &halo}, {"trace:word " + QString::number(id), &label}})
            view_->setDrawing(key, *d), keys_.push_back(key);
    };
    if (!answer.value("ok").toBool()) { // a refusal: its words at what it is about, until the next edit
        if (!asked.empty() && builder_->editing()) mark(*asked.begin(), answer.value("error").toString(), kRefused, 0.0f);
        return;
    }
    if (!asked.empty() && builder_->editing())
        for (const ke::Entity& e : now.entities)
            if (const ke::Entity* was = ke::findEntity(last_, e.id))
                if (const QString words = wordFor(op, asked.count(e.id) > 0, last_, *was, now, e); !words.isEmpty()) mark(e.id, words, kTouched, 0.8f);
    last_ = now;
    if (!keys_.empty() && answer.value("ok").toBool()) tick_ = 0, timer_->start();
    status();
}

// The state that stays while it is so, as a CAD's mates show theirs: a joint whose two frames part (assembly_check's
// joint_apart) red at its point with how far, until it meets again; a drive too weak for its load (joint_weak) red at its
// point with the torque it needs and gives; a link over 20 000 times lighter than its neighbour (mass_ratio) red over it; a free
// body with no collider (no_collider) red over it - it falls through everything; a wheel hinged off its own axis (wheel_axis)
// red at its joint. Bodies inside each other are not shown: measured, one
// robot's links never touch each other and Box3D parts free bodies at under 5 m/s - nothing flies apart.
void EditTrace::status() {
    view_->clearDrawings("status:");
    if (!builder_->editing()) return;
    const ke::SceneGraph& g = builder_->graph();
    ke::Value found = ke::Value::map();
    std::string error;
    if (!ke::findSceneOp("assembly_check")->query(g, ke::Value::map(), found, error)) return;
    const auto say = [this](const QString& key, const ke::Vector3& at, float above, const QString& words) { // a red dot and its words
        Viewport::Drawing dot, label;
        dot.points = {at}, dot.colour = kRefused, dot.size = 12;
        label.text = words, label.space = Viewport::Drawing::Space::Label, label.at = at + ke::Vector3(0.0f, above, 0.0f), label.size = 10;
        label.colour = kRefused, label.background = QColor(20, 22, 28, 200), label.leader = true, label.leaderPoint = at;
        view_->setDrawing(key + " dot", std::move(dot)), view_->setDrawing(key, std::move(label));
    };
    std::map<uint32_t, std::pair<bool, double>> worst; // a joint: its largest part off - a travel (mm) before a turn (degrees)
    for (const ke::Value& p : found["problems"].items()) {
        if (p["kind"].text("") != "joint_apart") continue;
        const bool travel = p["dof"].text("").rfind("t", 0) == 0;
        const double off = std::fabs(p["off"].number(0)) * (travel ? 1000.0 : 180.0 / 3.14159265358979);
        auto& [wasTravel, most] = worst.emplace(uint32_t(p["id"].integer()), std::make_pair(travel, off)).first->second;
        if ((travel && !wasTravel) || (travel == wasTravel && off > most)) wasTravel = travel, most = off;
    }
    // A driven turn too weak for what hangs on it: before ▶, the torque it needs and the most it gives, at its point.
    for (const ke::Value& p : found["problems"].items()) {
        if (p["kind"].text("") != "joint_weak") continue;
        const ke::JointObject* j = ke::findJoint(g, uint32_t(p["id"].number(0)));
        if (!j) continue;
        ke::Vector3 at, axis;
        ke::jointWorldFrame(g, *j, at, axis);
        say("status:weak " + QString::number(j->id), at, 0.1f, QString(uiText("Kinetica", "«%1» не поднимет: нужно %2 Н·м, привод даёт %3"))
                .arg(QString::fromStdString(j->name)).arg(p["off"].number(0), 0, 'f', 1).arg(p["most"].number(0), 0, 'f', 1));
    }
    // A link far lighter than the one it holds: thrown about at ▶ - said over it.
    for (const ke::Value& p : found["problems"].items()) {
        if (p["kind"].text("") != "mass_ratio") continue;
        const ke::Entity* light = ke::findEntity(g, uint32_t(p["with"].number(0)));
        if (!light) continue;
        ke::Vector3 at;
        ke::Quaternion turn;
        ke::worldPose(g, *light, at, turn);
        say("status:ratio " + QString::number(light->id), at, 0.12f, QString(uiText("Kinetica", "«%1» легче соседа в %2 раз — на «Пуске» его швырнёт"))
                .arg(QString::fromStdString(light->name)).arg(p["off"].number(0), 0, 'f', 0));
    }
    // A component's object fields left unchosen (a ref with no default): said over its object before ▶ - a tester's
    // «Следование за кубом» with six empty fields ran into a Python traceback at ▶, the reason never named.
    for (const ke::Entity& e : g.entities) {
        QStringList missing, owner;
        for (const ke::PluginComponent& comp : e.components) {
            const QJsonObject schema = builder_->componentType(comp.type), fields = schema.value("fields").toObject();
            for (auto it = fields.begin(); it != fields.end(); ++it) {
                const QJsonObject f = it.value().toObject();
                const auto at = std::find_if(comp.values.begin(), comp.values.end(), [&](const auto& kv) { return kv.first == it.key().toStdString(); });
                if (f.contains("ref") && !f.contains("default") && (at == comp.values.end() || at->second.empty() || at->second == "0"))
                    missing << f.value("label").toString(it.key());
            }
            if (!missing.isEmpty() && owner.isEmpty()) owner << schema.value("label").toString(QString::fromStdString(comp.type));
        }
        if (missing.isEmpty()) continue;
        ke::Vector3 at;
        ke::Quaternion turn;
        ke::worldPose(g, e, at, turn);
        say("status:refs " + QString::number(e.id), at, 0.5f * e.size.y + 0.2f,
            QString(uiText("Kinetica", "«%1»: не выбрано — %2; выберите в карточке")).arg(owner.join(", "), missing.join(", ")));
    }
    // A wheel hinged off its own axis spins like a weathervane - said at the joint, before ▶ (wheel_axis).
    for (const ke::Value& p : found["problems"].items()) {
        if (p["kind"].text("") != "wheel_axis") continue;
        const ke::JointObject* j = ke::findJoint(g, uint32_t(p["id"].number(0)));
        const ke::Entity* wheel = ke::findEntity(g, uint32_t(p["with"].number(0)));
        if (!j || !wheel) continue;
        ke::Vector3 at, axis;
        ke::jointWorldFrame(g, *j, at, axis);
        say("status:wheel " + QString::number(j->id), at, 0.15f,
            QString(uiText("Kinetica", "«%1» крутится не вокруг своей оси (%2°) — не покатится")).arg(QString::fromStdString(wheel->name)).arg(p["off"].number(0) * 180 / 3.14159265, 0, 'f', 0));
    }
    // A free body nothing can touch: it falls through everything at ▶ - said over it, before.
    for (const ke::Value& p : found["problems"].items()) {
        if (p["kind"].text("") != "no_collider") continue;
        const ke::Entity* body = ke::findEntity(g, uint32_t(p["id"].number(0)));
        if (!body) continue;
        ke::Vector3 at;
        ke::Quaternion turn;
        ke::worldPose(g, *body, at, turn);
        say("status:loose " + QString::number(body->id), at, 0.5f * body->size.y + 0.12f,
            QString(uiText("Kinetica", "«%1» без коллайдера — на «Пуске» упадёт сквозь всё")).arg(QString::fromStdString(body->name)));
    }
    for (const auto& [id, part] : worst) {
        const ke::JointObject* j = ke::findJoint(g, id);
        if (!j) continue;
        ke::Vector3 at, axis;
        ke::jointWorldFrame(g, *j, at, axis);
        say("status:joint " + QString::number(id), at, 0.1f, QString(uiText("Kinetica", "«%1» разошёлся на %2 %3")).arg(QString::fromStdString(j->name))
                .arg(part.second, 0, 'f', 0).arg(part.first ? uiText("Kinetica", "мм") : "°"));
    }
}

void EditTrace::fade() {
    if (++tick_ < kHoldTicks) return;
    const float left = 1.0f - float(tick_ - kHoldTicks) / kFadeTicks;
    if (left <= 0) {
        timer_->stop(), view_->clearDrawings("trace:"), keys_.clear();
        return;
    }
    for (const QString& key : keys_)
        if (const Viewport::Drawing* d = view_->drawing(key)) {
            Viewport::Drawing faded = *d;
            faded.opacity = left;
            view_->setDrawing(key, std::move(faded));
        }
}
