// The same physical component labels and explanations in the toolbar, inspector and scene tree.
#include "PhysicsRoleUi.h"
#include "UiLanguage.h"
#include "scene/SceneActions.h"

using ke::ColliderKind;

const BodyMotionChoice kBodyMotions[3] = {
    {"dynamic", QT_TRANSLATE_NOOP("Kinetica", "динамическое"),
     QT_TRANSLATE_NOOP("Kinetica", "Динамическое — движет физика"), ":/app/icons/body-dynamic.png"},
    {"kinematic", QT_TRANSLATE_NOOP("Kinetica", "кинематическое"),
     QT_TRANSLATE_NOOP("Kinetica", "Кинематическое — заданное движение"), ":/app/icons/body-kinematic.png"},
    {"static", QT_TRANSLATE_NOOP("Kinetica", "статическое"),
     QT_TRANSLATE_NOOP("Kinetica", "Статическое — неподвижно"), ":/app/icons/body-static.png"},
};

namespace {
const char* kTips[] = {
    QT_TRANSLATE_NOOP("Kinetica", "Твёрдое тело: не гнётся; падает, сталкивается, катится (сталкивается своим коллайдером)"),
    QT_TRANSLATE_NOOP("Kinetica", "Коллайдер: чем форма сталкивается. Один — неподвижное препятствие; вместе с «Твёрдым» — движущееся тело"),
};
const char* kColliderTips[] = {
    QT_TRANSLATE_NOOP("Kinetica", "Авто: сталкивается самой формой — коробка для куба, шар для сферы, оболочка для остального"),
    QT_TRANSLATE_NOOP("Kinetica", "Коробка: самый быстрый коллайдер; ящики, стены, всё прямоугольное"),
    QT_TRANSLATE_NOOP("Kinetica", "Сфера: катится; мячи, камни, всё круглое"),
    QT_TRANSLATE_NOOP("Kinetica", "Капсула: цилиндр с полусферами на концах; персонажи, бочки, бутылки, звенья руки"),
    QT_TRANSLATE_NOOP("Kinetica", "Выпуклая оболочка: форма, натянутая как плёнка на геометрию, без вмятин"),
    QT_TRANSLATE_NOOP("Kinetica", "Цилиндр: круглый цилиндр по оси y (многогранник из 24 граней) — колёса, валы, стаканы"),
    QT_TRANSLATE_NOOP("Kinetica", "Сетка: сами треугольники геометрии, со впадинами — трасса, рельеф, комната; у движущегося тела — сетка, разрезанная на выпуклые части"),
    QT_TRANSLATE_NOOP("Kinetica", "Выпуклые части: геометрия любой сложности, разрезанная на выпуклые куски — впадины и проёмы целы, тело движется или стоит")};
static_assert(sizeof(kColliderTips) / sizeof(kColliderTips[0]) == int(ColliderKind::ConvexParts) + 1, "a tip for every collider kind");

} // namespace

QString roleName(RoleIcon role) {
    const char* names[] = {uiText("Kinetica", "Твёрдое"), uiText("Kinetica", "Коллайдер")};
    return names[int(role)];
}

QString roleTitle(RoleIcon role) {
    const char* titles[] = {uiText("Kinetica", "Твёрдое тело"), uiText("Kinetica", "Коллайдер")};
    return titles[int(role)];
}

QString roleTip(RoleIcon role) { return uiText("Kinetica", kTips[int(role)]); }

// The icons are the core's roles, in the same order (ke::Role).
bool roleEnabled(const ke::Entity& e, RoleIcon role) { return ke::hasRole(e, ke::Role(int(role))); }

const ColliderKind kColliderTiles[] = {ColliderKind::Auto, ColliderKind::Box, ColliderKind::Sphere, ColliderKind::Capsule, ColliderKind::Cylinder,
                                       ColliderKind::ConvexHull, ColliderKind::ConvexParts, ColliderKind::Mesh};

QString colliderName(ColliderKind k) {
    static const char* names[] = {uiText("Kinetica", "Авто"), uiText("Kinetica", "Коробка"), uiText("Kinetica", "Сфера"), uiText("Kinetica", "Капсула"), uiText("Kinetica", "Выпуклая оболочка"), uiText("Kinetica", "Цилиндр"), uiText("Kinetica", "Сетка треугольников"), uiText("Kinetica", "Выпуклые части")};
    return names[int(k)];
}

QString colliderTip(ColliderKind kind) { return uiText("Kinetica", kColliderTips[int(kind)]); }
