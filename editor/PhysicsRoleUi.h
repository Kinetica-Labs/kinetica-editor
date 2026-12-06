#pragma once
// Shared presentation of the two physical components attached to a shape.
#include "Icons.h"

bool roleEnabled(const ke::Entity& e, RoleIcon role);
QString roleName(RoleIcon role);           // "Твёрдое", "Коллайдер"
QString roleTitle(RoleIcon role);          // the card's title: "Твёрдое тело", "Коллайдер" ...
QString roleTip(RoleIcon role);            // one sentence: what the component does

struct BodyMotionChoice {
    const char* word;
    const char* label;
    const char* description;
    const char* iconPath;
};
extern const BodyMotionChoice kBodyMotions[3]; // inspector values 0, 1, 2

extern const ke::ColliderKind kColliderTiles[8]; // menu and inspector order
QString colliderName(ke::ColliderKind kind);
QString colliderTip(ke::ColliderKind kind);
