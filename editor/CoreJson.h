// Conversion shared by the Qt operation server and the optional offline graph host.
#pragma once
#include "core/Value.h"
#include <QJsonObject>
ke::Value coreValue(const QJsonValue& v);
QJsonValue coreJson(const ke::Value& v);
QJsonObject coreAnswerJson(const ke::Value& answer);
