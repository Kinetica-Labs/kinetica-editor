// The Qt boundary for the core's JSON values.
#include "CoreJson.h"
#include <QJsonArray>
#include <cmath>

using namespace ke;

// The editor's JSON as the core's values and back (a whole number stays whole: an id).
Value coreValue(const QJsonValue& v) {
    switch (v.type()) {
    case QJsonValue::Bool: return Value(v.toBool());
    case QJsonValue::Double: {
        const double d = v.toDouble();
        return d == std::floor(d) && std::fabs(d) < 9e15 ? Value(int64_t(d)) : Value(d);
    }
    case QJsonValue::String: return Value(v.toString().toStdString());
    case QJsonValue::Array: {
        Value l = Value::list();
        for (const QJsonValue& x : v.toArray()) l.push(coreValue(x));
        return l;
    }
    case QJsonValue::Object: {
        Value m = Value::map();
        const QJsonObject o = v.toObject();
        for (auto it = o.begin(); it != o.end(); ++it) m.set(it.key().toStdString(), coreValue(it.value()));
        return m;
    }
    default: return Value();
    }
}

QJsonValue coreJson(const Value& v) {
    switch (v.type()) {
    case Value::Type::Bool: return v.truth();
    case Value::Type::Number: return v.number();
    case Value::Type::Text: return QString::fromStdString(v.text());
    case Value::Type::List: {
        QJsonArray a;
        for (const Value& x : v.items()) a.append(coreJson(x));
        return a;
    }
    case Value::Type::Map: {
        QJsonObject o;
        for (size_t k = 0; k < v.keys().size(); ++k) o.insert(QString::fromStdString(v.keys()[k]), coreJson(v.at(k)));
        return o;
    }
    default: return QJsonValue();
    }
}

QJsonObject coreAnswerJson(const Value& answer) {
    QJsonObject o = coreJson(answer).toObject();
    o.insert("ok", true);
    return o;
}
