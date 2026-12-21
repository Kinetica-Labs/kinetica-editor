// The graph assembly language describes a document. The window supplies scene and script resolution.
#pragma once
#include "NodeGraph.h"
#include <functional>

namespace graphui {

// Zero-based source blocks for the selected card and its incident wires.
struct AssemblyFocus {
    int id;
    QList<int> lines;
    QString snippet;
};
QString assemblySource(const Document& doc, AssemblyFocus* focus = nullptr);
// A wire can expose a default-hidden port. Explicitly hidden ports reject wires.
QString assemble(const QJsonObject& input, Document& result, const ke::SceneGraph& scene,
                 const std::function<QString(Document&, int)>& resolve);

} // namespace graphui
