// View-only graph geometry. Read sampled history without changing it.
#pragma once
#include "Viewport.h"
#include "NodeGraphPreview.h"

namespace graphui {

class GraphOverlay {
public:
    std::vector<LineLayer> build(const Document&, const Preview&, const QSet<int>& visible, const ke::Frame*,
                                 const ke::SceneGraph* scene = nullptr);
};

} // namespace graphui
