// Shared Python source view for graph inspection and assembly editing.
#pragma once

#include <QPlainTextEdit>

namespace graphui {

class GraphCodeView final : public QPlainTextEdit {
public:
    explicit GraphCodeView(QWidget* parent = nullptr);
};

} // namespace graphui
