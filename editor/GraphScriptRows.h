// Scene outliner projections of code nodes. These rows never carry physics object IDs.
#pragma once

#include <QObject>
#include <QMap>
#include <QIcon>

class QTreeWidget;
class QTreeWidgetItem;

class GraphScriptRows final : public QObject {
    Q_OBJECT
public:
    using Entries = QMap<int,QPair<QString,QString>>; // node ID -> (title, source path)
    explicit GraphScriptRows(QTreeWidget* tree);
    static bool owns(const QTreeWidgetItem* item);
    void setEntries(const Entries& entries);
    void refresh();
    const QIcon& icon() const { return icon_; }
    void activate(QTreeWidgetItem* item, bool open);

signals:
    void requested(int node, bool open);
    void editorChanged();

private:
    QTreeWidget* tree_;
    Entries entries_;
    QIcon icon_;
};
