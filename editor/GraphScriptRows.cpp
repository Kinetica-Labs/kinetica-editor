// Keep one script list in the scene inspector across tree rebuilds and editor changes.
#include "GraphScriptRows.h"
#include "CodeEditor.h"
#include "Icons.h"
#include "UiLanguage.h"

#include <QFileInfo>
#include <QSignalBlocker>
#include <QStyle>
#include <QTreeWidget>

namespace {
constexpr int graphRole = Qt::UserRole + 27;
}

GraphScriptRows::GraphScriptRows(QTreeWidget* tree) : QObject(tree), tree_(tree) {
    connect(tree,&QTreeWidget::itemDoubleClicked,this,[this](QTreeWidgetItem* item,int) {
        activate(item,true);
    });
}

bool GraphScriptRows::owns(const QTreeWidgetItem* item) {
    return item && item->data(0,graphRole).isValid();
}

void GraphScriptRows::activate(QTreeWidgetItem* item, bool open) {
    if (!owns(item)) return;
    const int id = item->data(0,graphRole).toInt();
    if (id) emit requested(id,open);
}

void GraphScriptRows::setEntries(const Entries& entries) {
    if (entries == entries_) return;
    entries_ = entries;
    refresh();
}

void GraphScriptRows::refresh() {
    const QSignalBlocker guard(tree_);
    auto* group = tree_->topLevelItem(0);
    bool expanded = true;
    if (owns(group)) {
        expanded = group->isExpanded();
        delete tree_->takeTopLevelItem(0);
    }
    if (entries_.isEmpty()) return;
    const auto editor = codeEditorShortcut();
    icon_ = editor.icon.isNull() ? tree_->style()->standardIcon(QStyle::SP_FileIcon) : editor.icon;
    group = new QTreeWidgetItem;
    tree_->insertTopLevelItem(0,group);
    group->setData(0,graphRole,0);
    group->setFirstColumnSpanned(true);
    group->setIcon(0,svgIcon("tools/graph",22));
    group->setText(0,uiText("Kinetica","Скрипты графа"));
    group->setFlags(Qt::ItemIsEnabled);
    for (auto it = entries_.cbegin(); it != entries_.cend(); ++it) {
        const auto& [name,path] = it.value();
        auto* item = new QTreeWidgetItem(group);
        item->setData(0,graphRole,it.key());
        item->setFirstColumnSpanned(true);
        item->setIcon(0,icon_);
        item->setText(0,name + " · " + QFileInfo(path).fileName());
        item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
        item->setToolTip(0,QString(uiText("Kinetica","Щелчок — показать узел. Двойной щелчок — открыть в %1.")).arg(editor.label) + "\n" + path);
    }
    group->setExpanded(expanded);
    emit editorChanged();
}
