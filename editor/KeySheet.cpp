// The keys sheet (KeySheet.h): menus walked in their order, then the window's other actions with a key, then the mouse.
#include "KeySheet.h"

#include "UiLanguage.h"

#include <QAction>
#include <QDialog>
#include <QHeaderView>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <QSet>
#include <QTreeWidget>
#include <QVBoxLayout>

namespace {

QString plain(QString text) { return text.remove('&').remove(QStringLiteral("…")).trimmed(); }

QString keysOf(const QAction* a) {
    QStringList keys;
    for (const QKeySequence& k : a->shortcuts()) keys << k.toString(QKeySequence::NativeText);
    return keys.join("  /  ");
}

// A menu's rows with a key, its submenus' too ("Вид › Управление › …" keeps the submenu's name before the command).
void addMenu(QTreeWidgetItem* group, const QMenu* menu, const QString& prefix, QSet<const QAction*>& seen) {
    for (QAction* a : menu->actions()) {
        if (a->menu()) addMenu(group, a->menu(), prefix + plain(a->menu()->title()) + " › ", seen);
        else if (!a->isSeparator() && !a->shortcuts().isEmpty() && !seen.contains(a)) {
            seen.insert(a);
            new QTreeWidgetItem(group, {prefix + plain(a->text()), keysOf(a)});
        }
    }
}

} // namespace

void showKeySheet(QWidget* window, ControlScheme scheme) {
    if (auto* open = window->findChild<QDialog*>("keySheet")) return open->raise(), open->activateWindow();
    auto* sheet = new QDialog(window);
    sheet->setObjectName("keySheet");
    sheet->setAttribute(Qt::WA_DeleteOnClose);
    sheet->setWindowTitle(uiText("Kinetica", "Клавиши"));
    auto* filter = new QLineEdit;
    filter->setObjectName("keyFilter");
    filter->setPlaceholderText(uiText("Kinetica", "Найти: команда или клавиша…"));
    filter->setClearButtonEnabled(true);
    auto* list = new QTreeWidget;
    list->setObjectName("keyList");
    list->setHeaderLabels({uiText("Kinetica", "Команда"), uiText("Kinetica", "Клавиша")});
    list->setRootIsDecorated(false);
    list->setSelectionMode(QAbstractItemView::NoSelection);
    list->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    list->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    QSet<const QAction*> seen;
    auto group = [&](const QString& title) {
        auto* g = new QTreeWidgetItem(list, {title});
        QFont bold = g->font(0);
        bold.setBold(true);
        g->setFont(0, bold);
        g->setFirstColumnSpanned(true);
        return g;
    };
    if (auto* bar = window->findChild<QMenuBar*>())
        for (QAction* top : bar->actions())
            if (top->menu()) {
                QTreeWidgetItem* g = group(plain(top->menu()->title()));
                addMenu(g, top->menu(), {}, seen);
                if (!g->childCount()) delete g;
            }
    QTreeWidgetItem* rest = group(uiText("Kinetica", "Панели и инструменты"));
    for (QAction* a : window->findChildren<QAction*>())
        if (!a->shortcuts().isEmpty() && !a->menu() && !seen.contains(a) && !plain(a->text()).isEmpty()) {
            seen.insert(a);
            new QTreeWidgetItem(rest, {plain(a->text()), keysOf(a)});
        }
    if (!rest->childCount()) delete rest;
    QTreeWidgetItem* mouse = group(uiText("Kinetica", "Мышь в 3D-виде (схема — «Вид → Управление»)"));
    for (const QString& part : cameraHint(scheme).split(" · ")) {
        const int colon = part.indexOf(": ");
        new QTreeWidgetItem(mouse, {part.mid(colon + 2), part.left(colon)});
    }
    new QTreeWidgetItem(mouse, {uiText("Kinetica", "Выбрать; ещё щелчок там же — то, что глубже"), uiText("Kinetica", "ЛКМ")});
    new QTreeWidgetItem(mouse, {uiText("Kinetica", "Добавить к выбору / убрать из него"), uiText("Kinetica", "Ctrl+ЛКМ")});
    new QTreeWidgetItem(mouse, {uiText("Kinetica", "Во время игры: тянуть тело пружиной"), uiText("Kinetica", "ЛКМ")});
    list->expandAll();
    QObject::connect(filter, &QLineEdit::textChanged, list, [list](const QString& text) {
        for (int i = 0; i < list->topLevelItemCount(); ++i) {
            QTreeWidgetItem* g = list->topLevelItem(i);
            bool any = false;
            for (int j = 0; j < g->childCount(); ++j) {
                QTreeWidgetItem* row = g->child(j);
                const bool hit = row->text(0).contains(text, Qt::CaseInsensitive) || row->text(1).contains(text, Qt::CaseInsensitive);
                row->setHidden(!hit);
                any |= hit;
            }
            g->setHidden(!any);
        }
    });
    auto* layout = new QVBoxLayout(sheet);
    layout->addWidget(filter);
    layout->addWidget(list);
    sheet->resize(560, 640);
    sheet->show();
    filter->setFocus();
}
