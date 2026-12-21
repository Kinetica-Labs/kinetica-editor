// The scene builder's two tabs (see SceneBuilder.h): building the widgets, and copying between the
// scene graph and the widgets. The editing logic is in SceneBuilder.cpp, the collider wireframes in
// SceneBuilderColliders.cpp, several selected objects in SceneBuilderMulti.cpp. The scene list is a
// tree: a group holds its members, an array its hidden template; ⧉ marks instances and their master.
#include "SceneBuilder.h"
#include "ApiConsole.h"
#include "CodeEditor.h"
#include "GraphScriptRows.h"
#include "NumberField.h"
#include "UiLanguage.h"
#include "scene/SceneOps.h"
#include "scene/Collider.h"
#include "scene/SceneActions.h"
#include "scene/SceneEdits.h"

#include "IkSolverView.h"
#include "scene/Assembly.h"
#include "TexturePanel.h"
#include "WorldPanel.h"

#include "InspectorWidgets.h"
#include "ManyPanels.h"
#include "ObjectInspector.h"
#include "PhysicsRoleUi.h"

#include <algorithm>
#include <functional>
#include <QPainter>
#include <QStyledItemDelegate>
#include <QAction>
#include <QApplication>
#include <QScopedValueRollback>
#include <QBoxLayout>
#include <QCheckBox>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QClipboard>
#include <QComboBox>
#include <QColorDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QMenu>
#include <QPushButton>
#include <QScrollArea>
#include <QStyle>
#include <QSettings>
#include <QShortcut>
#include <QSignalBlocker>
#include <QStandardItemModel>
#include <QToolButton>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QTimer>
#include <QKeyEvent>
#include <QFrame>

#include <map>
#include <set>
#include <utility>

using namespace ke;

namespace {

// What the thing is
constexpr int kPluginComponentRole = Qt::UserRole + 1;

// What the thing is, in words, for the scene list: "Куб 1 — твёрдое, коллайдер".
QString rolesText(const Entity& e) {
    QStringList roles;
    for (int k = 0; k < int(RoleIcon::Count); ++k)
        if (roleEnabled(e, RoleIcon(k))) roles << roleName(RoleIcon(k)).toLower();
    if (e.rigid.enabled && e.rigid.fixed) roles.replaceInStrings(uiText("Kinetica", "твёрдое"), uiText("Kinetica", "неподвижное"));
    else if (e.rigid.enabled && e.rigid.kinematic) roles.replaceInStrings(uiText("Kinetica", "твёрдое"), uiText("Kinetica", "кинематическое"));
    if (!e.rigid.enabled && e.collider.enabled) roles.replaceInStrings(uiText("Kinetica", "коллайдер"), uiText("Kinetica", "препятствие"));
    if (e.emission.enabled) roles << QString(uiText("Kinetica", "Излучение")).toLower();
    const QString name = QString::fromStdString(e.name);
    return roles.isEmpty() ? name : name + " — " + roles.join(", ");
}

// A row of the scene list: its name whole, what it is («— твёрдое, коллайдер») after it in a quieter colour; a narrow
// list shortens the words, never the name (an audit read «Кубик жёлтый — твёрдое, кол…» and lost what the row was).
class NameFirst : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    void paint(QPainter* p, const QStyleOptionViewItem& option, const QModelIndex& index) const override {
        QStyleOptionViewItem o(option);
        initStyleOption(&o, index);
        const QString text = o.text;
        const int cut = index.column() == 0 ? int(text.indexOf(" — ")) : -1;
        if (cut < 0) return QStyledItemDelegate::paint(p, option, index);
        o.text.clear();
        const QWidget* w = o.widget;
        QStyle* style = w ? w->style() : QApplication::style();
        style->drawControl(QStyle::CE_ItemViewItem, &o, p, w);
        const QRect r = style->subElementRect(QStyle::SE_ItemViewItemText, &o, w).adjusted(2, 0, -2, 0);
        const QFontMetrics fm(o.font);
        const QString name = fm.elidedText(text.left(cut), Qt::ElideRight, r.width());
        const QColor ink = o.palette.color(o.state & QStyle::State_Selected ? QPalette::HighlightedText : QPalette::Text);
        p->save();
        p->setFont(o.font);
        p->setPen(ink);
        p->drawText(r, Qt::AlignVCenter | Qt::AlignLeft, name);
        const int used = fm.horizontalAdvance(name);
        if (used < r.width()) {
            QColor quiet = ink;
            quiet.setAlphaF(0.55);
            p->setPen(quiet);
            const QRect rest = r.adjusted(used, 0, 0, 0);
            p->drawText(rest, Qt::AlignVCenter | Qt::AlignLeft, fm.elidedText(text.mid(cut), Qt::ElideRight, rest.width()));
        }
        p->restore();
    }
};

QVBoxLayout* column(QWidget* w, int margin) {
    auto* col = new QVBoxLayout(w);
    col->setContentsMargins(margin, margin, margin, margin);
    col->setSpacing(8);
    return col;
}

} // namespace

int colliderTile(ColliderKind k) { return int(std::find(std::begin(kColliderTiles), std::end(kColliderTiles), k) - std::begin(kColliderTiles)); }

namespace {

QString collisionShapeName(ShapeDesc::Kind k) {
    switch (k) {
    case ShapeDesc::Kind::Box: return uiText("Kinetica", "коробка");
    case ShapeDesc::Kind::Sphere: return uiText("Kinetica", "сфера");
    case ShapeDesc::Kind::Capsule: return uiText("Kinetica", "капсула");
    case ShapeDesc::Kind::Hull: return uiText("Kinetica", "выпуклая оболочка");
    case ShapeDesc::Kind::Mesh: return uiText("Kinetica", "сетка треугольников");
    }
    return "?";
}

} // namespace

// ---------------------------------------------------------------------------
// Actions: the big "create" buttons and undo / redo
// ---------------------------------------------------------------------------
void SceneBuilder::buildActions() {
    const char* tips[] = {uiText("Kinetica", "Куб 20 см: появится в воздухе; только форма — компоненты справа"), uiText("Kinetica", "Шар 20 см в воздухе"), uiText("Kinetica", "Цилиндр в воздухе"),
                          uiText("Kinetica", "Конус в воздухе"), uiText("Kinetica", "Плоскость 3 × 3 м: пол, стол, наклонная плоскость")};
    for (int k = 0; k < 5; ++k) {
        const ShapeKind shape = ShapeKind(k);
        auto* a = new QAction(shapeIcon(shape, 48), shapeName(shape), this);
        a->setToolTip(tips[k]);
        connect(a, &QAction::triggered, this, [this, shape] { addEntity(shape); });
        createActions_.push_back(a);
    }
    undoAct_ = new QAction(controlIcon(ControlIcon::Undo, 48), uiText("Kinetica", "Отменить"), this);
    undoAct_->setObjectName("actionUndo"); // a name for ui_trigger and ui_actions, as every button of the bar has
    undoAct_->setShortcut(QKeySequence::Undo);
    redoAct_ = new QAction(controlIcon(ControlIcon::Redo, 48), uiText("Kinetica", "Повторить"), this);
    redoAct_->setObjectName("actionRedo");
    redoAct_->setShortcuts({QKeySequence("Ctrl+Shift+Z"), QKeySequence("Ctrl+Y")});
    connect(undoAct_, &QAction::triggered, this, &SceneBuilder::undo);
    connect(redoAct_, &QAction::triggered, this, &SceneBuilder::redo);
    deselectAct_ = new QAction(uiText("Kinetica", "Снять выделение"), this);
    connect(deselectAct_, &QAction::triggered, this, [this] { setSelected(0); });
}

// ---------------------------------------------------------------------------
// The "Сцена" tab: everything in the scene, with the eye and the lock; the world below
// ---------------------------------------------------------------------------
void SceneBuilder::buildSceneList() {
    listPanel_ = new QWidget;
    listPanel_->setObjectName("builderPanel");
    auto* col = column(listPanel_, 8);
    list_ = new QTreeWidget;
    auto* scripts = new GraphScriptRows(list_);
    list_->setMinimumHeight(150);
    list_->setColumnCount(3);
    list_->setHeaderHidden(true);
    list_->setRootIsDecorated(true); // groups open and shut
    list_->setObjectName("sceneList");
    list_->setItemDelegate(new NameFirst(list_));
    list_->setIconSize(QSize(22, 22));
    list_->setUniformRowHeights(true); // every row is one line with an icon: no measuring of each at every refresh
    list_->header()->setStretchLastSection(false);
    list_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    for (int c : {1, 2}) {
        list_->header()->setSectionResizeMode(c, QHeaderView::Fixed);
        list_->setColumnWidth(c, 28);
    }
    list_->setToolTip(uiText("Kinetica", "Всё, что есть в сцене. Глаз — видимость, замок — мышь не трогает. Delete — удалить. "
                      "⧉ — экземпляр: правка одного меняет все"));
    const auto openSource = [this](const QString& file, int line) {
        const QString error = openCodeSource(file, line);
        if (!error.isEmpty()) emit statusMessage(error);
    };
    const auto openComponent = [this, openSource](QTreeWidgetItem* row) {
        const QString type = row->data(0, kPluginComponentRole).toString();
        if (type.isEmpty()) return;
        const QJsonObject schema = componentType(type.toStdString());
        const QString source = schema.value("source_file").toString();
        if (source.isEmpty()) {
            emit statusMessage(row->text(0));
            return;
        }
        openSource(source, schema.value("source_line").toInt());
    };
    connect(list_, &QTreeWidget::itemClicked, this, [this, openComponent, scripts](QTreeWidgetItem* row, int column) {
        if (GraphScriptRows::owns(row)) return scripts->activate(row,false);
        if (row->data(0, kPluginComponentRole).isValid()) openComponent(row);
        else onListClicked(row, column);
    });
    auto* openComponentKey = new QShortcut(QKeySequence(Qt::Key_Return), list_, nullptr, nullptr, Qt::WidgetShortcut);
    connect(openComponentKey, &QShortcut::activated, this, [this, openComponent, scripts] {
        if (auto* row = list_->currentItem()) {
            if (GraphScriptRows::owns(row)) scripts->activate(row,true);
            else openComponent(row);
        }
    });
    // The window handles scene objects. Component rows have no scene object ID and their own menu.
    connect(list_, &QWidget::customContextMenuRequested, this, [this, openSource](const QPoint& at) {
        const auto* row = list_->itemAt(at);
        if (!row) return;
        const QString type = row->data(0, kPluginComponentRole).toString();
        if (type.isEmpty()) return;

        auto* menu = new QMenu(list_);
        menu->setObjectName("componentContextMenu");
        const QJsonObject schema = componentType(type.toStdString());
        const QString source = schema.value("source_file").toString();
        if (!source.isEmpty()) {
            const auto shortcut = codeEditorShortcut();
            auto* open = menu->addAction(shortcut.icon, QString(uiText("Kinetica", "Открыть в %1")).arg(shortcut.label));
            open->setObjectName("componentContextOpenSource");
            connect(open, &QAction::triggered, this, [openSource, source, line = schema.value("source_line").toInt()] {
                openSource(source, line);
            });
            auto* copy = menu->addAction(uiText("Kinetica", "Скопировать путь к файлу"));
            copy->setObjectName("componentContextCopyPath");
            connect(copy, &QAction::triggered, this, [source] { QApplication::clipboard()->setText(source); });
            menu->addSeparator();
        }
        const uint32_t owner = row->parent()->data(0, Qt::UserRole).toUInt();
        auto* properties = menu->addAction(uiText("Kinetica", "Параметры компонента"));
        properties->setObjectName("componentContextProperties");
        connect(properties, &QAction::triggered, this, [this, owner, type] {
            if (!entityById(owner)) return;
            setSelected(owner);
            for (int i = 0; i < pluginCards_->count(); ++i) {
                QWidget* card = pluginCards_->itemAt(i)->widget();
                if (!card || card->objectName() != "pluginComponent:" + type) continue;
                QTimer::singleShot(0, card, [card] {
                    for (QWidget* parent = card->parentWidget(); parent; parent = parent->parentWidget()) {
                        if (auto* scroll = qobject_cast<QScrollArea*>(parent)) {
                            scroll->ensureWidgetVisible(card);
                            break;
                        }
                    }
                });
                break;
            }
        });
        connect(menu, &QMenu::aboutToHide, menu, &QObject::deleteLater);
        menu->popup(list_->viewport()->mapToGlobal(at));
    });
    list_->viewport()->installEventFilter(this); // the eye and the lock at the press, a row dragged (listEvent)
    list_->installEventFilter(this);             // F2, Esc
    dropMark_ = new QFrame(list_->viewport());
    dropMark_->setAttribute(Qt::WA_TransparentForMouseEvents);
    dropMark_->hide();
    connect(list_, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem* row, int column) { // the name typed into the row
        const uint32_t id = row->data(0, Qt::UserRole).toUInt();
        if (column != 0 || id == 0 || std::exchange(renaming_, 0) != id) return;
        QTimer::singleShot(0, this, [this, id, name = row->text(0).trimmed()] { rename(id, name); }); // after the editor has gone
    });
    connect(list_->itemDelegate(), &QAbstractItemDelegate::closeEditor, this, [this] {
        if (std::exchange(renaming_, 0)) QTimer::singleShot(0, this, [this] { refreshList(); }); // Esc: the row's own words back
    });
    list_->setSelectionMode(QAbstractItemView::ExtendedSelection); // every selected object is highlighted
    connect(list_, &QTreeWidget::currentItemChanged, this, [this](QTreeWidgetItem* item) {
        const bool adding = (QApplication::keyboardModifiers() | listKeys_) & (Qt::ShiftModifier | Qt::ControlModifier);
        const QScopedValueRollback<bool> picking(listPicking_, true);
        if (item && !filling_ && !adding && !GraphScriptRows::owns(item) && !item->data(0, kPluginComponentRole).isValid())
            setSelected(item->data(0, Qt::UserRole).toUInt()); // the arrow keys
    });
    auto* del = new QShortcut(QKeySequence::Delete, list_, nullptr, nullptr, Qt::WidgetShortcut);
    connect(del, &QShortcut::activated, this, [this] {
        const auto* row = list_->currentItem();
        if (!GraphScriptRows::owns(row) && (!row || !row->data(0, kPluginComponentRole).isValid())) removeSelected();
    });
    // A tree of a robot grows a row per hub, joint and sensor: a tester spent 25 calls finding the chassis in 30 rows.
    // Typing here keeps the rows whose name has the words, and their parents - as a 3D program's outliner search.
    listFilter_ = new QLineEdit;
    listFilter_->setObjectName("sceneFilter");
    listFilter_->setPlaceholderText(uiText("Kinetica", "Найти по имени…"));
    listFilter_->setClearButtonEnabled(true);
    connect(listFilter_, &QLineEdit::textChanged, this, [this] { applyListFilter(); });
    // «Связи»: a robot's tree as URDF's and Gazebo's - the chassis, under it its joint, under that the hub it moves, its
    // wheel's joint, the wheel (an engineer found the chain only in scene_describe's words). Off: the scene as made.
    linksView_ = new QAction(uiText("Kinetica", "Связи"), list_);
    linksView_->setObjectName("sceneLinks");
    linksView_->setCheckable(true);
    linksView_->setChecked(QSettings().value("scene/links", false).toBool());
    linksView_->setToolTip(uiText("Kinetica", "Дерево как цепь робота: тело, под ним его сустав, под суставом тело, которое он двигает (как link и joint в URDF)"));
    connect(linksView_, &QAction::toggled, this, [this](bool on) { QSettings().setValue("scene/links", on), refreshList(); });
    auto* links = new QToolButton;
    links->setDefaultAction(linksView_);
    links->setToolButtonStyle(Qt::ToolButtonTextOnly);
    auto* search = new QHBoxLayout;
    search->addWidget(listFilter_, 1);
    search->addWidget(links);
    col->addLayout(search);
    col->addWidget(list_, 1);

    auto* row = new QHBoxLayout;
    auto* dup = new QPushButton(uiText("Kinetica", "Дублировать"));
    auto* rem = new QPushButton(uiText("Kinetica", "Удалить"));
    connect(dup, &QPushButton::clicked, this, &SceneBuilder::duplicateSelected);
    connect(rem, &QPushButton::clicked, this, &SceneBuilder::removeSelected);
    row->addWidget(dup);
    row->addWidget(rem);
    col->addLayout(row);
    const auto showFor = [dup, rem](uint32_t id) { dup->setVisible(id != 0), rem->setVisible(id != 0); }; // nothing selected: nothing to act on
    connect(this, &SceneBuilder::selectionChanged, dup, showFor);
    showFor(0);
}

void SceneBuilder::buildWorldPanel() {
    worldPanel_ = new WorldPanel;
    connect(worldPanel_, &WorldPanel::settingsEdited, this, &SceneBuilder::onWorldEdited);
}

// ---------------------------------------------------------------------------
// The "Объект" tab: "Объект", "Геометрия", the components (the collider first), "+ Добавить
// компонент", "Текстура"
// ---------------------------------------------------------------------------
void SceneBuilder::buildInspector() {
    inspectorPanel_ = new QWidget;
    inspectorPanel_->setObjectName("builderPanel");
    auto* col = column(inspectorPanel_, 8);
    banner_ = new InlineBanner; // under the cards with the play's note: a message comes and goes, the fields stay put
    playHint_ = new QLabel;
    playHint_->setObjectName("emptyHint");
    playHint_->setWordWrap(true);
    playHint_->setVisible(false); // under the cards, not over them: ▶ changes words, not where the fields are
    emptyHint_ = new QLabel(uiText("Kinetica", "Выберите объект в сцене\nили создайте новый кнопкой сверху."));
    emptyHint_->setAlignment(Qt::AlignCenter);
    emptyHint_->setObjectName("emptyHint");
    col->addWidget(emptyHint_);
    inspectorBody_ = new QWidget;
    auto* body = column(inspectorBody_, 0);
    buildHeader(body);
    buildObjectCard(body);
    buildManyCards(body);
    buildLightCards(body);
    buildForceCard(body);
    buildSensorCard(body);
    shapePart_ = new QWidget; // what only a shape has
    auto* shape = column(shapePart_, 0);
    buildGeometryCard(shape);
    shape->addWidget(sectionTitle(uiText("Kinetica", "Компоненты")));
    buildColliderCard(shape); // right under the shape: what the body looks like, then what it collides with
    buildMaterialCards(shape);
    buildAddComponent(shape);
    buildTextureCard(shape);
    body->addWidget(shapePart_);
    col->addWidget(inspectorBody_);
    col->addWidget(banner_);
    col->addWidget(playHint_);
    buildDeviceCards(col);
    col->addStretch(1);
}

void SceneBuilder::buildHeader(QVBoxLayout* col) {
    auto* row = new QHBoxLayout;
    row->setSpacing(8);
    headerIcon_ = new QLabel;
    headerIcon_->setFixedSize(44, 44);
    headerName_ = new QLabel;
    headerName_->setObjectName("headerName");
    headerChips_ = new QWidget;
    auto* chips = new QHBoxLayout(headerChips_);
    chips->setContentsMargins(0, 0, 0, 0);
    chips->setSpacing(2);
    auto* text = new QVBoxLayout;
    text->setSpacing(2);
    text->addWidget(headerName_);
    text->addWidget(headerChips_);
    row->addWidget(headerIcon_);
    row->addLayout(text, 1);
    col->addLayout(row);
}

// Shared object fields, including placement in the scene.
void SceneBuilder::buildObjectCard(QVBoxLayout* col) {
    object_ = new ObjectInspector;
    connect(object_, &ObjectInspector::edited, this, &SceneBuilder::onObjectEdited);
    col->addWidget(object_);

}

// The link of an instance, and the cards of a group and of an array.
void SceneBuilder::buildManyCards(QVBoxLayout* col) {
    instanceLink_ = new InlineBanner;
    instanceLink_->setObjectName("instanceLink");
    col->addWidget(instanceLink_);
    groupCard_ = new ComponentCard(uiText("Kinetica", "Группа"), objectIcon(ObjectIcon::Group, 22));
    groupCard_->setObjectName("groupCard");
    groupPanel_ = new GroupPanel;
    groupCard_->body()->addWidget(groupPanel_);
    connect(groupCard_, &ComponentCard::removeClicked, this, &SceneBuilder::ungroupSelected);
    connect(groupPanel_, &GroupPanel::ungroupClicked, this, &SceneBuilder::ungroupSelected);
    connect(groupPanel_, &GroupPanel::gluedToggled, this, [this](bool on) { setGlued(selectedId_, on); });
    col->addWidget(groupCard_);
    arrayCard_ = new ComponentCard(uiText("Kinetica", "Массив"), objectIcon(ObjectIcon::ArrayLine, 22));
    arrayCard_->setObjectName("arrayCard");
    arrayCard_->body()->addWidget(arrayFields());
    auto* explode = new QPushButton(uiText("Kinetica", "Разобрать на объекты"));
    explode->setObjectName("explodeArray");
    explode->setToolTip(uiText("Kinetica", "Каждая копия станет отдельным объектом на своём месте"));
    connect(explode, &QPushButton::clicked, this, [this] { explodeArray(selectedId_); });
    arrayCard_->body()->addWidget(explode);
    connect(arrayCard_, &ComponentCard::removeClicked, this, [this] { explodeArray(selectedId_); });
    col->addWidget(arrayCard_);
}

// The pattern as three icon buttons, and only its own fields: Ряд - how many and the step between two copies;
// Сетка - how many along x, y, z and the spacing; Круг - how many and the radius.
FieldForm* SceneBuilder::arrayFields() {
    ArrayObject* a = &arrayDraft_;
    const auto grid = [a] { return a->pattern == ArrayPattern::Grid; };
    const auto circle = [a] { return a->pattern == ArrayPattern::Circle; };
    arrayFields_ = new FieldForm([this](bool click) { commitDraft(arrayById(selectedId_), arrayDraft_, &SceneGraph::arrays, click); });
    arrayFields_->tiles({{objectIcon(ObjectIcon::ArrayLine, 32), uiText("Kinetica", "Ряд")}, {objectIcon(ObjectIcon::ArrayGrid, 32), uiText("Kinetica", "Сетка")},
                         {objectIcon(ObjectIcon::ArrayCircle, 32), uiText("Kinetica", "Круг")}}, 32,
                        [a] { return double(int(a->pattern)); }, [a](double p) {
                            a->pattern = ArrayPattern(int(p));
                            if (a->pattern != ArrayPattern::Grid) a->count[1] = a->count[2] = 1;
                        }).name("arrayPattern")
        .number(uiText("Kinetica", "Сколько"), 1, 1000, 1, 0, a->count[0]).shown([=] { return !grid(); })
        .vector(uiText("Kinetica", "Сколько"), 1, 1000, 1, 0, [a] { return Vector3(Real(a->count[0]), Real(a->count[1]), Real(a->count[2])); },
                [a](const Vector3& n) { for (int k = 0; k < 3; ++k) a->count[k] = std::max(1, int(std::lround(n[k]))); }).shown(grid)
        .vector(uiText("Kinetica", "Шаг, м"), -50, 50, 0.05, 3, a->step).label([=] { return QString(grid() ? uiText("Kinetica", "Расстояние, м") : uiText("Kinetica", "Шаг, м")); })
        .shown([=] { return !circle(); })
        .number(uiText("Kinetica", "Радиус, м"), 0.01, 50, 0.1, 2, a->radius).shown(circle)
        .vector(uiText("Kinetica", "Поворот каждой, °"), -360, 360, 5, 1, a->rotationStepDeg)
        .number(uiText("Kinetica", "Разброс, м"), 0, 5, 0.01, 3, a->jitter).tip(uiText("Kinetica", "Каждая копия сдвинута на случайное расстояние до этого (одно и то же при каждом запуске)"))
        .note([this, a] {
            const SceneObject* t = findObject(graph_, a->templateId);
            return uiText("Kinetica", "Копии формы «") + (t ? QString::fromStdString(t->name) : QString("?")) + uiText("Kinetica", "» (она скрыта: правьте её в списке — изменятся все копии)");
        }).name("roleRowLabel");
    return arrayFields_;
}

// What the object is shaped like: physics never changes it, but takes from it the mass and the Auto collider.
void SceneBuilder::buildGeometryCard(QVBoxLayout* col) {
    col->addWidget(sectionTitle(uiText("Kinetica", "Геометрия")));
    auto* f = new QFormLayout;
    f->setSpacing(6);
    shape_ = new QComboBox;
    shape_->setIconSize(QSize(20, 20));
    shape_->setToolTip(uiText("Kinetica", "Форма — то, что видно. Чем объект сталкивается, задаёт компонент «Коллайдер»"));
    for (int k = 0; k < 6; ++k) shape_->addItem(shapeIcon(ShapeKind(k), 20), shapeName(ShapeKind(k)));
    connect(shape_, &QComboBox::currentIndexChanged, this, &SceneBuilder::onDetailsEdited);
    f->addRow(uiText("Kinetica", "Форма"), shape_);
    size_ = vectorField(f, uiText("Kinetica", "Размер, м"), 0.005, 20, 0.05, 3); // millimetres, as the place
    opacity_ = new NumberField;
    opacity_->setObjectName("shapeOpacity");
    opacity_->setRange(0.05, 1), opacity_->setSingleStep(0.05), opacity_->setDecimals(2), opacity_->setKeyboardTracking(false);
    opacity_->setToolTip(uiText("Kinetica", "1 — сплошное; меньше — просвечивает: стекло, экран, ограждение. Только вид: физика этого не знает."));
    connect(opacity_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &SceneBuilder::onDetailsEdited);
    f->addRow(uiText("Kinetica", "Непрозрачность"), opacity_);
    cameraGhost_ = new QCheckBox(uiText("Kinetica", "Призрак для камер"));
    cameraGhost_->setObjectName("cameraGhost");
    cameraGhost_->setToolTip(uiText("Kinetica", "Объект виден в редакторе. Камеры и стереопары видят фон за ним. Тень отключается, физика не меняется."));
    f->addRow(cameraGhost_);

    // One independent surface property, shared by instances. Keep zero distinct from removing the row.
    emissionRow_ = new QWidget;
    auto* row = new QHBoxLayout(emissionRow_);
    row->setContentsMargins(0, 0, 0, 0);
    row->addWidget(new QLabel(uiText("Kinetica", "Излучение")));
    emissionColor_ = new QPushButton;
    emissionColor_->setObjectName("emissionColor");
    emissionColor_->setFixedSize(32, 24);
    emissionColor_->setToolTip(uiText("Kinetica", "Цвет излучения"));
    row->addWidget(emissionColor_);
    emissionIntensity_ = new NumberField;
    emissionIntensity_->setObjectName("emissionIntensity");
    emissionIntensity_->setRange(0, 100);
    emissionIntensity_->setDecimals(3);
    emissionIntensity_->setSingleStep(0.1);
    emissionIntensity_->setKeyboardTracking(false);
    emissionIntensity_->setToolTip(uiText("Kinetica", "Интенсивность. Ноль гасит поверхность, сохраняя цвет."));
    row->addWidget(emissionIntensity_, 1);
    auto* remove = new QPushButton("×");
    remove->setObjectName("removeEmission");
    remove->setFixedWidth(24);
    remove->setToolTip(uiText("Kinetica", "Убрать излучение"));
    row->addWidget(remove);
    f->addRow(emissionRow_);
    const auto editShapes = [this](auto change, bool click) {
        if (filling_) return;
        SceneGraph before, after;
        std::set<uint32_t> seen;
        for (uint32_t id : selection_) {
            const Entity* e = masterById(id);
            if (!e || !seen.insert(e->id).second) continue;
            before.entities.push_back(*e);
            after.entities.push_back(*e);
            change(after.entities.back());
        }
        commitInspectorFields(before, after, click);
    };
    connect(cameraGhost_, &QCheckBox::clicked, this, [this, editShapes](bool on) {
        editShapes([on](Entity& e) { e.cameraGhost = on; }, true);
        fillInspector();
    });
    const auto editEmission = [editShapes](auto change, bool click) {
        editShapes([&](Entity& e) { if (e.emission.enabled) change(e.emission); }, click);
    };
    connect(emissionIntensity_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [editEmission](double value) {
        if (value >= 0) editEmission([value](SurfaceEmission& e) { e.intensity = Real(value); }, false);
    });
    connect(emissionColor_, &QPushButton::clicked, this, [this, editEmission] {
        const auto ids = selection_;
        const QColor color = QColorDialog::getColor(emissionColor_->property("tint").value<QColor>(), emissionRow_, uiText("Kinetica", "Цвет излучения"));
        if (color.isValid() && selection_ == ids)
            editEmission([color](SurfaceEmission& e) { e.color = {color.redF(), color.greenF(), color.blueF()}; }, true);
    });
    connect(remove, &QPushButton::clicked, this, [editEmission] {
        editEmission([](SurfaceEmission& e) { e = {}; }, true);
    });
    goalButton_ = new QPushButton(uiText("Kinetica", "Цель IK — рука тянется сюда"));
    goalButton_->setObjectName("addGoal");
    connect(goalButton_, &QPushButton::clicked, this, [this] { addGoalToSelected(); });
    f->addRow(goalButton_);
    grip_ = new QPushButton;
    grip_->setObjectName("gripToggle");
    grip_->setToolTip(uiText("Kinetica", "Пальцы схвата этой цели: сжать — каждый палец едет до упора в предмет и жмёт с силой 2 Н, "
                      "разжать — назад. Работает и в правке, и в «Пуске»"));
    grip_->setVisible(false);
    connect(grip_, &QPushButton::clicked, this, &SceneBuilder::toggleGrip);
    f->addRow(grip_);
    pathBox_ = new QWidget; // a goal's path: points by clicks, then how it is walked
    auto* path = new QVBoxLayout(pathBox_);
    path->setContentsMargins(0, 0, 0, 0);
    auto* pathRow = new QHBoxLayout;
    pathClicks_ = new QPushButton(uiText("Kinetica", "Путь: точки кликом"));
    pathClicks_->setObjectName("goalPathClicks");
    pathClicks_->setCheckable(true);
    pathClicks_->setToolTip(uiText("Kinetica", "Каждый щелчок в виде — следующая точка пути цели, на высоте цели над местом щелчка. "
                                   "Путь идёт от цели через точки по порядку. Esc или эта кнопка — конец"));
    connect(pathClicks_, &QPushButton::toggled, this, &SceneBuilder::pathClicksToggled);
    auto* clear = new QPushButton(uiText("Kinetica", "Очистить"));
    clear->setObjectName("goalPathClear");
    clear->setToolTip(uiText("Kinetica", "Убрать все точки пути: цель стоит на месте"));
    connect(clear, &QPushButton::clicked, this, [this] { setGoalPath({}, false); });
    pathRow->addWidget(pathClicks_, 1), pathRow->addWidget(clear);
    path->addLayout(pathRow);
    auto* how = new QHBoxLayout;
    const auto flag = [&](QCheckBox*& box, const char* name, const QString& text, const QString& tip) {
        box = new QCheckBox(text);
        box->setObjectName(name), box->setToolTip(tip);
        how->addWidget(box);
    };
    flag(pathLoop_, "goalPathLoop", uiText("Kinetica", "По кругу"), uiText("Kinetica", "После последней точки — назад к началу и снова"));
    flag(pathSmooth_, "goalPathSmooth", uiText("Kinetica", "Плавно"), uiText("Kinetica", "Гладкая кривая через точки с постоянной скоростью, без углов"));
    flag(pathFace_, "goalPathFace", uiText("Kinetica", "Курс по ходу"),
         uiText("Kinetica", "Перёд цели (+x) поворачивается вдоль пути в каждой точке, как курс машины или дрона"));
    for (QCheckBox* box : {pathLoop_, pathSmooth_})
        connect(box, &QCheckBox::toggled, this, [this] { if (const Entity* g = entityById(selectedId_)) setGoalPath(g->path, true); });
    connect(pathFace_, &QCheckBox::toggled, this, [this] { if (const Entity* g = entityById(selectedId_)) setGoalPath(g->path, false); });
    path->addLayout(how);
    pathBox_->setVisible(false);
    f->addRow(pathBox_);
    // The solver's formula and its rounds are a researcher's: folded under «Подробно» (they were the first thing a newcomer
    // saw on clicking the goal).
    ikMore_ = new QPushButton(uiText("Kinetica", "Подробно: решатель IK ▸"));
    ikMore_->setObjectName("ikMore");
    ikMore_->setCheckable(true);
    ikMore_->setFlat(true);
    ikMore_->setVisible(false);
    f->addRow(ikMore_);
    ikView_ = new IkSolverView;
    ikView_->setVisible(false);
    f->addRow(ikView_);
    connect(ikMore_, &QPushButton::toggled, this, [this](bool on) {
        ikMore_->setText(on ? uiText("Kinetica", "Подробно: решатель IK ▾") : uiText("Kinetica", "Подробно: решатель IK ▸"));
        ikView_->setVisible(on && ikMore_->isVisible());
    });
    modelFile_ = new QLabel;
    modelFile_->setObjectName("roleRowLabel");
    modelFile_->setWordWrap(true);
    f->addRow(modelFile_);
    col->addLayout(f);
}

// How the surface looks: a texture and its relief - below the components, it changes nothing physical.
void SceneBuilder::buildTextureCard(QVBoxLayout* col) {
    textureTitle_ = sectionTitle(uiText("Kinetica", "Текстура"));
    col->addWidget(textureTitle_);
    texture_ = new TexturePanel;
    col->addWidget(texture_);
    connect(texture_, &TexturePanel::edited, this, &SceneBuilder::onDetailsEdited);
}

ComponentCard* SceneBuilder::componentCard(QVBoxLayout* col, RoleIcon role) {
    auto* card = new ComponentCard(roleTitle(role), roleIcon(role, 22));
    card->setToolTip(roleTip(role));
    connect(card, &ComponentCard::removeClicked, this, [this, role] { toggleRole(role); });
    cards_[int(role)] = card;
    col->addWidget(card);
    return card;
}

Entity* SceneBuilder::masterById(uint32_t id) { return entityById(id) ? entityById(masterOf(id)) : nullptr; }

FieldForm* SceneBuilder::shapeFields(ComponentCard* card, FieldForm* SceneBuilder::*slot) {
    this->*slot = new FieldForm([this, slot](bool click) { commitSelected(this->*slot, shapeDraft_, [this](uint32_t id) { return masterById(id); }, &SceneGraph::entities, click); });
    card->body()->addWidget(this->*slot);
    return this->*slot;
}

Vec3Row* SceneBuilder::vectorField(QFormLayout* f, const QString& label, double min, double max, double step, int decimals) {
    auto* r = new Vec3Row(min, max, step, decimals);
    connect(r, &Vec3Row::edited, this, &SceneBuilder::onDetailsEdited);
    f->addRow(label, r);
    return r;
}

void SceneBuilder::buildMaterialCards(QVBoxLayout* col) {
    ComponentCard* rigid = componentCard(col, RoleIcon::Rigid);
    looseBody_ = new InlineBanner;
    looseBody_->setObjectName("looseBody");
    rigid->body()->addWidget(looseBody_);
    RigidRole* r = &shapeDraft_.rigid;
    // A multi-edit writes to every master. Offer a property only if it applies to the whole selection.
    const auto allBodies = [this](auto accepts) {
        return std::all_of(selection_.begin(), selection_.end(), [&](uint32_t id) {
            const auto* e = masterById(id);
            return e && accepts(e->rigid);
        });
    };
    const auto massApplies = [allBodies] { return allBodies([](const RigidRole& body) { return body.dynamic(); }); };
    const auto velocityApplies = [allBodies] { return allBodies([](const RigidRole& body) { return !body.fixed; }); };
    shapeFields(rigid, &SceneBuilder::rigidFields_)->number(uiText("Kinetica", "Плотность, кг/м³"), 1, 30000, 50, 0, r->density).name("rigidDensity").shown(massApplies)
        .number(uiText("Kinetica", "Масса, кг"), 0, 100000, 0.1, 3, r->mass).name("rigidMass").shown(massApplies)
        .tip(uiText("Kinetica", "0 — масса из плотности и объёма формы. Своё число — тело весит столько, какой бы ни была форма."))
        .number(uiText("Kinetica", "Топливо, кг"), 0, 1e7, 1, 2, r->propellant).name("rigidPropellant").shown(massApplies)
        .tip(uiText("Kinetica", "Топливо на борту сверх массы тела: при «Пуске» тело весит с ним, его жгут силы-двигатели с удельным импульсом"))
        .number(uiText("Kinetica", "Трение"), 0, 2, 0.05, 2, r->friction)
        .number(uiText("Kinetica", "Упругость удара"), 0, 1, 0.05, 2, r->restitution)
        .choice(uiText("Kinetica", "Тело"), [] {
                    std::vector<FieldForm::Option> choices;
                    for (const auto& motion : kBodyMotions)
                        choices.push_back({uiText("Kinetica", motion.label), double(choices.size()), QIcon(motion.iconPath)});
                    return choices;
                },
                [r] { return r->fixed ? 2.0 : r->kinematic ? 1.0 : 0.0; },
                [r](double kind) { r->fixed = kind == 2, r->kinematic = kind == 1; }).name("rigidBodyKind")
        .tip(uiText("Kinetica", "Динамическое двигает физика: оно падает и сталкивается. Кинематическое движется как задано — своей "
                                "скоростью или секвенцией — и толкает других, а его не толкает ничто. Статическое стоит: стена, стол."))
        .vector(uiText("Kinetica", "Скорость, м/с"), -100, 100, 0.5, 2, r->velocity).shown(velocityApplies)
        .vector(uiText("Kinetica", "Вращение, рад/с"), -200, 200, 0.5, 2, r->angularVelocity).shown(velocityApplies);
}

// What the body collides with, apart from what it looks like: Авто - the geometry itself - or a kind fitted to the geometry or sized by hand. Choosing it never
// changes the geometry; what the physics engine gets of it is ke::colliderShapes (sim/RobotWorld.h).
void SceneBuilder::buildColliderCard(QVBoxLayout* col) {
    ColliderRole* c = &shapeDraft_.collider;
    const auto manual = [c] { return c->kind != ColliderKind::Auto && !c->fitToGeometry; };
    const auto round = [c] { return c->kind == ColliderKind::Sphere || c->kind == ColliderKind::Capsule || c->kind == ColliderKind::Cylinder; };
    const auto tall = [c] { return c->kind == ColliderKind::Capsule || c->kind == ColliderKind::Cylinder; };
    // convex parts: asked for, or a moving body's mesh - how many at most, how far each may stand out
    const auto movingMesh = [this, c] { return c->kind == ColliderKind::ConvexParts || (c->kind == ColliderKind::Mesh && shapeDraft_.rigid.enabled && !shapeDraft_.rigid.fixed); };
    std::vector<FieldForm::Tile> kinds;
    for (ColliderKind k : kColliderTiles) kinds.push_back({colliderIcon(k, 24), {}, colliderTip(k)}); // eight fit a narrow panel
    ComponentCard* card = componentCard(col, RoleIcon::Collider);
    shapeFields(card, &SceneBuilder::colliderFields_)->note([] { return QString(uiText("Kinetica", "чем тело сталкивается; виден зелёным каркасом")); }).name("roleRowLabel")
        .tip(uiText("Kinetica", "Геометрия — то, что видно; коллайдер — то, чем тело ударяется о других.\n"
             "Физика двигает и поворачивает геометрию вместе с коллайдером, но саму геометрию не меняет."))
        .tiles(kinds, 24, [c] { return double(colliderTile(c->kind)); }, [c](double v) { c->kind = kColliderTiles[int(v)]; }).name("colliderButton")
        .note([this, c] {
            if (c->kind != ColliderKind::Auto) return colliderName(c->kind);
            const std::vector<ShapeDesc>& made = colliderOf(shapeDraft_);
            return made.empty() ? QString(uiText("Kinetica", "Авто — по форме геометрии")) : uiText("Kinetica", "Авто → ") + collisionShapeName(made.front().kind);
        }).name("colliderKindName")
        // Taken off, the fit leaves the numbers it made (scene/Collider.h): the collider stays where it was, not 0.2 m.
        .toggle(uiText("Kinetica", "Подогнать под геометрию"), [c] { return c->fitToGeometry ? 1 : 0; },
                [this, c](int on) {
                    if (!on && c->fitToGeometry) {
                        const ColliderRole held = heldCollider(shapeDraft_, entityLocalMesh(shapeDraft_, graph_.baseDirectory));
                        if (sizedByNumbers(held.kind)) c->size = held.size, c->offset = held.offset;
                    }
                    c->fitToGeometry = on != 0;
                }).shown([c] { return sizedByNumbers(c->kind); }) // a hull, parts or a mesh are the geometry already
        .tip(uiText("Kinetica", "Размер коллайдера берётся из размеров формы; снимите, чтобы задать его руками — или «Править в виде»: точки и гизмо"))
        // Each kind its own numbers: a sphere's three equal edges were three fields of which one worked.
        .vector(uiText("Kinetica", "Размер, м"), 0.005, 50, 0.05, 3, c->size).shown([=] { return manual() && c->kind == ColliderKind::Box; })
        .number(uiText("Kinetica", "Диаметр, м"), 0.005, 50, 0.01, 3, c->size.x).shown([=] { return manual() && round(); }).name("colliderDiameter")
        .number(uiText("Kinetica", "Высота, м"), 0.005, 50, 0.01, 3, c->size.y).shown([=] { return manual() && tall(); }).name("colliderHeight")
        .vector(uiText("Kinetica", "Сдвиг, м"), -50, 50, 0.05, 3, c->offset).shown(manual)
        .vector(uiText("Kinetica", "Поворот, °"), -360, 360, 5, 1, c->rotationDeg).shown(manual)
        // A moving body's mesh as convex parts (scene_collider kind mesh): how many at most, how far each may stand out.
        .number(uiText("Kinetica", "Частей не больше"), 1, 64, 1, 0, c->hulls).shown(movingMesh).name("colliderHulls")
        .tip(uiText("Kinetica", "Движущееся тело сложной формы сталкивается суммой выпуклых частей: "
                                "сколько их может быть, не больше"))
        .number(uiText("Kinetica", "Вогнутость, %"), 0.5, 50, 0.5, 1, [c] { return double(c->concavity) * 100; },
                [c](double v) { c->concavity = Real(v / 100); }).shown(movingMesh).name("colliderConcavity")
        .tip(uiText("Kinetica", "Насколько выпуклая часть может выступать в воздух за тело — доля его диагонали: "
                                "меньше — точнее впадины, больше частей"))
        .note([this] { return uiText("Kinetica", "Выпуклых частей: ") + QString::number(colliderOf(shapeDraft_).size()); })
        .shown(movingMesh).name("colliderHullsMade")
        .toggle(uiText("Kinetica", "зона: ничего не толкает, замечает, что внутри"), c->trigger).name("colliderTrigger")
        .tip(uiText("Kinetica", "Зона пропускает тела сквозь себя и сообщает, кто в ней стоит: корзина, куда должна попасть деталь, "
                                "область ограждения. Кто внутри — в ответе sim_state (triggers) и в Python: zone.inside."));
    // The collider in the view: the gizmo and the points hold it, the model stays.
    colliderEditButton_ = new QPushButton(uiText("Kinetica", "Править коллайдер в виде"));
    colliderEditButton_->setObjectName("colliderEdit");
    colliderEditButton_->setCheckable(true);
    // On, it is lit in the collider's green, as the bar over the view and the wireframe: the mode is seen where it was entered.
    colliderEditButton_->setStyleSheet("QPushButton:checked { background: #2f7a45; color: #f0fff1; border: 1px solid #6ee882; "
                                       "border-radius: 4px; font-weight: bold; padding: 4px; }");
    colliderEditButton_->setToolTip(uiText("Kinetica", "Гизмо и точки в виде двигают, вращают и растягивают коллайдер, а не модель: точка на грани тянет "
                                    "грань, точка на круге — диаметр, на торце — высоту. Esc — назад к телу"));
    connect(colliderEditButton_, &QPushButton::toggled, this, [this](bool on) { setColliderEdit(on); });
    connect(this, &SceneBuilder::colliderEditChanged, colliderEditButton_, [this](bool on) {
        const QSignalBlocker quiet(colliderEditButton_);
        colliderEditButton_->setChecked(on);
        colliderEditButton_->setText(on ? uiText("Kinetica", "Готово: назад к телу (Esc)") : uiText("Kinetica", "Править коллайдер в виде")); // the way back where the way in was
    });
    card->body()->addWidget(colliderEditButton_);
}

// "+ Добавить компонент": the components the object does not have yet, with their icons.
void SceneBuilder::buildAddComponent(QVBoxLayout* col) {
    pluginCards_ = new QVBoxLayout; // the plugins' component cards, over the button that adds one
    pluginCards_->setContentsMargins(0, 0, 0, 0);
    col->addLayout(pluginCards_);
    addComponent_ = new QPushButton(uiText("Kinetica", "+ Добавить компонент"));
    addComponent_->setObjectName("addComponent");
    addMenu_ = new QMenu(addComponent_);
    addMenu_->setObjectName("addComponentMenu");
    connect(addMenu_, &QMenu::aboutToShow, this, [this] { fillAddMenu(addMenu_); });
    addComponent_->setMenu(addMenu_);
    col->addWidget(addComponent_);
}

void SceneBuilder::fillAddMenu(QMenu* menu) {
    menu->clear();
    const Entity* e = selectedEntity();
    if (!e) return;
    const std::vector<RoleIcon> all = commonRoles(); // several selected: added to every one of them
    for (RoleIcon role : {RoleIcon::Rigid, RoleIcon::Collider}) {
        if (std::find(all.begin(), all.end(), role) != all.end()) continue;
        QAction* a = menu->addAction(roleIcon(role, 24), roleTitle(role));
        a->setToolTip(roleTip(role));
        connect(a, &QAction::triggered, this, [this, role] { toggleRole(role); });
    }
    if (!menu->isEmpty()) menu->addSeparator();
    if (selection_.size() <= 2) fillJointMenu(*e, menu); // to the world, or between the two selected
    if (selection_.size() == 1) fillSensorMenu(*e, menu);
    if (selection_.size() == 1) addPluginComponentsTo(menu, *masterById(selectedId_));
}

// ---------------------------------------------------------------------------
// Graph <-> widgets
// ---------------------------------------------------------------------------
// The active object's values (an instance: its master's geometry and components); with several
// selected, "—" where they differ, the component cards of what all of them have, and the shape's
// part only when every selected thing is a shape.
void SceneBuilder::fillInspector() {
    const SceneObject* o = selectedObject();
    const bool device = !o && isDevice(selectedId_); // a battery or a driver: its own card
    emptyHint_->setVisible(!o && !device);
    inspectorBody_->setVisible(o != nullptr);
    deviceBody_->setVisible(device);
    if (device) fillDeviceCards();
    if (!o) return refreshBanner();
    filling_ = true;
    clearMixed(inspectorBody_);
    const Entity* own = entityById(o->id);
    Entity shown = own ? resolveInstance(graph_, *own) : Entity();
    if (!own) static_cast<SceneObject&>(shown) = *o;
    const bool shapes = own && selectedEntities().size() == selection_.size();
    // An IK goal is the arm's intent, not matter: no body or collider tiles, no components, no texture on its card.
    const bool goal = own && isHandle(*own);
    object_->setObject(shown);
    showPlaceRows(o->id); // selected from the tree too, not only after an edit
    shapePart_->setVisible(shapes);
    addComponent_->setVisible(!goal);
    textureTitle_->setVisible(!goal), texture_->setVisible(!goal);
    if (shapes) {
        const QSignalBlocker quiet(shape_);
        shape_->setCurrentIndex(int(shown.shape));
        // "Модель" needs a file: offered only to an imported model (button "Модель" on the toolbar).
        if (auto* model = qobject_cast<QStandardItemModel*>(shape_->model()))
            model->item(int(ShapeKind::Mesh))->setEnabled(shown.shape == ShapeKind::Mesh);
        modelFile_->setVisible(shown.shape == ShapeKind::Mesh);
        modelFile_->setText(uiText("Kinetica", "Файл: ") + QFileInfo(QString::fromStdString(shown.meshFile)).fileName());
        texture_->setTexture(shown.texture, QString::fromStdString(graph_.baseDirectory), shown.size);
        size_->setValue(shown.size);
        opacity_->setValue(shown.opacity);
        const bool mixedGhost = std::any_of(selection_.begin(), selection_.end(), [&](uint32_t id) {
            const auto* part = masterById(id);
            return part && part->cameraGhost != shown.cameraGhost;
        });
        cameraGhost_->setTristate(mixedGhost);
        cameraGhost_->setCheckState(mixedGhost ? Qt::PartiallyChecked : shown.cameraGhost ? Qt::Checked : Qt::Unchecked);
        bool allEmit = !goal, mixedColor = false, mixedIntensity = false;
        const auto& tint = shown.emission.color;
        for (uint32_t id : selection_) {
            const auto* part = masterById(id);
            if (!part || !part->emission.enabled) { allEmit = false; break; }
            const auto& c = part->emission.color;
            mixedColor |= c.x != tint.x || c.y != tint.y || c.z != tint.z;
            mixedIntensity |= part->emission.intensity != shown.emission.intensity;
        }
        emissionRow_->setVisible(allEmit);
        if (allEmit) {
            const QColor c = QColor::fromRgbF(tint.x, tint.y, tint.z);
            emissionColor_->setProperty("tint", c);
            emissionColor_->setText(mixedColor ? "—" : "");
            emissionColor_->setStyleSheet(mixedColor ? QString() : "background-color: " + c.name());
            emissionIntensity_->setValue(shown.emission.intensity);
            if (mixedIntensity) showMixed(emissionIntensity_);
        }
        fillDetails();
    }
    fillManyCards(*o);
    fillLightCards(*o);
    fillForceCard(*o);
    fillSensorCard(*o);
    fillPluginCards();
    shown_ = shown;
    if (selection_.size() > 1) markMixed();
    shown_ = readWidgets(); // what the widgets show, "—" included: an edit is what differs from it
    filling_ = false;
    refreshSections();
    refreshHeader();
    refreshBanner();
}

void SceneBuilder::fillManyCards(const SceneObject& o) {
    const bool one = selection_.size() == 1;
    const Group* g = groupById(o.id);
    const ArrayObject* a = arrayById(o.id);
    groupCard_->setVisible(one && g);
    arrayCard_->setVisible(one && a);
    if (one && g) groupPanel_->setGroup(*g, int(childrenOf(g->id).size()));
    if (one && a) arrayDraft_ = *a, arrayFields_->fill();
    const Entity* e = entityById(o.id);
    int instances = 0;
    for (const Entity& x : graph_.entities) instances += x.id != o.id && masterOf(x.id) == o.id;
    if (one && e && e->instanceOf != 0 && masterOf(e->id) != e->id) {
        const uint32_t id = e->id;
        instanceLink_->showMessage(uiText("Kinetica", "Экземпляр: связан с «") + QString::fromStdString(entityById(masterOf(id))->name) +
                                       uiText("Kinetica", "» — форма и компоненты общие"), uiText("Kinetica", "Отвязать"), [this, id] { unlinkInstance(id); });
    } else if (one && e && instances > 0) {
        instanceLink_->showMessage(uiText("Kinetica", "Образец для ") + uiCount(instances, UiCount::InstanceOf) +
                                   uiText("Kinetica", ": правка формы и компонентов меняет все"));
    } else {
        instanceLink_->clearMessage();
    }
}

void SceneBuilder::fillDetails() {
    const auto master = [this](uint32_t id) { return masterById(id); };
    fillSelected(rigidFields_, shapeDraft_, master);
    fillSelected(colliderFields_, shapeDraft_, master);
    // A free body with no collider falls through everything (assembly_check's no_collider): said in its card with the
    // one click that fixes it - a newcomer added the body and the collider in two passes through the menu, 12 calls.
    if (looseBody_) {
        ke::Value found = ke::Value::map();
        std::string error;
        bool loose = false;
        if (selection_.size() == 1 && ke::findSceneOp("assembly_check")->query(graph_, ke::Value::map(), found, error))
            for (const ke::Value& p : found["problems"].items())
                loose = loose || (p["kind"].text("") == "no_collider" && uint32_t(p["id"].number(0)) == masterOf(selection_.front()));
        if (loose)
            looseBody_->showMessage(uiText("Kinetica", "Без коллайдера тело упадёт сквозь пол и всё остальное"), uiText("Kinetica", "Добавить коллайдер"),
                                    [this] { setRoleOfSelected(RoleIcon::Collider, true); });
        else
            looseBody_->clearMessage();
    }
    // A mass of 0 is the shape's volume times the density: the field says what that is, not «0,000» (a tester read a
    // body of 1.4 kg as weighing nothing). A model's volume is known only at Play.
    if (auto* mass = rigidFields_ ? rigidFields_->findChild<QDoubleSpinBox*>("rigidMass") : nullptr; mass && mass->specialValueText() != "—") {
        const Entity* e = selection_.size() == 1 ? masterById(selection_.front()) : nullptr;
        mass->setSpecialValueText(!e ? uiText("Kinetica", "из плотности")
                                     : e->shape == ShapeKind::Mesh ? uiText("Kinetica", "из плотности · при «Пуске»")
                                                                   : QString(uiText("Kinetica", "из плотности · %1 кг")).arg(mass->locale().toString(double(ke::bodyMass(*e)), 'g', 3)));
    }
}

// The geometry's widgets into the entity; its components' numbers are their cards' (shapeFields).
void SceneBuilder::readDetails(Entity& e) const {
    e.shape = ShapeKind(shape_->currentIndex());
    e.size = size_->value();
    e.opacity = ke::Real(opacity_->value());
}

// The place rows, unless the thing's place is another's: a sensor on a joint stands where the joint is.
void SceneBuilder::showPlaceRows(uint32_t id) {
    const SensorObject* sensor = sensorById(id);
    object_->showPlace(!(sensor && findJoint(graph_, sensor->parent)));
}

void SceneBuilder::showTransform(const SceneObject& o) {
    filling_ = true;
    object_->setObject(o);
    showPlaceRows(o.id);
    if (const Entity* e = entityById(o.id)) size_->setValue(entityById(masterOf(e->id))->size);
    filling_ = false;
}

void SceneBuilder::fillWorld() { worldPanel_->setWorld(graph_.world); }

// One row per object; a group's members and an array's template under it, open.
void SceneBuilder::refreshList() {
    const QSignalBlocker quiet(list_);
    const bool wasFilling = filling_;
    filling_ = true;
    list_->clear();
    std::map<uint32_t, QTreeWidgetItem*> rows;
    std::map<uint32_t, uint32_t> under; // row id -> the row it hangs under
    static const QIcon faintUnlocked = [] { // the Outliner's way: the exception (locked) is what stands out
        QPixmap pm(36, 36);
        pm.setDevicePixelRatio(2.0);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setOpacity(0.28);
        controlIcon(ControlIcon::Unlocked, 18).paint(&p, QRect(0, 0, 18, 18));
        return QIcon(pm);
    }();
    auto row = [&](const SceneObject& o, const QIcon& icon, const QString& text) {
        auto* item = new QTreeWidgetItem;
        item->setText(0, text);
        item->setIcon(0, icon);
        item->setData(0, Qt::UserRole, o.id);
        item->setIcon(1, controlIcon(o.visible ? ControlIcon::Visible : ControlIcon::Hidden, 18));
        item->setIcon(2, o.locked ? controlIcon(ControlIcon::Locked, 18) : faintUnlocked); // an open lock is the usual: barely there
        item->setToolTip(1, uiText("Kinetica", "Видимость"));
        item->setToolTip(2, uiText("Kinetica", "Замок: мышь не выделяет и не двигает"));
        if (!o.visible) item->setForeground(0, QColor(120, 124, 132)); // hidden: greyed
        rows[o.id] = item;
        under[o.id] = o.parent;
    };
    for (const Group& g : graph_.groups) row(g, objectIcon(ObjectIcon::Group, 22), QString::fromStdString(g.name) + (g.glued ? uiText("Kinetica", " — склеено") : ""));
    std::set<uint32_t> masters; // shapes that instances share
    for (const Entity& e : graph_.entities)
        if (masterOf(e.id) != e.id) masters.insert(masterOf(e.id));
    const QIcon componentIcon = list_->style()->standardIcon(QStyle::SP_FileIcon);
    for (const Entity& e : graph_.entities) {
        const Entity r = resolveInstance(graph_, e);
        const bool linked = masterOf(e.id) != e.id || masters.count(e.id);
        row(e, shapeIcon(r.shape, 22), (linked ? "⧉ " : "") + rolesText(r) + (isHiddenTemplate(e) ? uiText("Kinetica", " (образец массива)") : ""));
        if (!isHandle(r)) {
            for (const PluginComponent& component : r.components) {
                const QJsonObject schema = componentType(component.type);
                const QString type = QString::fromStdString(component.type);
                auto* item = new QTreeWidgetItem(rows.at(e.id));
                item->setData(0, kPluginComponentRole, type);
                item->setIcon(0, componentIcon);
                const QString source = schema.value("source_file").toString();
                const QString label = schema.isEmpty() ? type + uiText("Kinetica", " — нет плагина") : schema.value("label").toString(type);
                item->setText(0, source.isEmpty() ? label : label + " (" + QFileInfo(source).fileName() + ")"); // its file at its name: «Висение (plugin.py)»
                const QString hint = uiText("Kinetica", "Правый щелчок — действия с компонентом");
                item->setToolTip(0, (source.isEmpty() ? type : source) + '\n' + hint);
            }
        }
    }
    for (const ArrayObject& a : graph_.arrays) {
        const ObjectIcon icon = a.pattern == ArrayPattern::Grid ? ObjectIcon::ArrayGrid : a.pattern == ArrayPattern::Circle ? ObjectIcon::ArrayCircle : ObjectIcon::ArrayLine;
        row(a, objectIcon(icon, 22), objectTitle(a.id));
        if (const Entity* t = entityById(a.templateId); t && isHiddenTemplate(*t) && !findObject(graph_, t->parent)) under[t->id] = a.id;
    }
    for (const Light& l : graph_.lights) row(l, sceneIcon(lightIcon(l.kind), 22), QString::fromStdString(l.name));
    for (const Force& f : graph_.forces) row(f, sceneIcon(forceIcon(f.shape, f.mode), 22), QString::fromStdString(f.name));
    for (const Camera& c : graph_.cameras)
        row(c, sceneIcon(SceneIcon::Camera, 22), QString::fromStdString(c.name) + (c.id == throughId_ ? uiText("Kinetica", " — вид через неё") : c.active ? uiText("Kinetica", " — активная") : ""));
    for (const SensorObject& s : graph_.sensors) row(s, deviceIcon(DeviceIcon(int(s.kind)), 22), QString::fromStdString(s.name));
    addJointRows(rows, under); // between the bodies they tie, a joint's sensors under it
    if (linksView_ && linksView_->isChecked()) linkRows(rows, under);
    for (auto& [id, item] : rows) {
        const auto parent = rows.find(under[id]);
        if (parent != rows.end() && parent->second != item) parent->second->addChild(item);
        else list_->addTopLevelItem(item);
    }
    addDeviceRows();
    refreshCodeEditorShortcuts();
    list_->expandAll();
    applyListFilter();
    syncListSelection();
    filling_ = wasFilling;
}

void SceneBuilder::applyListFilter() {
    const QString words = listFilter_ ? listFilter_->text().trimmed() : QString();
    std::function<bool(QTreeWidgetItem*)> keep = [&](QTreeWidgetItem* row) { // a row stays when it or a child matches
        bool any = words.isEmpty() || row->text(0).contains(words, Qt::CaseInsensitive);
        for (int k = 0; k < row->childCount(); ++k) any = keep(row->child(k)) || any;
        row->setHidden(!any);
        return any;
    };
    for (int k = 0; k < list_->topLevelItemCount(); ++k) keep(list_->topLevelItem(k));
}

void SceneBuilder::refreshCodeEditorShortcuts() {
    const QSignalBlocker quiet(list_);
    list_->findChild<GraphScriptRows*>()->refresh();
    CodeEditorShortcut shortcut;
    for (QTreeWidgetItemIterator it(list_); *it; ++it) {
        auto* row = *it;
        const QString type = row->data(0, kPluginComponentRole).toString();
        if (type.isEmpty() || componentType(type.toStdString()).value("source_file").toString().isEmpty()) continue;
        if (shortcut.icon.isNull()) shortcut = codeEditorShortcut();
        const QString source = componentType(type.toStdString()).value("source_file").toString();
        row->setIcon(0, sourceFileIcon(list_->style()->standardIcon(QStyle::SP_FileIcon), shortcut.icon)); // one icon: the file and its editor's mark
        row->setToolTip(0, source + '\n' + QString(uiText("Kinetica", "Щелчок — открыть в %1; правый щелчок — действия с компонентом")).arg(shortcut.label));
    }
}

// Only the components the object has get a card; the rigid card warns when there is no collider.
void SceneBuilder::refreshSections() {
    const std::vector<RoleIcon> all = commonRoles();
    for (int k = 0; k < int(RoleIcon::Count); ++k) cards_[k]->setVisible(std::find(all.begin(), all.end(), RoleIcon(k)) != all.end());

}

// The icon and name of the active object - or "3 объекта" -, and the components all of them have.
void SceneBuilder::refreshHeader() {
    const SceneObject* o = selectedObject();
    if (!o) return;
    const Entity* e = entityById(o->id);
    const QIcon kind = kindIcon(o->id, 44); // a light or a camera
    const QIcon icon = e ? shapeIcon(resolveInstance(graph_, *e).shape, 44)
                         : !kind.isNull() ? kind : objectIcon(groupById(o->id) ? ObjectIcon::Group : ObjectIcon::ArrayLine, 44);
    headerIcon_->setPixmap(icon.pixmap(44, 44));
    headerName_->setText(selection_.size() > 1 ? uiText("Kinetica", "Выбрано: ") + uiCount(int(selection_.size()), UiCount::Object) : objectTitle(o->id));
    QLayout* chips = headerChips_->layout();
    while (QLayoutItem* it = chips->takeAt(0)) {
        delete it->widget();
        delete it;
    }
    for (RoleIcon role : commonRoles()) {
        auto* chip = new QLabel;
        chip->setPixmap(rolePixmap(role, 20));
        chip->setToolTip(roleTitle(role));
        chips->addWidget(chip);
    }
    const bool shapes = e && selectedEntities().size() == selection_.size();
    if (chips->count() == 0 && shapes) chips->addWidget(new QLabel(selection_.size() > 1 ? uiText("Kinetica", "общих компонентов нет — правка идёт всем сразу")
                                                                                            : uiText("Kinetica", "Геометрия")));
    else if (chips->count() == 0)
        chips->addWidget(new QLabel(groupById(o->id)    ? uiText("Kinetica", "группа")
                                    : arrayById(o->id)  ? uiText("Kinetica", "массив копий")
                                    : lightById(o->id)  ? uiText("Kinetica", "свет — для глаза, физика его не видит")
                                    : cameraById(o->id) ? uiText("Kinetica", "камера — через неё вид и скриншоты")
                                    : forceById(o->id)  ? uiText("Kinetica", "сила — толкает тела мира")
                                    : sensorById(o->id) ? (findJoint(graph_, sensorById(o->id)->parent) ? uiText("Kinetica", "датчик — на сочленении, считает его ход")
                                                                                                        : uiText("Kinetica", "датчик — едет на своём теле, читает мир как плата"))
                                                        : uiText("Kinetica", "разные объекты")));
    static_cast<QHBoxLayout*>(chips)->addStretch(1);
}

// What does not work for the selected object as it is, in one sentence, and the button that fixes
// it (InlineBanner). Nothing is refused silently: the rigid card says itself when a body has no
// collider (refreshSections); a message about the whole scene stays until ▶.
void SceneBuilder::refreshBanner() {
    if (!stickyBanner_) banner_->clearMessage();
}

// Assign a dropped image to the exact object hit, using the inspector's single undo operation.
void SceneBuilder::assignImage(uint32_t id, const QString& file) {
    const Entity* e = entityById(id);
    if (!editing() || !e || e->locked) return;
    select(id);
    texture_->assignImage(file);
}

// The eye or the lock pressed in the scene list switches at once and leaves the selection as it was, as an outliner's toggles do:
// were the press to select the row first, the list would be rebuilt under the mouse and the click that was to switch them lost -
// a locked object could not be unlocked there.
bool SceneBuilder::listEvent(QObject* watched, QEvent* event) {
    const QEvent::Type type = event->type();
    if (watched == list_) { // the keys of the list itself (the name being typed has its own field)
        const bool key = type == QEvent::KeyPress || type == QEvent::ShortcutOverride; // Esc while dragging is the drag's, not the window's
        const int k = key ? static_cast<QKeyEvent*>(event)->key() : 0;
        if (k == Qt::Key_Escape && !listDragged_.empty()) return event->accept(), type == QEvent::KeyPress ? (endListDrag(), true) : true;
        if (k == Qt::Key_F2 && GraphScriptRows::owns(list_->currentItem())) return true;
        if (k == Qt::Key_F2 && selectedId_ && type == QEvent::KeyPress) return startRename(selectedId_), true;
        return false;
    }
    if (type != QEvent::MouseButtonPress && type != QEvent::MouseButtonDblClick && type != QEvent::MouseMove && type != QEvent::MouseButtonRelease)
        return false;
    const auto* m = static_cast<QMouseEvent*>(event);
    const QPoint at = m->position().toPoint();
    switch (type) {
    case QEvent::MouseButtonPress:
    case QEvent::MouseButtonDblClick: {
        listKeys_ = m->modifiers();
        const QModelIndex index = list_->indexAt(at);
        const uint32_t id = index.isValid() ? index.siblingAtColumn(0).data(Qt::UserRole).toUInt() : 0;
        const auto* rowObject = objectById(id);
        const bool draggable = rowObject ? !rowObject->locked : ke::findJoint(graph_, id) != nullptr;
        listPress_ = m->button() == Qt::LeftButton && index.column() == 0 && draggable ? at : QPoint(-1, -1);
        if (m->button() != Qt::LeftButton || (index.column() != 1 && index.column() != 2) || !objectById(id)) return false;
        index.column() == 1 ? toggleVisible(id) : toggleLocked(id);
        return true;
    }
    case QEvent::MouseMove:
        if (!(m->buttons() & Qt::LeftButton) || listPress_.x() < 0) return false;
        if (listDragged_.empty()) { // past the drag distance: the selected rows go, or the pressed one alone
            if ((at - listPress_).manhattanLength() < QApplication::startDragDistance()) return false;
            const uint32_t id = list_->indexAt(listPress_).siblingAtColumn(0).data(Qt::UserRole).toUInt();
            // Joint rows may bind to a graph node but cannot be reparented like bodies.
            if (ke::findJoint(graph_, id)) listDragged_ = {id};
            else listDragged_ = isSelected(id) ? selectionRoots() : ke::topmost(graph_, {id});
            if (listDragged_.empty()) return listPress_ = QPoint(-1, -1), false;
        }
        if (!ke::findJoint(graph_, listDragged_.front())) listDragTo(at);
        emit sceneRowDrag(listDragged_.size() == 1 ? listDragged_.front() : 0,
                          list_->viewport()->mapToGlobal(at), false);
        return true;
    case QEvent::MouseButtonRelease: {
        listPress_ = QPoint(-1, -1);
        if (listDragged_.empty()) return false;
        QRect mark;
        const std::vector<uint32_t> dragged = listDragged_;
        endListDrag();
        const QScopedValueRollback<bool> picking(listPicking_, true); // the list stays in front with what was dropped selected
        if (list_->viewport()->rect().contains(at)) {
            if (!ke::findJoint(graph_, dragged.front())) hangUnder(dragged, listDropParent(at, mark));
        } else if (dragged.size() == 1) emit sceneRowDrag(dragged.front(), list_->viewport()->mapToGlobal(at), true);
        return true; // not a click on the row it was dropped on
    }
    default:
        return false;
    }
}

uint32_t SceneBuilder::listDropParent(const QPoint& at, QRect& mark) const {
    const int width = list_->viewport()->width();
    const QTreeWidgetItem* row = list_->itemAt(at);
    if (!row) { // below the rows: back to the root, a line under the last one
        const QTreeWidgetItem* last = list_->topLevelItem(list_->topLevelItemCount() - 1);
        while (last && last->childCount()) last = last->child(last->childCount() - 1);
        mark = QRect(0, last ? list_->visualItemRect(last).bottom() : 0, width, 2);
        return 0;
    }
    if (row->data(0, kPluginComponentRole).isValid()) {
        const auto* owner = row->parent();
        const QRect r = list_->visualItemRect(owner);
        mark = QRect(0, r.top(), width, r.height());
        return owner->data(0, Qt::UserRole).toUInt();
    }
    const uint32_t id = row->data(0, Qt::UserRole).toUInt();
    const QRect r = list_->visualItemRect(row);
    const int edge = r.height() / 4;
    if (at.y() > r.top() + edge && at.y() < r.bottom() - edge) return mark = QRect(0, r.top(), width, r.height()), id; // onto it: under it
    mark = QRect(r.left(), at.y() <= r.top() + edge ? r.top() - 1 : r.bottom(), width - r.left(), 2); // at its edge: beside it
    const SceneObject* o = object(id);
    return o ? o->parent : 0;
}

void SceneBuilder::listDragTo(const QPoint& at) {
    QRect mark;
    const uint32_t parent = listDropParent(at, mark);
    const bool inside = list_->viewport()->rect().contains(at);
    const ke::Hang hang = ke::canHang(graph_, listDragged_, parent);
    const bool can = inside && hang == ke::Hang::Yes;
    const QColor c = list_->palette().color(QPalette::Highlight);
    dropMark_->setStyleSheet(mark.height() > 2 ? QString("border: 2px solid %1; border-radius: 3px;").arg(c.name()) : QString("background: %1;").arg(c.name()));
    dropMark_->setGeometry(mark);
    dropMark_->setVisible(can);
    list_->viewport()->setCursor(can ? Qt::DragMoveCursor : inside ? Qt::ForbiddenCursor : Qt::ArrowCursor);
    const uint32_t now = can ? parent : inside ? UINT32_MAX - 1 - uint32_t(hang) : UINT32_MAX; // outside the list: let go - nothing
    if (std::exchange(dropParent_, now) == now) return;
    const QString what = listDragged_.size() == 1 ? objectTitle(listDragged_[0]) : uiCount(int(listDragged_.size()), UiCount::Object);
    emit statusMessage(now == UINT32_MAX ? uiText("Kinetica", "Отпустите здесь — ничего не изменится") : hang == ke::Hang::SensorOffBody   ? uiText("Kinetica", "Сюда нельзя: датчик ставится на тело или сустав")
                       : hang == ke::Hang::OntoJointOrSensor ? uiText("Kinetica", "Сюда нельзя: в сустав и в датчик кладётся только датчик")
                       : !can                             ? uiText("Kinetica", "Сюда нельзя: объект не кладётся внутрь себя или того, что в нём")
                       : parent ? QString(uiText("Kinetica", "Отпустите — «%1» будет внутри «%2»")).arg(what, objectTitle(parent))
                                : QString(uiText("Kinetica", "Отпустите — «%1» в корне сцены")).arg(what));
}

void SceneBuilder::endListDrag() {
    listPress_ = QPoint(-1, -1);
    listDragged_.clear();
    emit sceneRowDrag(0, {}, false);
    dropParent_ = UINT32_MAX;
    dropMark_->hide();
    list_->viewport()->unsetCursor();
}

void SceneBuilder::startRename(uint32_t id) {
    const SceneObject* o = object(id);
    if (!o || o->locked) return;
    for (QTreeWidgetItemIterator it(list_); *it; ++it)
        if ((*it)->data(0, Qt::UserRole).toUInt() == id) {
            const QSignalBlocker quiet(list_); // the bare name to edit, not the row's words (« — rigid»)
            (*it)->setFlags((*it)->flags() | Qt::ItemIsEditable);
            (*it)->setText(0, QString::fromStdString(o->name));
            renaming_ = id;
            list_->editItem(*it, 0);
            return;
        }
}

// The row's name typed (F2): the same edit as scene_set line name - in the journal and the console, a joint's too.
bool SceneBuilder::rename(uint32_t id, const QString& name) {
    const ke::JointObject* joint = ke::findJoint(graph_, id);
    const SceneObject* o = objectById(id);
    const std::string was = joint ? joint->name : o ? o->name : std::string();
    if ((!o && !joint) || name.isEmpty() || was == name.toStdString()) return refreshList(), false;
    flushCode();
    remember();
    coreEdit([&](SceneGraph& g) { ke::renameObject(g, id, name.toStdString()); return 0; });
    const QJsonObject args{{"id", int(id)}, {"line", "name"}, {"values", QJsonArray{name}}};
    codeAction("scene_set", "ed." + ApiConsole::pythonCall("scene_set", args), args, false);
    refreshList();
    fillInspector();
    applyEdit(id);
    return true;
}

bool SceneBuilder::hangUnder(const std::vector<uint32_t>& ids, uint32_t parent) {
    const std::vector<uint32_t> roots = ke::topmost(graph_, ids);
    if (roots.empty() || ke::canHang(graph_, roots, parent) != ke::Hang::Yes ||
        std::all_of(roots.begin(), roots.end(), [&](uint32_t id) { return object(id)->parent == parent; })) return false;
    QStringList named;
    for (uint32_t id : roots) named << QString::number(id);
    flushCode();
    remember();
    coreEdit([&](SceneGraph& g) { ke::setParent(g, roots, parent); return 0; });
    refreshList();
    setSelection(roots, roots.back());
    applyEdit(0);
    codeAction("scene_set_parent", QString("ed.scene_set_parent(ids=[%1], parent=%2)").arg(named.join(", ")).arg(parent),
               {{"ids", jsonIds(roots)}, {"parent", int(parent)}}, false);
    return true;
}
