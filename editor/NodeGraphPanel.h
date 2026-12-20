// Graph canvas with optional scene bindings and a simulation-clock playback.
// graph_edit inspector takes on and optional page (properties, node, graph).
// graph_get.inspector and graph_get.inspector_page report this view independently of the draft.
#pragma once

class Viewport;
class EditorOps;
class ControllerKeys;
class QMainWindow;
class QToolBar;
class QToolButton;
class SceneBuilder;
class SimController;
class PlotPanel;
namespace graphui { class NetworkView; }
void bindNetworkPanel(QMainWindow*, graphui::NetworkView*);

QToolButton* addNodeGraph(QMainWindow*, QToolBar*, EditorOps*, SceneBuilder*, SimController*, PlotPanel*, ControllerKeys*, Viewport*);
