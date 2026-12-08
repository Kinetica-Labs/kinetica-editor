#pragma once
// «Справка → Клавиши» (?): every key of the editor in one sheet, as Figma's, GitHub's and Gmail's ? opens it. The
// sheet is read from the window's own actions when it opens - grouped by their menu, the toolbars' and panels' ones
// under «Панели и инструменты» - so a new key shows up by itself and the sheet never goes stale; the mouse in the view
// comes from the control scheme's own hint (ControlScheme.h). A field on top filters the rows. Ctrl+K (CommandSearch)
// finds one command and runs it; this sheet shows them all.
#include "ControlScheme.h"

class QWidget;

void showKeySheet(QWidget* window, ControlScheme scheme);
