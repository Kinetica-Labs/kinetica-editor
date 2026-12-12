// A game controller where no reader is written yet (Windows, macOS): none found; the keys still drive (Gamepad.h).
#include "Gamepad.h"

std::unique_ptr<Gamepad> Gamepad::open() { return nullptr; }
