#pragma once
// A plugin's process and everything it starts, one group: asked to end together and, if they do not, ended together - a
// Nav2 a plugin started must not outlive the window (five were found alive two days after theirs). One file a platform, no
// #ifdef (CMakeLists.txt picks): ProcessGroup_linux.cpp (a process group; the plugin dies with the editor however the
// editor ends - PR_SET_PDEATHSIG), ProcessGroup_posix.cpp (a process group), ProcessGroup_win.cpp (a job object that
// ends what is in it when the editor's handle closes).
class QProcess;

namespace processgroup {
void lead(QProcess& p);              // before start: the process heads a group of its own, and what it starts joins it
void end(QProcess& p, bool hard);    // the whole group: asked to end (soft), or killed (hard)
} // namespace processgroup
