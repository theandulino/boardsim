#pragma once
#include "sim.h"
#include "imgui.h"
struct View3dIn { Sim* sim; int sel = -1, selNet = -1; bool volts = true, labels = true, parts = true, holding = false; ImU32 (*color)(int net); };
void view3dReset(const Board& b);
int view3d(const View3dIn& in, float scale);     // draws into the rest of the current window, returns the part under the mouse
int view3dRemoteKey(const ImVec2& mouse);        // which of the two remote control buttons is nearer
