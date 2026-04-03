// Router.h
#pragma once
#include "DataTypes.h"

// 宣告所有在繞線過程中會用到的函式
bool hasConflict(const ChannelState& state, int n1, int n2);
bool isSafeFromCoupling(const ChannelState& state, int net_id, int target_y);
void connectPins(ChannelState& state, int x, const RouterParams& params);
void collapseSplitNets(ChannelState& state, int x);
void jogToTarget(ChannelState& state, int x, const RouterParams& params);
void addTrackIfNeeded(ChannelState& state, int x);
void extendToNextColumn(ChannelState& state, int x);
int findEmptyTrack(const ChannelState& state, int net_id, bool from_bottom, int current_x, const RouterParams& params);
void printStepStatus(const ChannelState& state, int x);
void exportTrackReport(const ChannelState& state, const string& filename);
int getJogDirection(const ChannelState& state, int net_id, int current_x, const RouterParams& params);
vector<int> buildVerticalOwnerMap( const ChannelState& state, int x);
int getCouplingPenalty(const ChannelState& state, int net_id, int target_y, int current_x);
