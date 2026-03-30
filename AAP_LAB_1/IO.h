// IO.h
#pragma once
#include "DataTypes.h"
#include <string>

void readInput(ChannelState& state, const std::string& filename);
void printRoutingResult(const ChannelState& state, const std::string& filename);