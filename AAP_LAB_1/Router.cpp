// Router.cpp
#include "Router.h"
#include <iostream>
#include <cmath>
#include <fstream>

bool hasConflict(const ChannelState& state, int n1, int n2) {
    if (n1 == 0 || n2 == 0) return false;
    return state.constraints.count({min(n1, n2), max(n1, n2)}) > 0;
}

// 耦合限制 - 恢復檢查，配合各處的 fallback 使用
// 優先避免 coupling，但不會因此開新 track
bool isSafeFromCoupling(const ChannelState& state, int net_id, int target_y) {
    if (net_id == 0) return true;
    int max_y = state.tracks.size() - 1;
    if (target_y + 1 <= max_y) {
        if (hasConflict(state, net_id, state.tracks[target_y + 1])) return false;
    }
    if (target_y - 1 >= 1) {
        if (hasConflict(state, net_id, state.tracks[target_y - 1])) return false;
    }
    return true;
}



// ==========================================
// Greedy Routing Engine
// ==========================================

int findEmptyTrack(const ChannelState& state, int net_id, bool from_bottom, int current_x, const RouterParams& params) {
    int max_y = state.tracks.size() - 1;
    if (max_y <= 1) return -1;

    int mid_y = state.tracks.size() / 2;
    if (mid_y == 0) mid_y = 1;

    int lifespan = state.nets.at(net_id).max_x - current_x;
    bool is_long_net = (lifespan >= params.long_net_threshold);

    if (!is_long_net) {
        if (from_bottom) {
            for (int y = 1; y < max_y; ++y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y;
            }
        } else {
            for (int y = max_y - 1; y > 0; --y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y;
            }
        }
    } else {
        if (from_bottom) {
            for (int y = mid_y; y >= 1; --y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y;
            }
            for (int y = mid_y + 1; y < max_y; ++y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y;
            }
        } else {
            for (int y = mid_y; y < max_y; ++y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y;
            }
            for (int y = mid_y - 1; y >= 1; --y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y;
            }
        }
    }

    // Fallback：接受 coupling-unsafe 的空 track
    if (from_bottom) {
        for (int y = 1; y < max_y; ++y) {
            if (state.tracks[y] == 0) return y;
        }
    } else {
        for (int y = max_y - 1; y > 0; --y) {
            if (state.tracks[y] == 0) return y;
        }
    }

    return -1;
}

// ==========================================
// connectPins - 整合版（合併了 preJog + CROSS Recovery）
// ==========================================
void connectPins(ChannelState& state, int x, const RouterParams& params) {
    int top_pin = state.top_pins[x];
    int bot_pin = state.bottom_pins[x];
    int max_y = state.tracks.size() - 1;

    bool top_connected = false;
    bool bot_connected = false;

    int top_target = -1;
    int bot_target = -1;

    // === 第一階段：決定初始 target ===
    if (top_pin != 0) {
        if (!state.nets[top_pin].active_tracks.empty()) {
            top_target = *state.nets[top_pin].active_tracks.rbegin();
        } else {
            top_target = findEmptyTrack(state, top_pin, false, x, params);
        }
    }

    if (bot_pin != 0) {
        if (!state.nets[bot_pin].active_tracks.empty()) {
            bot_target = *state.nets[bot_pin].active_tracks.begin();
        } else {
            bot_target = findEmptyTrack(state, bot_pin, true, x, params);
        }
    }

    // === 第二階段：CROSS 檢測 + 修正 ===
    if (top_pin != 0 && bot_pin != 0 && top_pin != bot_pin) {
        int mid_y = state.tracks.size() / 2;
        if (mid_y == 0) mid_y = 1;

        // 情況 A：兩者都有 target，但會交叉
        if (top_target != -1 && bot_target != -1 && top_target <= bot_target) {
            bool resolved = false;

            // 修正方案 1：幫 top_pin 在 bot_target 上方找替代空 track
            // 先找 coupling-safe
            for (int y = max_y - 1; y > bot_target; --y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, top_pin, y)) {
                    state.tracks[y] = top_pin;
                    state.nets[top_pin].active_tracks.insert(y);
                    top_target = y;
                    resolved = true;
                    break;
                }
            }
            // Fallback: coupling-unsafe
            if (!resolved) {
                for (int y = max_y - 1; y > bot_target; --y) {
                    if (state.tracks[y] == 0) {
                        state.tracks[y] = top_pin;
                        state.nets[top_pin].active_tracks.insert(y);
                        top_target = y;
                        resolved = true;
                        break;
                    }
                }
            }

            // 修正方案 2：幫 bot_pin 在 top_target 下方找替代空 track
            if (!resolved) {
                for (int y = 1; y < top_target; ++y) {
                    if (state.tracks[y] == 0 && isSafeFromCoupling(state, bot_pin, y)) {
                        state.tracks[y] = bot_pin;
                        state.nets[bot_pin].active_tracks.insert(y);
                        bot_target = y;
                        resolved = true;
                        break;
                    }
                }
            }
            if (!resolved) {
                for (int y = 1; y < top_target; ++y) {
                    if (state.tracks[y] == 0) {
                        state.tracks[y] = bot_pin;
                        state.nets[bot_pin].active_tracks.insert(y);
                        bot_target = y;
                        resolved = true;
                        break;
                    }
                }
            }

            // 都找不到替代：退回 kill 邏輯
            if (!resolved) {
                if (top_target > mid_y) {
                    bot_target = -1;
                } else if (bot_target < mid_y) {
                    top_target = -1;
                } else {
                    top_target = -1;
                    bot_target = -1;
                }
            }
        }

        // 情況 B：Top 被 kill 了，Bot 有 target
        if (top_target == -1 && bot_target != -1) {
            bool recovered = false;
            // 先找 coupling-safe
            for (int y = max_y - 1; y > bot_target; --y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, top_pin, y)) {
                    state.tracks[y] = top_pin;
                    state.nets[top_pin].active_tracks.insert(y);
                    top_target = y;
                    recovered = true;
                    break;
                }
            }
            // Fallback
            if (!recovered) {
                for (int y = max_y - 1; y > bot_target; --y) {
                    if (state.tracks[y] == 0) {
                        state.tracks[y] = top_pin;
                        state.nets[top_pin].active_tracks.insert(y);
                        top_target = y;
                        recovered = true;
                        break;
                    }
                }
            }
            if (!recovered && bot_target >= mid_y) {
                bot_target = -1;
            }
        }

        // 情況 C：Bot 被 kill 了，Top 有 target
        if (bot_target == -1 && top_target != -1) {
            bool recovered = false;
            for (int y = 1; y < top_target; ++y) {
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, bot_pin, y)) {
                    state.tracks[y] = bot_pin;
                    state.nets[bot_pin].active_tracks.insert(y);
                    bot_target = y;
                    recovered = true;
                    break;
                }
            }
            if (!recovered) {
                for (int y = 1; y < top_target; ++y) {
                    if (state.tracks[y] == 0) {
                        state.tracks[y] = bot_pin;
                        state.nets[bot_pin].active_tracks.insert(y);
                        bot_target = y;
                        recovered = true;
                        break;
                    }
                }
            }
            if (!recovered && top_target < mid_y) {
                top_target = -1;
            }
        }
    }

    // === 第三階段：單一 pin 的 fallback ===
    if (top_pin != 0 && top_target == -1 && (bot_pin == 0 || bot_target != -1)) {
        int fallback = findEmptyTrack(state, top_pin, true, x, params);
        if (fallback != -1) {
            if (bot_target == -1 || fallback > bot_target) {
                top_target = fallback;
            }
        }
    }
    if (bot_pin != 0 && bot_target == -1 && (top_pin == 0 || top_target != -1)) {
        int fallback = findEmptyTrack(state, bot_pin, false, x, params);
        if (fallback != -1) {
            if (top_target == -1 || fallback < top_target) {
                bot_target = fallback;
            }
        }
    }

    // === 第四階段：執行連接 ===
    if (top_target != -1) {
        state.nets[top_pin].addVertical(x, top_target, max_y);
        state.tracks[top_target] = top_pin;
        state.nets[top_pin].active_tracks.insert(top_target);
        top_connected = true;
    }

    if (bot_target != -1) {
        state.nets[bot_pin].addVertical(x, 0, bot_target);
        state.tracks[bot_target] = bot_pin;
        state.nets[bot_pin].active_tracks.insert(bot_target);
        bot_connected = true;
    }

    state.unconnected_top = (top_pin != 0 && !top_connected) ? top_pin : 0;
    state.unconnected_bot = (bot_pin != 0 && !bot_connected) ? bot_pin : 0;
}

// ==========================================
// buildVerticalOwnerMap - 記錄垂直層的佔用者
// ==========================================
vector<int> buildVerticalOwnerMap(const ChannelState& state, int x) {
    int max_y = state.tracks.size() - 1;
    vector<int> v_owner(max_y + 1, 0);

    for (const auto& pair : state.nets) {
        int owner_net = pair.first;
        for (const auto& seg : pair.second.segments) {
            if (seg.type == 'V' && seg.x1 == x) {
                int y_lo = min(seg.y1, seg.y2);
                int y_hi = max(seg.y1, seg.y2);
                for (int y = y_lo; y <= y_hi; ++y) {
                    if (v_owner[y] == 0) {
                        v_owner[y] = owner_net;
                    }
                }
            }
        }
    }

    int mid_y = state.tracks.size() / 2;
    if (mid_y == 0) mid_y = 1;

    if (state.unconnected_bot != 0) {
        for (int y = 0; y <= mid_y; ++y) {
            if (v_owner[y] == 0) v_owner[y] = -1;
        }
    }

    if (state.unconnected_top != 0) {
        for (int y = mid_y; y <= max_y; ++y) {
            if (v_owner[y] == 0) v_owner[y] = -1;
        }
    }

    return v_owner;
}

void collapseSplitNets(ChannelState& state, int x) {
    int max_y = state.tracks.size() - 1;
    vector<int> v_owner = buildVerticalOwnerMap(state, x);

    for (auto& pair : state.nets) {
        Net& net = pair.second;
        if (net.active_tracks.size() <= 1) continue;

        auto it = net.active_tracks.begin();
        while (next(it) != net.active_tracks.end()) {
            int y1 = *it;
            int y2 = *next(it);

            bool can_merge = true;
            for (int y = y1; y <= y2; ++y) {
                if (v_owner[y] == -1) { can_merge = false; break; }
                if (v_owner[y] != 0 && v_owner[y] != net.id) { can_merge = false; break; }
            }

            if (can_merge) {
                net.addVertical(x, y1, y2);
                for (int y = y1; y <= y2; ++y) v_owner[y] = net.id;
                state.tracks[y1] = 0;
                it = net.active_tracks.erase(it);
            } else {
                ++it;
            }
        }
    }
}

int getJogDirection(const ChannelState& state, int net_id, int current_x, const RouterParams& params) {
    int SNC = params.snc;
    int end_x = min(current_x + SNC, state.nets.at(net_id).max_x);
    for (int x = current_x + 1; x <= end_x; ++x) {
        if (state.top_pins[x] == net_id) return 1;
        if (state.bottom_pins[x] == net_id) return -1;
    }
    return 0;
}

void jogToTarget(ChannelState& state, int x, const RouterParams& params) {
    int max_y = state.tracks.size() - 1;
    vector<int> v_owner = buildVerticalOwnerMap(state, x);

    struct JogTask {
        int net_id;
        int current_y;
        int direction;
    };

    vector<JogTask> rising_tasks;
    vector<JogTask> falling_tasks;

    for (auto& pair : state.nets) {
        Net& net = pair.second;
        if (net.active_tracks.empty() || net.max_x <= x) continue;

        int direction = getJogDirection(state, net.id, x, params);
        if (direction == 0) continue;

        int current_y = (direction == 1) ? *net.active_tracks.rbegin() : *net.active_tracks.begin();

        if (direction == 1) rising_tasks.push_back({net.id, current_y, direction});
        else falling_tasks.push_back({net.id, current_y, direction});
    }

    sort(rising_tasks.begin(), rising_tasks.end(),
         [](const JogTask& a, const JogTask& b) { return a.current_y > b.current_y; });
    sort(falling_tasks.begin(), falling_tasks.end(),
         [](const JogTask& a, const JogTask& b) { return a.current_y < b.current_y; });

    auto execute_jog = [&](const JogTask& task) {
        Net& net = state.nets[task.net_id];
        int current_y = task.current_y;
        int direction = task.direction;
        int best_y = current_y;

        if (direction == 1) {
            for (int y = current_y + 1; y < max_y; ++y) {
                if (v_owner[y] == -1) break;
                if (v_owner[y] != 0 && v_owner[y] != net.id) break;
                if (state.tracks[y] == 0) {
                    // 優先選 coupling-safe 的位置
                    if (isSafeFromCoupling(state, net.id, y)) {
                        best_y = y;
                    } else if (best_y == current_y) {
                        best_y = y; // fallback
                    }
                }
            }
        } else {
            for (int y = current_y - 1; y >= 1; --y) {
                if (v_owner[y] == -1) break;
                if (v_owner[y] != 0 && v_owner[y] != net.id) break;
                if (state.tracks[y] == 0) {
                    if (isSafeFromCoupling(state, net.id, y)) {
                        best_y = y;
                    } else if (best_y == current_y) {
                        best_y = y; // fallback
                    }
                }
            }
        }

        if (best_y != current_y) {

            net.addVertical(x, current_y, best_y);

            
            int y_lo = min(current_y, best_y);
            int y_hi = max(current_y, best_y);
            for (int y = y_lo; y <= y_hi; ++y) v_owner[y] = net.id;
            state.tracks[best_y] = net.id;
            state.tracks[current_y] = 0;
            net.active_tracks.erase(current_y);
            net.active_tracks.insert(best_y);
        }
    };

    for (const auto& task : rising_tasks) execute_jog(task);
    for (const auto& task : falling_tasks) execute_jog(task);
}

void addTrackIfNeeded(ChannelState& state, int x) {
    if (state.unconnected_top == 0 && state.unconnected_bot == 0) return;

    int mid_y = state.tracks.size() / 2;
    if (mid_y == 0) mid_y = 1;

    int neighbor_down = state.tracks[mid_y - 1];
    int neighbor_up = (mid_y < (int)state.tracks.size()) ? state.tracks[mid_y] : 0;

    vector<int> new_block;
    int current_top_of_block = neighbor_down;

    if (state.unconnected_bot != 0) {
        int pin = state.unconnected_bot;
        if (hasConflict(state, pin, current_top_of_block)) {
            new_block.push_back(0);
        }
        new_block.push_back(pin);
        current_top_of_block = pin;
    }

    if (state.unconnected_top != 0) {
        int pin = state.unconnected_top;
        if (hasConflict(state, pin, current_top_of_block)) {
            new_block.push_back(0);
        }
        new_block.push_back(pin);
        current_top_of_block = pin;
    }

    if (hasConflict(state, current_top_of_block, neighbor_up)) {
        new_block.push_back(0);
    }

    int num_new_tracks = new_block.size();

    while (state.track_origins.size() < state.tracks.size()) {
        state.track_origins.push_back("Initial Config");
    }

    state.tracks.insert(state.tracks.begin() + mid_y, num_new_tracks, 0);

    for (int i = 0; i < num_new_tracks; ++i) {
        int pin = new_block[i];
        TrackRecord rec;
        rec.column = x;
        rec.y_index = mid_y + i;
        if (pin == 0) { rec.pin_id = 0; rec.pin_type = "Firewall"; }
        else if (pin == state.unconnected_top) { rec.pin_id = pin; rec.pin_type = "Top_Pin"; }
        else if (pin == state.unconnected_bot) { rec.pin_id = pin; rec.pin_type = "Bottom_Pin"; }
        rec.total_tracks = state.tracks.size();
        state.track_history.push_back(rec);
    }

    for (auto& pair : state.nets) {
        Net& net = pair.second;
        if (!net.active_tracks.empty()) {
            std::set<int> updated_tracks;
            for (int y : net.active_tracks) {
                if (y >= mid_y) updated_tracks.insert(y + num_new_tracks);
                else updated_tracks.insert(y);
            }
            net.active_tracks = updated_tracks;
        }
        for (auto& seg : net.segments) {
            if (seg.type == 'H') {
                if (seg.y1 >= mid_y) { seg.y1 += num_new_tracks; seg.y2 += num_new_tracks; }
            } else if (seg.type == 'V') {
                int min_y = min(seg.y1, seg.y2);
                int max_y_seg = max(seg.y1, seg.y2);
                if (min_y >= mid_y) { seg.y1 += num_new_tracks; seg.y2 += num_new_tracks; }
                else if (min_y < mid_y && max_y_seg >= mid_y) {
                    if (seg.y1 >= mid_y) seg.y1 += num_new_tracks;
                    if (seg.y2 >= mid_y) seg.y2 += num_new_tracks;
                }
            }
        }
    }

    int max_y = state.tracks.size() - 1;
    int current_y = mid_y;
    for (int i = 0; i < num_new_tracks; ++i) {
        int pin = new_block[i];
        if (pin != 0) {
            state.tracks[current_y] = pin;
            state.nets[pin].active_tracks.insert(current_y);
            if (pin == state.unconnected_bot) {
                state.nets[pin].addVertical(x, 0, current_y);
                state.unconnected_bot = 0;
            } else if (pin == state.unconnected_top) {
                state.nets[pin].addVertical(x, current_y, max_y);
                state.unconnected_top = 0;
            }
        }
        current_y++;
    }
}

void extendToNextColumn(ChannelState& state, int x) {
    int max_y = state.tracks.size() - 1;
    bool needs_extension = false;
    for (int y = 1; y <= max_y; ++y) {
        int net_id = state.tracks[y];
        if (net_id != 0) {
            Net& net = state.nets[net_id];
            if (x >= net.max_x && net.active_tracks.size() == 1) {
                state.tracks[y] = 0;
                net.active_tracks.erase(y);
            } else {
                net.addHorizontal(x, y, x + 1);
                if (x >= net.max_x) needs_extension = true;
            }
        }
    }
    // 擴展機制：如果有 net 到達終點但還沒合併完，繼續擴展 column
    if (x == state.num_cols - 1) {
        bool has_unmerged = false;
        for (const auto& pair : state.nets) {
            const Net& net = pair.second;
            if (net.active_tracks.size() > 1) {
                has_unmerged = true;
                break;
            }
        }
        if ((needs_extension || has_unmerged) && state.num_cols < 1500) {
            state.top_pins.push_back(0);
            state.bottom_pins.push_back(0);
            state.num_cols++;
        }
    }
}

void printStepStatus(const ChannelState& state, int x) {
    cout << "\n============================================\n";
    cout << "Column " << x << " Processing Status\n";
    cout << "Top Pin: " << state.top_pins[x] << " | Bot Pin: " << state.bottom_pins[x] << "\n";
    cout << "--------------------------------------------\n";
    int max_y = state.tracks.size() - 1;
    for (int y = max_y; y >= 1; --y) {
        string origin = (y < (int)state.track_origins.size()) ? state.track_origins[y] : "Initial Config";
        cout << "  Track " << y << "\t[ Net: ";
        if (state.tracks[y] == 0) cout << "Empty";
        else cout << state.tracks[y];
        cout << " ]\t<- Created by: " << origin << "\n";
    }
    cout << "============================================\n";
}

void exportTrackReport(const ChannelState& state, const string& filename) {
    ofstream file(filename);
    if (!file.is_open()) {
        cerr << "Error: Could not create track report file." << endl;
        return;
    }
    file << "Sequence,Column,Pin_ID,Type,Inserted_At_Y,Current_Total_Tracks\n";
    for (size_t i = 0; i < state.track_history.size(); ++i) {
        const auto& rec = state.track_history[i];
        file << (i + 1) << "," << rec.column << "," << rec.pin_id << ","
             << rec.pin_type << "," << rec.y_index << "," << rec.total_tracks << "\n";
    }
    file.close();
    cout << "Track report exported to " << filename << endl;
}