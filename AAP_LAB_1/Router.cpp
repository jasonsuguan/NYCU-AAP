// Router.cpp
#include "Router.h"
#include <iostream>
#include <cmath> 

bool hasConflict(const ChannelState& state, int n1, int n2) {
    if (n1 == 0 || n2 == 0) return false; // 其中一個是空軌道，絕對安全
    return state.constraints.count({min(n1, n2), max(n1, n2)}) > 0;
}

// 耦合限制
bool isSafeFromCoupling(const ChannelState& state, int net_id, int target_y) {
    if (net_id == 0) return true; // 空的 Net 當然安全
    
    int max_y = state.tracks.size() - 1;

    // 1. 檢查樓上鄰居 (target_y + 1)
    if (target_y + 1 <= max_y) {
        if (hasConflict(state, net_id, state.tracks[target_y + 1])) return false;
    }

    // 2. 檢查樓下鄰居 (target_y - 1)
    if (target_y - 1 >= 1) { 
        if (hasConflict(state, net_id, state.tracks[target_y - 1])) return false;
    }

    return true;
}

// ==========================================
// Greedy Routing Engine - 5 個核心步驟
// ==========================================

// 第一步的輔助函式：尋找最靠近邊緣的空Track
// 參數 from_bottom：如果是 true 代表從底部往上找，false 代表從頂部往下找
// 修改後的 findEmptyTrack：加入 state 和 net_id 參數
int findEmptyTrack(const ChannelState& state, int net_id, bool from_bottom) {
    int max_y = state.tracks.size() - 1;
    
    if (from_bottom) {
        // 從最底層的合法軌道 (y=1) 開始往上找
        for (int y = 1; y < max_y; ++y) {
            // 【新增檢查】：不僅要是空的，還要跟鄰居沒有仇！
            if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y; 
        }
    } else {
        // 從最頂層的合法軌道 (y=max_y-1) 開始往下找
        for (int y = max_y - 1; y > 0; --y) {
            // 【新增檢查】：不僅要是空的，還要跟鄰居沒有仇！
            if (state.tracks[y] == 0 && isSafeFromCoupling(state, net_id, y)) return y; 
        }
    }
    
    return -1; // 找不到「安全且空」的位置
}

void connectPins(ChannelState& state, int x) {
    int top_pin = state.top_pins[x];
    int bot_pin = state.bottom_pins[x];
    int max_y = state.tracks.size() - 1;

    // 紀錄這次是否成功接上 (留給 Step 4 檢查用)
    bool top_connected = false;
    bool bot_connected = false;

    // 先決定它們的目標軌道 (Target Y)
    int top_target = -1;
    int bot_target = -1;

    // 尋找 Top Pin 的目標 (已存在的軌道，或空軌道)
    if (top_pin != 0) {
        if (!state.nets[top_pin].active_tracks.empty()) {
            top_target = *state.nets[top_pin].active_tracks.rbegin();
        } else {
            top_target = findEmptyTrack(state, top_pin, false); // 由上往下找空位
        }
    }

    // 尋找 Bottom Pin 的目標
    if (bot_pin != 0) {
        if (!state.nets[bot_pin].active_tracks.empty()) {
            bot_target = *state.nets[bot_pin].active_tracks.begin();
        } else {
            bot_target = findEmptyTrack(state, bot_pin, true); // 由下往上找空位
        }
    }

    // =========================================================
    // 防短路檢查 (Ultimate Vertical Constraint Check)
    // 只有當上下都有 Pin，且是「不同的 Net」時，才需要防撞！
    // =========================================================
    if (top_pin != 0 && bot_pin != 0 && top_pin != bot_pin) {
        int mid_y = state.tracks.size() / 2;
        if (mid_y == 0) mid_y = 1;

        // 情況 A：兩者都有找到目標，但它們的目標會互相交叉
        if (top_target != -1 && bot_target != -1 && top_target <= bot_target) {
            // 我們必須犧牲其中一個，丟給 Step 4。
            // 為了避免稍後 Step 4 把它放在 mid_y 導致再次撞車，我們根據 mid_y 來決定犧牲誰
            if (top_target > mid_y) {
                bot_target = -1; // Top 夠高，犧牲 Bot 丟給 Step 4 (降落到 mid_y 不會撞)
            } else if (bot_target < mid_y) {
                top_target = -1; // Bot 夠低，犧牲 Top 丟給 Step 4 (上升到 mid_y 不會撞)
            } else {
                // 如果兩者剛好擠在正中央，最保險的做法是兩個都丟給 Step 4 去安排相鄰的新軌道
                top_target = -1;
                bot_target = -1;
            }
        }

        // 情況 B：Top 被犧牲了 (準備去 Step 4)，Bot 有找到目標。
        // Top 稍後會迫降到 mid_y。如果 Bot 的目標高於或等於 mid_y，Bot 往上衝就會貫穿 Top！
        if (top_target == -1 && bot_target != -1) {
            if (bot_target >= mid_y) {
                bot_target = -1; // 危險！必須連 Bot 一起犧牲丟給 Step 4
            }
        }

        // 情況 C：Bot 被犧牲了 (準備去 Step 4)，Top 有找到目標。
        // Bot 稍後會上升到 mid_y。如果 Top 的目標低於 mid_y，Top 往下衝就會貫穿 Bot！
        if (bot_target == -1 && top_target != -1) {
            if (top_target < mid_y) {
                top_target = -1; // 危險！必須連 Top 一起犧牲丟給 Step 4
            }
        }
    }
    // 執行安全的連接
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

    // 把沒接上的 Pin 記錄在 state 裡，等等交給 Step 4 處理
    state.unconnected_top = (top_pin != 0 && !top_connected) ? top_pin : 0;
    state.unconnected_bot = (bot_pin != 0 && !bot_connected) ? bot_pin : 0;
}

void collapseSplitNets(ChannelState& state, int x) {
    // TODO: Step 2 - 如果一個 Net 佔用了多條軌道，將其合併
    int max_y = state.tracks.size() - 1;
    
    // 建立一個陣列，用來記錄「目前這個 Column (x)」的垂直空間被誰佔用了。
    // true 代表該 Y 座標已經有垂直線經過，false 代表是空的。
    vector<bool> v_occupied(max_y + 1, false);

    // 【準備工作】：先把 Step 1 畫過的垂直線標記起來
    
    // 1. 直接讀取 Step 1 真正畫出來的實體垂直線
    for (const auto& pair : state.nets) {
        for (const auto& seg : pair.second.segments) {
            if (seg.type == 'V' && seg.x1 == x) { 
                for (int y = seg.y1; y <= seg.y2; ++y) {
                    v_occupied[y] = true;
                }
            }
        }
    }

    // 2. 無條件疊加 Step 4 即將生成的「幽靈垂直線」
    int mid_y = state.tracks.size() / 2;
    if (mid_y == 0) mid_y = 1;
    
    if (state.unconnected_bot != 0) {
        for (int y = 0; y <= mid_y; ++y) v_occupied[y] = true;
    }
    if (state.unconnected_top != 0) {
        for (int y = mid_y; y <= max_y; ++y) v_occupied[y] = true;
    }
    // 【開始大掃除】：走訪所有的 Net，找出佔用多條軌道的「貪心鬼」
    for (auto& pair : state.nets) {
        Net& net = pair.second;

        // 如果這個 Net 佔用的軌道數量 <= 1，代表它很乖，不需要合併，直接跳過
        if (net.active_tracks.size() <= 1) continue;

        // 這個 Net 佔用了多條軌道，我們試著把它們合併！
        // 為了簡單起見，我們嘗試把「最下面」的軌道，和「它上面那一條」軌道合併
        auto it = net.active_tracks.begin();
        while (next(it) != net.active_tracks.end()) {
            int y1 = *it;           // 下面的軌道
            int y2 = *next(it);     // 上面的軌道

            // 檢查 y1 到 y2 之間的垂直空間，有沒有被別人的垂直線擋住？
            bool can_merge = true;
            for (int y = y1; y <= y2; ++y) {
                if (v_occupied[y]) {
                    can_merge = false;
                    break;
                }
            }

            // 如果暢通無阻，我們就蓋電梯合併它！
            if (can_merge) {
                // 1. 畫一條垂直線連接 y1 和 y2
                net.addVertical(x, y1, y2);
                
                // 2. 更新垂直佔用狀態，以免稍後別的 Net 也想蓋在這裡
                for (int y = y1; y <= y2; ++y) v_occupied[y] = true;
                

                // 3. 【最重要的一步】：退租軌道！釋放 y1
                state.tracks[y1] = 0;            // 將通道上的該軌道設為空 (0)
                it = net.active_tracks.erase(it); // 從 Net 的佔用名單中剔除 y1
                
                // 注意：erase 會回傳下一個元素的 iterator，所以不用再 ++it
            } else {
                // 如果被擋住了，只好放棄合併，檢查下一組軌道
                ++it;
            }
        }
    }
}

// 輔助函式：預測 Net 的下一步走向 (Rising 或 Falling)
// 回傳值： 1 代表 Rising (要往上)
//        -1 代表 Falling (要往下)
//         0 代表不知道或不需要移動 (例如已經走到終點了)
// 假設我們設定 SNC = 10 (只看未來 10 步以內的目標)
int getJogDirection(const ChannelState& state, int net_id, int current_x) {
    int SNC = 20; 
    int end_x = min(current_x + SNC, state.nets.at(net_id).max_x);
    
    // 只在 SNC 的視距範圍內尋找
    for (int x = current_x + 1; x <= end_x; ++x) {
        if (state.top_pins[x] == net_id) return 1;  
        if (state.bottom_pins[x] == net_id) return -1; 
    }
    return 0; // 視距內沒有目標，保持穩定不動！
}
void jogToTarget(ChannelState& state, int x) {
    // TODO: Step 3 - 將 Net 往目標方向 (上方或下方) 移動
    int max_y = state.tracks.size() - 1;
    
    // 1. 重建這個 Column 的垂直佔用狀況 (X光片)
    // 因為 Step 1 和 Step 2 已經畫了一些垂直線，我們必須把它們找出來標記，避免撞車！
    vector<bool> v_occupied(state.tracks.size() + 1, false);
    for (const auto& pair : state.nets) {
        for (const auto& seg : pair.second.segments) {
            if (seg.type == 'V' && seg.x1 == x) { // 如果是在這個 Column 的垂直線
                for (int y = seg.y1; y <= seg.y2; ++y) {
                    v_occupied[y] = true;
                }
            }
        }
    }

    // 【新增】：把 Step 4 稍後即將要畫的垂直線，也當作「幽靈障礙物」標記起來！
    int mid_y = state.tracks.size() / 2;
    if (mid_y == 0) mid_y = 1;
    
    if (state.unconnected_bot != 0) {
        for (int y = 0; y <= mid_y; ++y) v_occupied[y] = true;
    }
    if (state.unconnected_top != 0) {
        for (int y = mid_y; y <= max_y; ++y) v_occupied[y] = true;
    }

    // 收集所有需要 Jogging 的任務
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

        int direction = getJogDirection(state, net.id, x);
        if (direction == 0) continue;

        int current_y = (direction == 1) ? *net.active_tracks.rbegin() : *net.active_tracks.begin();

        if (direction == 1) {
            rising_tasks.push_back({net.id, current_y, direction});
        } else if (direction == -1) {
            falling_tasks.push_back({net.id, current_y, direction});
        }
    }
    // ==========================================
    // 3. 階段二：根據高度排序 Priority
    // ==========================================
    // Rising (往上): Y 座標由大到小排序 (越上面的越先往上走)
    sort(rising_tasks.begin(), rising_tasks.end(), [](const JogTask& a, const JogTask& b) {
        return a.current_y > b.current_y; 
    });

    // Falling (往下): Y 座標由小到大排序 (越下面的越先往下走)
    sort(falling_tasks.begin(), falling_tasks.end(), [](const JogTask& a, const JogTask& b) {
        return a.current_y < b.current_y;
    });

    // ==========================================
    // 4. 階段三：定義執行邏輯，並依序執行
    // ==========================================
    auto execute_jog = [&](const JogTask& task) {
        Net& net = state.nets[task.net_id];
        int current_y = task.current_y;
        int direction = task.direction;
        int best_y = current_y;

        // 【安全檢查】：如果起點被佔用，直接放棄這次任務！
        // 注意：這裡本來是 continue，在 Lambda 裡面要改成 return (提早結束這個函式)
        if (v_occupied[current_y]) return; 

        // 嘗試往目標方向「探索」 (勇敢跨越水平線)
        if (direction == 1) { // Rising (往上找)
            for (int y = current_y + 1; y < max_y; ++y) {
                if (v_occupied[y]) break; 
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net.id, y)) {
                    best_y = y; 
                }
            }
        } else { // Falling (往下找)
            for (int y = current_y - 1; y >= 1; --y) { 
                if (v_occupied[y]) break; 
                if (state.tracks[y] == 0 && isSafeFromCoupling(state, net.id, y)) {
                    best_y = y; 
                }
            }
        }

        // MJL 限制
        int MJL = 0; 
        if (abs(best_y - current_y) < MJL) {
            best_y = current_y; 
        }

        // 執行切換車道
        if (best_y != current_y) {
            net.addVertical(x, current_y, best_y);
            
            int min_v = min(current_y, best_y);
            int max_v = max(current_y, best_y);
            for (int y = min_v; y <= max_v; ++y) {
                v_occupied[y] = true;
            }

            state.tracks[best_y] = net.id;
            state.tracks[current_y] = 0; 
            
            net.active_tracks.erase(current_y);
            net.active_tracks.insert(best_y);
        }
    };

    // 依序派發任務執行！(這會自然解決互相卡死的問題)
    for (const auto& task : rising_tasks) {
        execute_jog(task);
    }
    for (const auto& task : falling_tasks) {
        execute_jog(task);
    }

}

void addTrackIfNeeded(ChannelState& state, int x) {
    if (state.unconnected_top == 0 && state.unconnected_bot == 0) return;

    int mid_y = state.tracks.size() / 2;
    if (mid_y == 0) mid_y = 1; 

    // 取得原本通道切開處的「樓下鄰居」和「樓上鄰居」
    int neighbor_down = state.tracks[mid_y - 1];
    int neighbor_up = (mid_y < state.tracks.size()) ? state.tracks[mid_y] : 0;

    // ==========================================
    // 動作 0：腦內沙盤推演，計算需要多少「實體軌道 + 防火牆(0)」
    // ==========================================
    vector<int> new_block; // 用來記錄我們即將塞入中央的「千層派」結構
    int current_top_of_block = neighbor_down;

    // 1. 處理 Bottom Pin
    if (state.unconnected_bot != 0) {
        int pin = state.unconnected_bot;
        if (hasConflict(state, pin, current_top_of_block)) {
            new_block.push_back(0); // 發生衝突！塞入一條防火牆 (空軌道)
        }
        new_block.push_back(pin);
        current_top_of_block = pin;
    }

    // 2. 處理 Top Pin
    if (state.unconnected_top != 0) {
        int pin = state.unconnected_top;
        if (hasConflict(state, pin, current_top_of_block)) {
            new_block.push_back(0); // 發生衝突！塞入一條防火牆 (空軌道)
        }
        new_block.push_back(pin);
        current_top_of_block = pin;
    }

    // 3. 檢查最後加入的東西，會不會跟原本的「樓上鄰居」起衝突
    if (hasConflict(state, current_top_of_block, neighbor_up)) {
        new_block.push_back(0); // 發生衝突！塞入一條防火牆 (空軌道)
    }

    int num_new_tracks = new_block.size();

    // ==========================================
    // 動作 1：在中央正式插入所需數量的新軌道 (全部先放 0)
    // ==========================================
    state.tracks.insert(state.tracks.begin() + mid_y, num_new_tracks, 0);

    // ==========================================
    // 動作 2：更新歷史線段與佔用紀錄 (全面平移上半部通道，邏輯與之前完全相同)
    // ==========================================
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
                if (seg.y1 >= mid_y) {
                    seg.y1 += num_new_tracks;
                    seg.y2 += num_new_tracks;
                }
            } else if (seg.type == 'V') {
                int min_y = min(seg.y1, seg.y2);
                int max_y_seg = max(seg.y1, seg.y2);
                
                if (min_y >= mid_y) {
                    // 整條垂直線都在上半部，兩端點皆平移
                    seg.y1 += num_new_tracks;
                    seg.y2 += num_new_tracks;
                } 
                else if (min_y < mid_y && max_y_seg >= mid_y) {
                    // 垂直線跨越了中央分割線，僅將上半部的座標拉長
                    if (seg.y1 >= mid_y) seg.y1 += num_new_tracks;
                    if (seg.y2 >= mid_y) seg.y2 += num_new_tracks;
                }
                // 若 max_y_seg < mid_y (整條線在下半部)，則不需作任何處理
            }
        }
    }

    // ==========================================
    // 動作 3：照著沙盤推演的結果，分配軌道並畫垂直線！
    // ==========================================
    int max_y = state.tracks.size() - 1;
    int current_y = mid_y; 
    
    // 依序把 new_block 裡面的東西放進剛蓋好的軌道裡
    for (int i = 0; i < num_new_tracks; ++i) {
        int pin = new_block[i];
        if (pin != 0) { // 如果不是防火牆 (代表是真正的 Pin)
            state.tracks[current_y] = pin;
            state.nets[pin].active_tracks.insert(current_y);
            
            // 畫垂直線接入通道
            if (pin == state.unconnected_bot) {
                state.nets[pin].addVertical(x, 0, current_y);
                state.unconnected_bot = 0; // 狀態清除
            } else if (pin == state.unconnected_top) {
                state.nets[pin].addVertical(x, current_y, max_y);
                state.unconnected_top = 0; // 狀態清除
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
            
            // 終止條件：抵達或超過終點，且「軌道已完全合併 (只佔用1條)」
            if (x >= net.max_x && net.active_tracks.size() == 1) {
                state.tracks[y] = 0;
                net.active_tracks.erase(y);
            } 
            else {
                // 否則繼續向右延伸
                net.addHorizontal(x, y, x + 1);
                if (x >= net.max_x) {
                    needs_extension = true; // 超過終點卻還沒合併，需要額外空間
                }
            }
        }
    }

    // 動態擴展機制 (加入安全閥)
    if (needs_extension && x == state.num_cols - 1) {
        // 安全閥：最多允許額外擴展 500 個 Column，防止無窮迴圈
        if (state.num_cols < 1000) { 
            state.top_pins.push_back(0);
            state.bottom_pins.push_back(0);
            state.num_cols++;
        } else {
            std::cerr << "Warning: Reached expansion limit. Some nets remain unmerged." << std::endl;
        }
    }
}


