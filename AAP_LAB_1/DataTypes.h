// DataTypes.h
#pragma once // 防止重複引入 (Include Guard)
#include <vector>
#include <set>
#include <map>
#include <unordered_map>
#include <string>
#include <algorithm>

using namespace std; // 在專案級別的小程式中可以使用，大型專案建議避免

struct Segment {
    char type;
    int x1, y1, x2, y2;
};

struct Net {
    int id;
    vector<Segment> segments;
    set<int> active_tracks;
    int max_x = -1;

    void addHorizontal(int x_left, int y, int x_right); // 這裡只寫宣告
    void addVertical(int x, int y_bottom, int y_top);   // 這裡只寫宣告
};

struct TrackRecord {
    int column;       // 發生擴張的 Column 索引
    int pin_id;       // 觸發擴張的 Pin ID (0 代表防火牆)
    string pin_type;  // "Top", "Bottom" 或 "Firewall"
    int y_index;      // 該軌道被插入後的最終 Y 座標
    int total_tracks; // 插入後的總軌道數
};


struct ChannelState {
    double alpha, beta, gamma, delta;
    vector<int> top_pins;
    vector<int> bottom_pins;
    int num_cols; 
    set<pair<int, int>> constraints;
    vector<int> tracks; 
    unordered_map<int, Net> nets;
    int unconnected_top = 0;
    int unconnected_bot = 0;
    map<pair<int, int>, int> current_coupling_len;

    //debug用
    // 【新增】：用來記錄每條軌道生成的歷史次序與原因
    vector<string> track_origins;
    vector<TrackRecord> track_history; // 用來存放所有軌道生成記錄
};

// DataTypes.h
struct RouterParams {
    int snc;                  // Step 3: 向前預測的視距
    int long_net_threshold;   // Step 1: 判定是否為長途 Net 的標準
};
