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

};