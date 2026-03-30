// IO.cpp
#include "IO.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <algorithm>

// 輸入讀取函式：從標準輸入讀取測資，並填充 ChannelState 物件
void readInput(ChannelState& state, const string& filename) {
    ifstream infile(filename);
    if (!infile.is_open()) {
        cerr << "Error: Cannot open input file " << filename << endl;
        exit(1);
    }

    string line;
    
    // 1. 讀取第一行：四個權重參數 (alpha, beta, gamma, delta)
    if (getline(infile, line)) {
        stringstream ss(line);
        ss >> state.alpha >> state.beta >> state.gamma >> state.delta;
    }

    // 2. 讀取第二行：Top Pins
    if (getline(infile, line)) {
        stringstream ss(line);
        int pin;
        while (ss >> pin) state.top_pins.push_back(pin);
    }

    // 3. 讀取第三行：Bottom Pins
    if (getline(infile, line)) {
        stringstream ss(line);
        int pin;
        while (ss >> pin) state.bottom_pins.push_back(pin);
    }

    // 4. 讀取第四行：約束條件的數量 (Number of constraints)
    int num_constraints = 0;
    if (getline(infile, line)) {
        stringstream ss(line);
        ss >> num_constraints;
    }

    // 5. 讀取後續的約束條件對 (Coupling Constraints)
    for (int i = 0; i < num_constraints; ++i) {
        if (getline(infile, line)) {
            stringstream ss(line);
            int net1, net2;
            if (ss >> net1 >> net2) {
                // 為了方便未來比對，我們強制把小的數字放前面：例如 (5, 1) 會被存成 (1, 5)
                state.constraints.insert({min(net1, net2), max(net1, net2)});
            }
        }
    }
    
    infile.close();

    // 【防呆機制：確保上下引腳陣列長度一模一樣】
    int max_len = std::max(state.top_pins.size(), state.bottom_pins.size());
    while (int(state.top_pins.size()) < max_len) state.top_pins.push_back(0);
    while (int(state.bottom_pins.size()) < max_len) state.bottom_pins.push_back(0);
    
    state.num_cols = max_len;

    // 紀錄每個 Net 的 max_x (終點)
    for (int x = 0; x < state.num_cols; ++x) {
        int top = state.top_pins[x];
        int bot = state.bottom_pins[x];
        if (top != 0) { state.nets[top].id = top; state.nets[top].max_x = max(state.nets[top].max_x, x);
         }
        if (bot != 0) { state.nets[bot].id = bot; state.nets[bot].max_x = max(state.nets[bot].max_x, x);
         }
    }
}

void printRoutingResult(const ChannelState& state, const string& filename) {
    ofstream outfile(filename);
    if (!outfile.is_open()) {
        cerr << "Error: Cannot open output file " << filename << endl;
        exit(1);
    }

    vector<int> sorted_net_ids;
    for (const auto& pair : state.nets) {
        if (pair.first != 0) sorted_net_ids.push_back(pair.first);
    }
    sort(sorted_net_ids.begin(), sorted_net_ids.end());

    for (int net_id : sorted_net_ids) {
        const Net& net = state.nets.at(net_id);
        if (net.segments.empty()) continue;

        outfile << ".begin " << net.id << "\n";
        for (const auto& seg : net.segments) {
            if (seg.type == 'H') {
                outfile << ".H " << seg.x1 << " " << seg.y1 << " " << seg.x2 << "\n";
            } else if (seg.type == 'V') {
                outfile << ".V " << seg.x1 << " " << seg.y1 << " " << seg.y2 << "\n";
            }
        }
        outfile << ".end\n";
    }
    outfile.close();
}