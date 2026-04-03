// main.cpp
#include <iostream>
#include <string>
#include "DataTypes.h"
#include "IO.h"
#include "Router.h"
using namespace std;

long long calculateScore(const ChannelState& state) {
    long long tracks = state.tracks.size();
    long long wirelength = 0;
    long long vias = 0;
    for (const auto& pair : state.nets) {
        if (!pair.second.active_tracks.empty()) {
            return 1000000000000000LL;
        }
    }
    for (const auto& pair : state.nets) {
        for (const auto& seg : pair.second.segments) {
            if (seg.type == 'H') {
                wirelength += abs(seg.x2 - seg.x1);
            } else {
                wirelength += abs(seg.y2 - seg.y1);
                vias++;
            }
        }
    }
    return (tracks * 1000000LL) + (wirelength * 100LL) + vias;
}

int main(int argc, char* argv[]) {
    if (argc != 3) {
        cerr << "Usage: ./Lab1 <input_file> <output_file>" << endl;
        return 1;
    }

    string input_file = argv[1];
    string output_file = argv[2];

    ChannelState base_state;
    readInput(base_state, input_file);

    long long best_score = -1;
    ChannelState best_state;
    int best_init = 0, best_s = 0, best_t = 0;

    cout << "Starting parameter search..." << endl;

    for (int init = 19; init <= 55; ++init) {
        for (int s = 1; s <= 30; ++s) {
            for (int t = 1; t <= 30; ++t) {
                RouterParams params = {s, t};
                ChannelState current_state = base_state;
                current_state.tracks.assign(init, 0);

                // 注意：不需要 preJog，CROSS recovery 已整合在 connectPins 裡
                for (int x = 0; x < current_state.num_cols; ++x) {
                    connectPins(current_state, x, params);
                    collapseSplitNets(current_state, x);
                    jogToTarget(current_state, x, params);
                    addTrackIfNeeded(current_state, x);
                    extendToNextColumn(current_state, x);
                }

                long long current_score = calculateScore(current_state);

                if (best_score == -1 || current_score < best_score) {
                    best_score = current_score;
                    best_state = current_state;
                    best_init = init;
                    best_s = s;
                    best_t = t;
                }
            }
        }
    }

    cout << "\n=========================================" << endl;
    cout << "Optimization Completed!" << endl;
    cout << "Best Init Tracks: " << best_init << endl;
    cout << "Best SNC: " << best_s << endl;
    cout << "Best Threshold: " << best_t << endl;
    cout << "Minimum Tracks: " << best_state.tracks.size() << endl;
    cout << "Final Score: " << best_score << endl;
    cout << "=========================================" << endl;

    printRoutingResult(best_state, output_file);
    exportTrackReport(best_state, "best_track_history.csv");

    return 0;
}