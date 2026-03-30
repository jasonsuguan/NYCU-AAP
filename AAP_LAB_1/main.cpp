// main.cpp
#include <iostream>
#include <string>
#include "DataTypes.h"
#include "IO.h"
#include "Router.h"
using namespace std;

int main(int argc, char* argv[]) {
    if (argc != 3) {
        cerr << "Usage: ./Lab1 <input_file> <output_file>" << endl;
        return 1;
    }

    string input_file = argv[1];
    string output_file = argv[2];

    ChannelState state;
    
    // 將檔名傳入
    readInput(state, input_file);

    state.tracks.assign(2, 0); 
    
    // 注意：因為我們加入了動態延伸，num_cols 會變動，所以條件必須是 state.num_cols
    for (int x = 0; x < state.num_cols; ++x) {
        connectPins(state, x);
        collapseSplitNets(state, x);
        jogToTarget(state, x);
        addTrackIfNeeded(state, x);
        extendToNextColumn(state, x);
    }
    // 將檔名傳入
    printRoutingResult(state, output_file);

    return 0;
}