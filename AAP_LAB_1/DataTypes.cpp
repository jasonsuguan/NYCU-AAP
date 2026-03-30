// DataTypes.cpp
#include "DataTypes.h"

// ==========================================
// Net 結構體的成員函式實作
void Net::addHorizontal(int x_left, int y, int x_right) {
    segments.push_back({'H', x_left, y, x_right, y});
    max_x = max(max_x, x_right);

}

void Net::addVertical(int x, int y_bottom, int y_top) {
    segments.push_back({'V', x, y_bottom, x, y_top});
    max_x = max(max_x, x);
}
