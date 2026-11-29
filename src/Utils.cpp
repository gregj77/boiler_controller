#include "Utils.h"
#include <algorithm>

namespace utils {

    int calculateProgress(float current, float target, float start) {
        if (target <= start) {
            return 100; 
        }
        float progress = ((current - start) / (target - start)) * 100.0f;
        return std::min(std::max(static_cast<int>(progress), 0), 100); 
    }

}