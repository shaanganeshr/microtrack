#pragma once

#include <vector>

namespace microtrack{
    
    // Note: Result[row]==-1 means its unmatched 
    std::vector<int> hungarian_solve(const std::vector<std::vector<float>>& cost_matrix);
}