#include "microtrack/hungarian.hpp"

#include <vector>
#include <limits>

namespace microtrack{

// Solves minimum cost assignment in O(N^3) time using Hungarian algorithm
std::vector<int> hungarian_solve(const std::vector<std::vector<float>>& cost_matrix){
    // Safeguards
    const int orig_rows=static_cast<int>(cost_matrix.size());
    if(orig_rows==0){
        return {};
    }

    const int orig_cols=static_cast<int>(cost_matrix[0].size());
    if(orig_cols==0){
        return std::vector<int>(orig_rows, -1);
    }

    const bool transpose=(orig_rows>orig_cols);
    const int n=transpose?orig_cols:orig_rows;
    const int m=transpose?orig_rows:orig_cols;

    auto get_cost=[&](int r, int c)->float{
        return transpose?cost_matrix[c-1][r-1]:cost_matrix[r-1][c-1];
    };

    // Hungarian algorithm
    std::vector<float> u(n+1, 0.0f); //Row potentials
    std::vector<float> v(m+1, 0.0f); //Column potentials
    std::vector<int> p(m+1, 0); //Matched
    std::vector<int> parent(m+1, 0); // Parent column

    for(int i=1; i<=n; i++){
        p[0]=i;
        int j0=0;

        std::vector<float> minv(m+1, std::numeric_limits<float>::infinity());
        std::vector<bool> used(m+1, false);

        do{
            used[j0]=true;
            const int i0=p[j0];
            float delta=std::numeric_limits<float>::infinity();
            int j1=0;

            for(int j=1; j<=m; j++){
                if(!used[j]){
                    const float curr=get_cost(i0, j)-u[i0]-v[j];
                    if(curr<minv[j]){
                        minv[j]=curr;
                        parent[j]=j0;
                    }
                    if(minv[j]<delta){
                        delta=minv[j];
                        j1=j;
                    }
                }
            }

            for(int j=0; j<=m; j++){
                if(used[j]){
                    u[p[j]]+=delta;
                    v[j]-=delta;
                }else{
                    minv[j]-=delta;
                }
            }

            j0=j1;
        } while(p[j0]!=0);

        do{
            const int j1=parent[j0];
            p[j0]=p[j1];
            j0=j1;
        }while(j0!=0);
    }

    // Convert the matches to result array
    std::vector<int> result(orig_rows, -1);
    for(int j=1; j<=m; j++){
        if(p[j]!=0){
            if(!transpose){
                result[p[j]-1]=j-1;
            }else{
                result[j-1]=p[j]-1;
            }
        }
    }
    return result;
}

}