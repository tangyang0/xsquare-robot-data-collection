// Shortest sequence of admissible source timestamps at the command rate.
// An edge (i,j) fixes the incoming velocity at j. Its cheapest compatible
// successor therefore suffices. This process only returns indices, never poses.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

using Axis = std::array<double, 14>;
struct Sample { double t; Axis q; std::array<double,6> tcp; };
struct Edge { int32_t next, count, successor; };

static bool compatible(const Sample& x, const Sample& y, const Sample& z,
                       const Axis& limit) {
    for (int k=13; k>=0; --k)
        if (std::abs((z.q[k]-y.q[k])-(y.q[k]-x.q[k])) > limit[k]) return false;
    return true;
}

static bool reachable(const Sample& x, const Sample& y, const Axis& limit, double reach) {
    for (int k=0; k<14; ++k)
        if (std::abs(y.q[k]-x.q[k]) > limit[k]) return false;
    for (int side : {0,3}) {
        double square=0;
        for (int k=side; k<side+3; ++k) {
            double d=y.tcp[k]-x.tcp[k];
            square+=d*d;
        }
        if (square>reach*reach) return false;
    }
    return true;
}

int main() {
    static_assert(sizeof(Sample)==21*sizeof(double));
    int32_t n=0;
    Axis velocity{}, acceleration{};
    double period=0, reach=0;
    auto read=[](auto& item){std::cin.read(reinterpret_cast<char*>(&item),sizeof(item));};
    read(n); read(period); read(reach); read(velocity); read(acceleration);
    if (!std::cin || n<2 || n>2000000) return 2;
    std::vector<Sample> q(n);
    if (!std::cin.read(reinterpret_cast<char*>(q.data()),n*sizeof(Sample))) return 2;

    std::vector<std::vector<Edge>> edges(n);
    edges.back().push_back({n-1,0,-1}); // stop at the last point
    size_t total=0;
    for (int i=n-2; i>=0; --i) {
        for (int j=i+1; j<n && q[j].t-q[i].t<=period+1e-10; ++j) {
            if (j-i>4096) return 3;
            if (edges[j].empty() || !reachable(q[i],q[j],velocity,reach)) continue;
            if (!i && !compatible(q[i],q[i],q[j],acceleration)) continue;
            for (int h=0; h<int(edges[j].size()); ++h) {
                const auto& next=edges[j][h];
                if (!compatible(q[i],q[j],q[next.next],acceleration)) continue;
                edges[i].push_back({j,next.count+1,h});
                if (++total>16000000) return 3;
                break;
            }
        }
        // Ties favour advancing at the original speed as long as possible.
        std::sort(edges[i].begin(),edges[i].end(),[](const Edge& a, const Edge& b){
            return a.count==b.count ? a.next>b.next : a.count<b.count;
        });
    }
    if (edges.front().empty()) return 1;
    for (int32_t i=0,h=0;;) {
        std::cout.write(reinterpret_cast<const char*>(&i),sizeof(i));
        if (i==n-1) break;
        auto edge=edges[i][h];
        i=edge.next;
        h=edge.successor;
    }
}
