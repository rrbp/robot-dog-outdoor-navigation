
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#include "nav2_navfn_planner/navfn.hpp"

int main(int argc, char **argv)
{
  const int width = std::stoi(argv[1]);
  const int height = std::stoi(argv[2]);
  std::ifstream stream(argv[3], std::ios::binary);
  std::vector<unsigned char> observed(width * height);
  stream.read(reinterpret_cast<char *>(observed.data()), observed.size());
  if (!stream) {
    return 2;
  }
  std::string name, mode;
  int sx, sy, gx, gy;
  double rsx, rsy;
  std::cout << std::setprecision(9);
  while (std::cin >> name >> mode >> rsx >> rsy >> gx >> gy) {
    sx=std::round(rsx); sy=std::round(rsy);
    auto costs = observed;
    if (mode.find("open") != std::string::npos || mode.find("exact") != std::string::npos) {
      std::fill(costs.begin(), costs.end(), 0);
    }
    costs[sy * width + sx] = 0;
    int robot[] = {sx, sy};
    int target[] = {gx, gy};
    nav2_navfn_planner::NavFn fn(width, height);
    fn.setCostmap(costs.data(), true, true);
    
    bool reverse = mode.find("goal_seed") != std::string::npos;
    fn.setStart(reverse ? robot : target);
    fn.setGoal(reverse ? target : robot);
    const bool ok = mode.find("astar") != std::string::npos
      ? fn.calcNavFnAstar([]() {return false;})
      : fn.calcNavFnDijkstra([]() {return false;}, mode.find("full") == std::string::npos);

    if (mode.find("exact") != std::string::npos) {
      for (int y = 1; y < height - 1; ++y) {
        for (int x = 1; x < width - 1; ++x) {
          fn.potarr[y * width + x] = COST_NEUTRAL * std::hypot(x - (mode.find("continuous") != std::string::npos ? rsx : sx), y - (mode.find("continuous") != std::string::npos ? rsy : sy));
        }
      }
    }
    
    if (mode.find("inspect") != std::string::npos) {
      for (int k : {1,2,5,10,20}) {
        int n=(sy-k)*width+sx;
        std::cerr << k << " " << fn.potarr[n] << " " << fn.potarr[n+1] << " " << fn.potarr[n+2] << "\n";
      }
    }
    const int count = fn.calcPath(4 * std::max(width, height));
    std::cout << name << " " << ok << " " << count << " " << fn.getLastPathCost() << "\n";
    for (int k = 0; k < count; ++k) {
      int j = reverse ? k : count - 1 - k;
      
      if (k == 0 && mode.find("continuous") != std::string::npos)
        std::cout << rsx << " " << rsy << "\n";
      else
        std::cout << fn.getPathX()[j] << " " << fn.getPathY()[j] << "\n";
    }
    std::cout.flush();
  }
}
