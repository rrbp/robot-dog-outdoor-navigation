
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
  std::cout << std::setprecision(9);
  while (std::cin >> name >> mode >> sx >> sy >> gx >> gy) {
    auto costs = observed;
    if (mode != "recorded") {
      std::fill(costs.begin(), costs.end(), 0);
    }
    costs[sy * width + sx] = 0;
    int robot[] = {sx, sy};
    int target[] = {gx, gy};
    nav2_navfn_planner::NavFn fn(width, height);
    fn.setCostmap(costs.data(), true, true);
    fn.setStart(target);
    fn.setGoal(robot);
    const bool ok = fn.calcNavFnDijkstra([]() {return false;}, true);
    if (mode == "exact_potential") {
      for (int y = 1; y < height - 1; ++y) {
        for (int x = 1; x < width - 1; ++x) {
          fn.potarr[y * width + x] = COST_NEUTRAL * std::hypot(x - sx, y - sy);
        }
      }
    }
    const int count = fn.calcPath(4 * std::max(width, height));
    std::cout << name << " " << ok << " " << count << " " << fn.getLastPathCost() << "\n";
    for (int j = count - 1; j >= 0; --j) {
      std::cout << fn.getPathX()[j] << " " << fn.getPathY()[j] << "\n";
    }
  }
}
