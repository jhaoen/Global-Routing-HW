#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

struct Pin {
  string name;
  int x;
  int y;
};

struct Net {
  int id;
  string name;
  vector<Pin> pins;
  vector<pair<int, int>> route_segment;

  vector<array<pair<int, int>, 2>> transformToSegment() const {
    vector<array<pair<int, int>, 2>> segments;

    if (route_segment.size() <= 1) {
      return segments;
    }

    vector<pair<int, int>> turning_points;
    turning_points.push_back(route_segment[0]);

    for (size_t i = 1; i < route_segment.size(); i++) {
      if (i == route_segment.size() - 1) {
        turning_points.push_back(route_segment[i]);
      } else {
        // 檢查是否為轉折點
        int prev_x = route_segment[i].first - route_segment[i - 1].first;
        int prev_y = route_segment[i].second - route_segment[i - 1].second;
        int next_x = route_segment[i + 1].first - route_segment[i].first;
        int next_y = route_segment[i + 1].second - route_segment[i].second;

        bool prev_horizontal = (prev_y == 0 && prev_x != 0);
        bool prev_vertical = (prev_x == 0 && prev_y != 0);
        bool next_horizontal = (next_y == 0 && next_x != 0);
        bool next_vertical = (next_x == 0 && next_y != 0);

        if ((prev_horizontal && next_vertical) ||
            (prev_vertical && next_horizontal)) {
          turning_points.push_back(route_segment[i]);
        }
      }
    }

    // 將轉折點轉換成線段
    for (size_t i = 0; i + 1 < turning_points.size(); i++) {
      array<pair<int, int>, 2> segment;
      segment[0] = turning_points[i];     // 起點
      segment[1] = turning_points[i + 1]; // 終點
      segments.push_back(segment);
    }

    return segments;
  }
};

class Channel {

  int capacity;
  int usage;
  unordered_set<int> net_ids;
  int historical_cost;

  int i;
  double congestion_value;
  double cost_cache;
  static constexpr int beta = 5;
  static constexpr double gemma = 0.1;
  static constexpr double k1 = 5;
  static constexpr double k2 = 3;
  static constexpr double k3 = 3;

public:
  Channel(int capacity)
      : capacity(capacity), usage(0), historical_cost(0), i(-1) {}
  bool isOverflow() const { return usage > capacity; }

  double getCongestionValue() { return congestion_value; }

  void addNet(int net_id) {
    net_ids.insert(net_id);
    ++usage;
    congestion_value =
        static_cast<double>(usage) / static_cast<double>(capacity);
  }

  void removeNet(int net_id) {

    auto it = net_ids.find(net_id);
    if (it != net_ids.end()) {
      --usage;
      net_ids.erase(it);
      congestion_value =
          static_cast<double>(usage) / static_cast<double>(capacity);
    }
  }

  void updateHistoricalCost(int increment = 1) { historical_cost += increment; }

  int getHistoricalCost() const { return historical_cost; }

  double computeCost(int iter) {
    if (iter == 1)
      return 0.0;
    if (iter == i)
      return cost_cache;
    else
      cost_cache = computeAdaptiveBaseCost(iter) + computeCongestionCost(iter);

    return cost_cache;
  }

  double computeAdj(int iter) { return k3 * computeAdaptiveBaseCost(iter); }

  double computeCongestionCost(int i) {
    double Pe =
        (static_cast<double>(usage) + 1.0) / static_cast<double>(capacity);
    double adj = computeAdj(i);
    double amplify_congestion_value =
        (i * (k2 + adj)) / i * (k2 + adj) - (historical_cost - 1);

    return pow(Pe * amplify_congestion_value, k1);
  }

  double computeAdaptiveBaseCost(int iter) {
    return 1 - exp(-beta * exp(-(gemma * iter)));
  }
  vector<int> getNets() {
    vector<int> copy_net_ids;
    copy_net_ids.assign(net_ids.begin(), net_ids.end());
    return copy_net_ids;
  }

  int getUsage() const { return usage; }
  int getCapacity() const { return capacity; }

  void ridUpNets() {
    this->net_ids.clear();
    this->usage = 0;
  }
};

struct PairHash {
  size_t operator()(const pair<int, int> &p) const {
    return hash<int>()(p.first) ^ (hash<int>()(p.second) << 1);
  }
};

struct Rectangle {
  int min_r, max_r, min_c, max_c;
};

struct EdgeInfo {
  EdgeInfo(int r, int c, bool is_horizontal, double lower_bound)
      : r(r), c(c), is_horizontal(is_horizontal), lower_bound(lower_bound) {}
  int r, c;
  bool is_horizontal;
  double lower_bound;

  bool operator==(const EdgeInfo &other) const {
    return r == other.r && c == other.c && is_horizontal == other.is_horizontal;
  }
};

struct EdgeInfoHash {
  size_t operator()(const EdgeInfo &e) const {
    return hash<int>()(e.r) ^ (hash<int>()(e.c) << 1) ^
           (hash<bool>()(e.is_horizontal) << 2);
  }
};

struct CongestionRegion {
  unordered_set<EdgeInfo, EdgeInfoHash> edges;
};

class GlobalRouter {
public:
  GlobalRouter() {}
  void parseInput(const string &in_file);
  void writeFile(const string &out_file);
  void route();

private:
  inline bool inGrid(int x, int y) const {
    // x,y coordinate is reverse of x major coordinate
    return y >= 0 && y < NUM_ROW && x >= 0 && x < NUM_COL;
  }

  const int MAX_ITER = 10;
  int NUM_ROW, NUM_COL;
  int VERTICAL_CAP, HORIZONTAL_CAP;
  vector<vector<Channel>> horizontal_edges;
  vector<vector<Channel>> vertical_edges;
  vector<vector<int>> prefix_sum;
  vector<Net> nets;
  vector<Pin> pins;
  vector<vector<double>> dp;
  vector<vector<pair<int, int>>> predecessor_mono;
  vector<vector<pair<int, int>>> predecessor_A_start;
  vector<vector<bool>> marked;
  vector<vector<double>> g_cost;

  void buildGridGraph();
  void buildPinCountGrid();
  void sortNetByPins(vector<int> &net_order);
  void sortNetByBBoxSize(vector<int> &net_order);
  void AStarSearch(Net &net, int iter);
  void ripUpNet(Net &net);
  void ripUpReroute(const vector<int> &overflow_nets, int iter);
  int computeWireLength();
  double getMaxCongestionValue();
  double computeAvgCong(const vector<EdgeInfo> &edges);

  void solveCongestion(int iter);
  vector<vector<EdgeInfo>> getCongestionEdgesByInterval(int num_intervals);
  void processCongestionEdge(const vector<EdgeInfo> &seeds, int iter);

  CongestionRegion expandRegion(const EdgeInfo &edge, double lower_bound);
  bool monotonicRouting(Net &net, int iter);
  int checkOverflow();
};

double GlobalRouter::computeAvgCong(const vector<EdgeInfo> &edges) {
  double total_cong = 0.0;
  for (const auto &e : edges) {
    total_cong += e.is_horizontal
                      ? horizontal_edges[e.r][e.c].getCongestionValue()
                      : vertical_edges[e.r][e.c].getCongestionValue();
  }

  return total_cong / (double)edges.size();
}
CongestionRegion GlobalRouter::expandRegion(const EdgeInfo &edge,
                                            double lower_bound) {

  CongestionRegion region;

  int min_r = edge.r;
  int max_r = edge.r;
  int min_c = edge.c;
  int max_c = edge.c;

  double total_demand = 0.0;
  double total_capacity = 0.0;

  auto addEdgeContribution = [&](int r, int c, bool is_horizontal) {
    if (is_horizontal && r < (int)horizontal_edges.size() &&
        c < (int)horizontal_edges[r].size()) {
      total_demand += horizontal_edges[r][c].getUsage();
      total_capacity += horizontal_edges[r][c].getCapacity();
      region.edges.insert({r, c, true, edge.lower_bound});
    }
    if (!is_horizontal && r < (int)vertical_edges.size() &&
        c < (int)vertical_edges[r].size()) {
      total_demand += vertical_edges[r][c].getUsage();
      total_capacity += vertical_edges[r][c].getCapacity();
      region.edges.insert({r, c, false, edge.lower_bound});
    }
  };

  addEdgeContribution(edge.r, edge.c, edge.is_horizontal);

  double avg_cong = (total_capacity > 0) ? total_demand / total_capacity : 0.0;

  bool can_expand = true;

  while (can_expand && avg_cong >= lower_bound) {

    int new_min_r = max(0, min_r - 1);
    int new_max_r = min(NUM_ROW - 1, max_r + 1);
    int new_min_c = max(0, min_c - 1);
    int new_max_c = min(NUM_COL - 1, max_c + 1);

    if (new_min_r == min_r && new_max_r == max_r && new_min_c == min_c &&
        new_max_c == max_c) {
      can_expand = false;
      break;
    }

    double new_demand = 0.0;
    double new_capacity = 0.0;
    vector<EdgeInfo> new_edges;
    new_edges.reserve((new_max_c - new_min_c + 1) * 2 +
                      (new_max_r - new_min_r + 1) * 2);

    // add top edges
    if (new_min_r < min_r) {
      for (int c = new_min_c; c <= new_max_c; c++) {
        if (new_min_r < (int)horizontal_edges.size() &&
            c < (int)horizontal_edges[new_min_r].size()) {
          new_demand += horizontal_edges[new_min_r][c].getUsage();
          new_capacity += horizontal_edges[new_min_r][c].getCapacity();
          new_edges.push_back({new_min_r, c, true, edge.lower_bound});
        }
        if (new_min_r < (int)vertical_edges.size() &&
            c < (int)vertical_edges[new_min_r].size()) {
          new_demand += vertical_edges[new_min_r][c].getUsage();
          new_capacity += vertical_edges[new_min_r][c].getCapacity();
          new_edges.push_back({new_min_r, c, false, edge.lower_bound});
        }
      }
    }

    // add bottom edges
    if (new_max_r > max_r) {
      for (int c = new_min_c; c <= new_max_c; c++) {
        if (new_max_r < (int)horizontal_edges.size() &&
            c < (int)horizontal_edges[new_max_r].size()) {
          new_demand += horizontal_edges[new_max_r][c].getUsage();
          new_capacity += horizontal_edges[new_max_r][c].getCapacity();
          new_edges.push_back({new_max_r, c, true, edge.lower_bound});
        }
        if (new_max_r < (int)vertical_edges.size() &&
            c < (int)vertical_edges[new_max_r].size()) {
          new_demand += vertical_edges[new_max_r][c].getUsage();
          new_capacity += vertical_edges[new_max_r][c].getCapacity();
          new_edges.push_back({new_max_r, c, false, edge.lower_bound});
        }
      }
    }

    // add left edges
    if (new_min_c < min_c) {
      for (int r = min_r; r <= max_r; r++) {
        if (r < (int)horizontal_edges.size() &&
            new_min_c < (int)horizontal_edges[r].size()) {
          new_demand += horizontal_edges[r][new_min_c].getUsage();
          new_capacity += horizontal_edges[r][new_min_c].getCapacity();
          new_edges.push_back({r, new_min_c, true, edge.lower_bound});
        }
        if (r < (int)vertical_edges.size() &&
            new_min_c < (int)vertical_edges[r].size()) {
          new_demand += vertical_edges[r][new_min_c].getUsage();
          new_capacity += vertical_edges[r][new_min_c].getCapacity();
          new_edges.push_back({r, new_min_c, false, edge.lower_bound});
        }
      }
    }

    // add right edges
    if (new_max_c > max_c) {
      for (int r = min_r; r <= max_r; r++) {
        if (r < (int)horizontal_edges.size() &&
            new_max_c < (int)horizontal_edges[r].size()) {
          new_demand += horizontal_edges[r][new_max_c].getUsage();
          new_capacity += horizontal_edges[r][new_max_c].getCapacity();
          new_edges.push_back({r, new_max_c, true, edge.lower_bound});
        }
        if (r < (int)vertical_edges.size() &&
            new_max_c < (int)vertical_edges[r].size()) {
          new_demand += vertical_edges[r][new_max_c].getUsage();
          new_capacity += vertical_edges[r][new_max_c].getCapacity();
          new_edges.push_back({r, new_max_c, false, edge.lower_bound});
        }
      }
    }

    double new_avg_cong =
        (total_demand + new_demand) / (total_capacity + new_capacity);

    min_r = new_min_r;
    max_r = new_max_r;
    min_c = new_min_c;
    max_c = new_max_c;
    total_demand += new_demand;
    total_capacity += new_capacity;
    avg_cong = new_avg_cong;

    region.edges.insert(new_edges.begin(), new_edges.end());
  }

  return region;
}

vector<vector<EdgeInfo>>
GlobalRouter::getCongestionEdgesByInterval(int num_intervals) {

  double maxCongestionValue = getMaxCongestionValue();
  double interval_size = (maxCongestionValue - 1) / num_intervals;

  vector<vector<EdgeInfo>> edges_in_interval(num_intervals);

  for (size_t r = 0; r < horizontal_edges.size(); ++r) {
    for (size_t c = 0; c < horizontal_edges[r].size(); ++c) {
      if (horizontal_edges[r][c].isOverflow()) {
        double cong = horizontal_edges[r][c].getCongestionValue();

        if (cong > 1.0) {
          int level =
              static_cast<int>(std::ceil((cong - 1.0) / interval_size)) - 1;
          double lower_bound = 1.0 + level * interval_size;
          EdgeInfo EI(r, c, true, lower_bound);
          edges_in_interval[level].emplace_back(EI);
        }
      }
    }
  }

  for (size_t r = 0; r < vertical_edges.size(); ++r) {
    for (size_t c = 0; c < vertical_edges[r].size(); ++c) {
      if (vertical_edges[r][c].isOverflow()) {
        double cong = vertical_edges[r][c].getCongestionValue();

        if (cong > 1.0) {
          int level =
              static_cast<int>(std::ceil((cong - 1.0) / interval_size)) - 1;
          double lower_bound = 1.0 + level * interval_size;
          EdgeInfo EI(r, c, false, lower_bound);
          edges_in_interval[level].emplace_back(EI);
        }
      }
    }
  }

  return edges_in_interval;
}

void GlobalRouter::processCongestionEdge(const vector<EdgeInfo> &seeds,
                                         int iter) {

  for (const auto &seed : seeds) {

    CongestionRegion R = expandRegion(seed, seed.lower_bound);

    // find each net in region
    unordered_set<int> nets_set;
    for (const EdgeInfo &edge : R.edges) {
      int x = edge.c;
      int y = edge.r;
      Channel &C =
          edge.is_horizontal ? horizontal_edges[y][x] : vertical_edges[y][x];
      vector<int> nets_in_edge = C.getNets();
      nets_set.insert(nets_in_edge.begin(), nets_in_edge.end());
    }

    // sort net in non-increasing order of bbox size
    vector<int> nets_in_region(nets_set.begin(), nets_set.end());
    sortNetByBBoxSize(nets_in_region);
    ripUpReroute(nets_in_region, iter);
  }
}

double GlobalRouter::getMaxCongestionValue() {

  double maxCongestionValue = 0;

  for (int r = 0; r < (int)horizontal_edges.size(); ++r) {
    for (int c = 0; c < (int)horizontal_edges[r].size(); ++c) {
      if (horizontal_edges[r][c].isOverflow())
        maxCongestionValue = max(horizontal_edges[r][c].getCongestionValue(),
                                 maxCongestionValue);
    }
  }

  for (int r = 0; r < (int)vertical_edges.size(); ++r) {
    for (int c = 0; c < (int)vertical_edges[r].size(); ++c) {
      if (vertical_edges[r][c].isOverflow())
        maxCongestionValue =
            max(vertical_edges[r][c].getCongestionValue(), maxCongestionValue);
    }
  }

  return maxCongestionValue;
}
int GlobalRouter::computeWireLength() {

  int wl = 0;
  for (const auto &net : nets) {
    wl += net.route_segment.size() - 1;
  }
  return wl;
}
void GlobalRouter::buildPinCountGrid() {

  vector<vector<int>> pin_count_grid(NUM_ROW, vector<int>(NUM_COL, 0));

  for (const auto &net : nets) {
    for (const auto &pin : net.pins) {
      pin_count_grid[pin.y][pin.x] += 1;
    }
  }

  prefix_sum.resize(NUM_ROW + 1, vector<int>(NUM_COL + 1, 0));

  // prefix_sum[r+1][c+1] = pins count in bbox of (0, 0) ~ (r, c)
  for (int r = 0; r < NUM_ROW; ++r) {
    for (int c = 0; c < NUM_COL; ++c) {
      prefix_sum[r + 1][c + 1] = pin_count_grid[r][c] + prefix_sum[r][c + 1] +
                                 prefix_sum[r + 1][c] - prefix_sum[r][c];
    }
  }
}
void GlobalRouter::buildGridGraph() {
  horizontal_edges.resize(NUM_ROW);
  vertical_edges.resize(NUM_ROW - 1);

  // horizontal edge [i][j] : channel connect (i, j) & (i, j+1)
  for (int i = 0; i < NUM_ROW; i++) {
    horizontal_edges[i].resize(NUM_COL - 1, Channel(HORIZONTAL_CAP));
  }

  // vertical edge [i][j] : channel connect (i, j) & (i+1, j)
  for (int x = 0; x < NUM_ROW - 1; x++) {
    vertical_edges[x].resize(NUM_COL, Channel(VERTICAL_CAP));
  }
}
void GlobalRouter::parseInput(const string &in_file) {

  FILE *f = fopen(in_file.c_str(), "rb");
  if (!f) {
    cerr << "Error opening file: " << in_file << endl;
    return;
  }

  fseek(f, 0, SEEK_END);
  long fileSize = ftell(f);
  fseek(f, 0, SEEK_SET);

  vector<char> buffer(fileSize + 1);
  fread(buffer.data(), 1, fileSize, f);
  fclose(f);
  buffer[fileSize] = '\0';

  char *ptr = buffer.data();

  auto skipSpace = [&]() {
    while (*ptr <= ' ' && *ptr != '\0')
      ptr++;
  };

  auto skipToken = [&]() {
    skipSpace();
    while (*ptr > ' ')
      ptr++;
  };

  auto readInt = [&]() {
    skipSpace();
    int val = 0;
    while (*ptr >= '0' && *ptr <= '9') {
      val = val * 10 + (*ptr - '0');
      ptr++;
    }
    return val;
  };

  auto readString = [&]() {
    skipSpace();
    char *start = ptr;
    while (*ptr > ' ')
      ptr++;
    return string(start, ptr - start);
  };

  skipToken();
  NUM_COL = readInt();
  NUM_ROW = readInt();

  skipToken();
  HORIZONTAL_CAP = readInt();
  VERTICAL_CAP = readInt();

  skipToken();
  int num_nets = readInt();

  nets.clear();
  nets.reserve(num_nets);

  for (int i = 0; i < num_nets; ++i) {
    Net net;
    net.id = i;

    skipToken();
    net.name = readString();
    int num_pins = readInt();

    net.pins.reserve(num_pins);
    for (int j = 0; j < num_pins; ++j) {
      Pin pin;
      skipToken();
      pin.name = readString();
      pin.x = readInt();
      pin.y = readInt();

      net.pins.push_back(pin);
      pins.push_back(pin);
    }
    nets.push_back(net);
  }
}
void GlobalRouter::writeFile(const string &out_file) {

  int total_wl = computeWireLength();
  ofstream ofs;
  ofs.open(out_file);
  if (!ofs.is_open()) {
    cerr << "happen error when opening " + out_file << endl;
    exit(1);
  }

  ofs << "Wirelength " << total_wl << "\n";

  for (auto &net : nets) {

    ofs << "Net " << net.name << "\n";

    vector<array<pair<int, int>, 2>> segments = net.transformToSegment();

    // 輸出每個線段
    for (const auto &segment : segments) {
      ofs << "Segment ";
      ofs << segment[0].first << " " << segment[0].second << " "
          << segment[1].first << " " << segment[1].second << "\n";
    }
  }

  ofs.close();
}
void GlobalRouter::sortNetByPins(vector<int> &net_order) {

  auto queryPins = [&](int x1, int y1, int x2, int y2) -> int {
    if (x1 > x2 || y1 > y2)
      return 0;

    int r1 = x1, c1 = y1;
    int r2 = x2, c2 = y2;

    return prefix_sum[r2 + 1][c2 + 1] - prefix_sum[r1][c2 + 1] -
           prefix_sum[r2 + 1][c1] + prefix_sum[r1][c1];
  };

  auto bboxPinCount = [&](int net_id) -> int {
    const auto &net = nets[net_id];
    if (net.pins.empty())
      return 0;

    int min_x = min(net.pins[0].x, net.pins[1].x);
    int max_x = max(net.pins[0].x, net.pins[1].x);
    int min_y = min(net.pins[0].y, net.pins[1].y);
    int max_y = max(net.pins[0].y, net.pins[1].y);

    return queryPins(min_y, min_x, max_y, max_x);
  };

  sort(net_order.begin(), net_order.end(), [&](int lhs, int rhs) {
    int lhs_cnt = bboxPinCount(lhs);
    int rhs_cnt = bboxPinCount(rhs);
    if (lhs_cnt != rhs_cnt) {
      return lhs_cnt < rhs_cnt;
    }
    return lhs < rhs;
  });
}
void GlobalRouter::sortNetByBBoxSize(vector<int> &net_order) {
  auto getBBoxHPWL = [&](int net_id) -> int {
    const auto &net = nets[net_id];
    if (net.pins.empty())
      return 0;

    int min_x = net.pins[0].x;
    int max_x = net.pins[0].x;
    int min_y = net.pins[0].y;
    int max_y = net.pins[0].y;

    for (size_t i = 1; i < net.pins.size(); ++i) {
      min_x = min(min_x, net.pins[i].x);
      max_x = max(max_x, net.pins[i].x);
      min_y = min(min_y, net.pins[i].y);
      max_y = max(max_y, net.pins[i].y);
    }

    return (max_x - min_x) + (max_y - min_y);
  };

  sort(net_order.begin(), net_order.end(), [&](int lhs, int rhs) {
    int lhs_hpwl = getBBoxHPWL(lhs);
    int rhs_hpwl = getBBoxHPWL(rhs);
    if (lhs_hpwl != rhs_hpwl) {
      return lhs_hpwl > rhs_hpwl;
    }
    return lhs < rhs;
  });
}
bool GlobalRouter::monotonicRouting(Net &net, int iter) {

  net.route_segment.clear();

  int start_x, start_y, target_x, target_y;

  if (net.pins[0].x < net.pins[1].x) {
    start_x = net.pins[0].x;
    start_y = net.pins[0].y;
    target_x = net.pins[1].x;
    target_y = net.pins[1].y;
  } else if (net.pins[0].x > net.pins[1].x) {
    start_x = net.pins[1].x;
    start_y = net.pins[1].y;
    target_x = net.pins[0].x;
    target_y = net.pins[0].y;
  } else {
    // if x-coordinate is same, choose lower y as start point
    if (net.pins[0].y < net.pins[1].y) {
      start_x = net.pins[0].x;
      start_y = net.pins[0].y;
      target_x = net.pins[1].x;
      target_y = net.pins[1].y;
    } else {
      start_x = net.pins[1].x;
      start_y = net.pins[1].y;
      target_x = net.pins[0].x;
      target_y = net.pins[0].y;
    }
  }

  // move direction
  int dy = (target_y > start_y) ? 1 : ((target_y < start_y) ? -1 : 0);

  int min_x = start_x;
  int max_x = target_x;
  int min_y = min(start_y, target_y);
  int max_y = max(start_y, target_y);

  int width = max_x - min_x + 1;
  int height = max_y - min_y + 1;
  dp.assign(height, vector<double>(width, numeric_limits<double>::infinity()));
  predecessor_mono.assign(height, vector<pair<int, int>>(width, {-1, -1}));

  int start_idx_x = 0;
  int start_idx_y = start_y - min_y;
  int target_idx_x = target_x - min_x;
  int target_idx_y = target_y - min_y;

  dp[start_idx_y][start_idx_x] = 0.0;

  for (int idx_x = 0; idx_x < width; idx_x++) {

    int real_x = idx_x + min_x;

    int y_start = (dy >= 0) ? 0 : height - 1;
    int y_end = (dy >= 0) ? height : -1;
    int y_step = (dy >= 0) ? 1 : -1;
    for (int idx_y = y_start; idx_y != y_end; idx_y += y_step) {

      int real_y = idx_y + min_y;
      // horizontal move
      if (idx_x + 1 < width) {
        int next_idx_x = idx_x + 1;
        int next_idx_y = idx_y;

        if (horizontal_edges[real_y][real_x].getUsage() + 1 <=
            horizontal_edges[real_y][real_x].getCapacity()) {
          double edge_cost = horizontal_edges[real_y][real_x].computeCost(iter);
          double cost = dp[idx_y][idx_x] + edge_cost;
          if (cost < dp[next_idx_y][next_idx_x]) {
            dp[next_idx_y][next_idx_x] = cost;
            predecessor_mono[next_idx_y][next_idx_x] = {idx_y, idx_x};
          }
        }
      }

      if (dy != 0) {
        int next_idx_y = idx_y + (dy > 0 ? 1 : -1);
        int next_idx_x = idx_x;
        if (next_idx_y >= 0 && next_idx_y < height) {
          int edge_r = (dy > 0) ? real_y : real_y - 1;
          if (vertical_edges[edge_r][real_x].getUsage() + 1 <=
              vertical_edges[edge_r][real_x].getCapacity()) {
            double edge_cost = vertical_edges[edge_r][real_x].computeCost(iter);
            double cost = dp[idx_y][idx_x] + edge_cost;
            if (cost < dp[next_idx_y][next_idx_x]) {
              dp[next_idx_y][next_idx_x] = cost;
              predecessor_mono[next_idx_y][next_idx_x] = {idx_y, idx_x};
            }
          }
        }
      }
    }
  }

  if (dp[target_idx_y][target_idx_x] == numeric_limits<double>::infinity()) {
    return true; // still overflow
  }

  vector<pair<int, int>> path;

  int idx_x = target_idx_x;
  int idx_y = target_idx_y;

  // find path
  while (idx_x != -1 && idx_y != -1) {

    int real_x = idx_x + min_x;
    int real_y = idx_y + min_y;
    path.push_back({real_x, real_y});

    if (idx_x == start_idx_x && idx_y == start_idx_y)
      break;

    pair<int, int> prev = predecessor_mono[idx_y][idx_x];
    idx_y = prev.first;
    idx_x = prev.second;
  }

  reverse(path.begin(), path.end());

  net.route_segment = path;

  // update usage
  for (size_t i = 0; i + 1 < path.size(); i++) {
    int curr_x = path[i].first;
    int curr_y = path[i].second;
    int next_x = path[i + 1].first;
    int next_y = path[i + 1].second;

    if (curr_y == next_y) {
      int c = min(curr_x, next_x);
      horizontal_edges[curr_y][c].addNet(net.id);
    } else {
      int r = min(curr_y, next_y);
      vertical_edges[r][curr_x].addNet(net.id);
    }
  }

  return false;
}
void GlobalRouter::ripUpNet(Net &net) {
  const auto &path = net.route_segment;
  if (path.size() < 2)
    return;

  for (size_t i = 0; i + 1 < path.size(); ++i) {
    int x1 = path[i].first, y1 = path[i].second;
    int x2 = path[i + 1].first, y2 = path[i + 1].second;

    if (y1 == y2) { // horizontal
      int c = min(x1, x2);
      horizontal_edges[y1][c].removeNet(net.id);
    } else { // vertical
      int r = min(y1, y2);
      vertical_edges[r][x1].removeNet(net.id);
    }
  }
}
void GlobalRouter::ripUpReroute(const vector<int> &overflow_nets, int iter) {

  for (const auto &idx : overflow_nets) {

    Net &net = this->nets[idx];
    ripUpNet(net);
    bool remainOverflow = monotonicRouting(net, iter);
    if (remainOverflow) {
      AStarSearch(net, iter);
    }
  }
}
void GlobalRouter::AStarSearch(Net &net, int iter) {

  struct Node {
    Node(int x, int y, double g, int h) : x(x), y(y), g(g), h(h) {}
    int x, y;
    double g;
    int h;
    double f() const { return g + h; } // f(n) = g(n) + h(n)
  };

  const int start_x = net.pins[0].x;
  const int start_y = net.pins[0].y;
  const int target_x = net.pins[1].x;
  const int target_y = net.pins[1].y;

  auto heuristic = [&](int x, int y) -> int {
    return max(abs(target_x - x), abs(target_y - y));
  };

  auto getEdgeCost = [&](int from_x, int from_y, int to_x, int to_y) -> double {
    if (from_y == to_y) { // horizontal edge
      int c = min(from_x, to_x);
      return horizontal_edges[from_y][c].computeCost(iter);
    } else { // vertical edge
      int r = min(from_y, to_y);
      return vertical_edges[r][from_x].computeCost(iter);
    }
  };

  auto cmp = [](const Node &lhs, const Node &rhs) {
    double lhs_f = lhs.f();
    double rhs_f = rhs.f();
    if (abs(lhs_f - rhs_f) < 1e-9)
      return lhs.g > rhs.g;
    return lhs_f > rhs_f;
  };

  priority_queue<Node, vector<Node>, decltype(cmp)> Q(cmp);

  g_cost.assign(NUM_ROW,
                vector<double>(NUM_COL, numeric_limits<double>::infinity()));
  marked.assign(NUM_ROW, vector<bool>(NUM_COL, false));

  predecessor_A_start.assign(NUM_ROW,
                             vector<pair<int, int>>(NUM_COL, {-1, -1}));

  Node start(start_x, start_y, 0.0, heuristic(start_x, start_y));
  g_cost[start_y][start_x] = 0.0;
  Q.push(start);

  constexpr array<pair<int, int>, 4> directions{
      pair<int, int>{1, 0}, {-1, 0}, {0, 1}, {0, -1}}; // N S E W

  while (!Q.empty()) {
    Node current = Q.top();
    Q.pop();

    if (marked[current.y][current.x])
      continue;

    marked[current.y][current.x] = true;

    if (current.x == target_x && current.y == target_y) {

      vector<pair<int, int>> path;
      int x = current.x;
      int y = current.y;

      // 從目標回溯到起點
      while (x != -1 && y != -1) {
        path.push_back({x, y});
        if (x == start_x && y == start_y) {
          break; // 到達起點
        }
        pair<int, int> prev = predecessor_A_start[y][x];
        x = prev.first;
        y = prev.second;
      }

      reverse(path.begin(), path.end());
      net.route_segment = path;

      // update channel demand
      for (size_t i = 0; i < net.route_segment.size() - 1; i++) {
        int curr_x = net.route_segment[i].first;
        int curr_y = net.route_segment[i].second;
        int next_x = net.route_segment[i + 1].first;
        int next_y = net.route_segment[i + 1].second;

        if (curr_y == next_y) { // horizontal move
          int c = min(curr_x, next_x);
          horizontal_edges[curr_y][c].addNet(net.id);
        } else { // vertical move
          int r = min(curr_y, next_y);
          vertical_edges[r][curr_x].addNet(net.id);
        }
      }
      return;
    }

    // find neighbors
    for (const auto &dir : directions) {
      int next_x = current.x + dir.first;
      int next_y = current.y + dir.second;

      if (!inGrid(next_x, next_y) || marked[next_y][next_x])
        continue;

      double edge_cost = getEdgeCost(current.x, current.y, next_x, next_y);
      double new_g = current.g + edge_cost;

      if (new_g < g_cost[next_y][next_x]) {
        g_cost[next_y][next_x] = new_g;
        predecessor_A_start[next_y][next_x] = {current.x, current.y};
        int h = heuristic(next_x, next_y);
        Node next(next_x, next_y, new_g, h);
        Q.push(next);
      }
    }
  }
}
int GlobalRouter::checkOverflow() {

  int count = 0;
  for (int r = 0; r < (int)horizontal_edges.size(); ++r) {
    for (int c = 0; c < (int)horizontal_edges[r].size(); ++c) {
      if (horizontal_edges[r][c].isOverflow()) {
        ++count;
      }
    }
  }
  for (int r = 0; r < (int)vertical_edges.size(); ++r) {
    for (int c = 0; c < (int)vertical_edges[r].size(); ++c) {
      if (vertical_edges[r][c].isOverflow()) {
        ++count;
      }
    }
  }

  return count;
}

void GlobalRouter::solveCongestion(int iter) {

  const int NUM_INTERVALS = 30;
  vector<vector<EdgeInfo>> edge_in_interval =
      getCongestionEdgesByInterval(NUM_INTERVALS);

  for (const auto &edges : edge_in_interval) {
    if (edges.empty()) {
      continue;
    }
    processCongestionEdge(edges, iter);
  }
}
void GlobalRouter::route() {

  buildGridGraph();
  buildPinCountGrid();
  vector<int> net_order(nets.size());
  iota(net_order.begin(), net_order.end(), 0);
  sortNetByPins(net_order);

  // first iteration only minimize wore length
  for (const auto &idx : net_order) {
    Net &net = nets[idx];
    AStarSearch(net, 1);
  }

  int iteration = 2;
  int overflowCount = checkOverflow();
  while (overflowCount > 0 && iteration++ < MAX_ITER) {
    cout << "overflow channel count : " << overflowCount << endl;
    solveCongestion(iteration);
    overflowCount = checkOverflow();
  }
}

int main(int argc, char *argv[]) {

  if (argc != 3) {
    cerr << "command should be ./hw4 <input file> <output file>" << endl;
  }

  string IN_FILE = argv[1];
  string OUT_FILE = argv[2];

  GlobalRouter router;
  router.parseInput(IN_FILE);
  router.route();
  router.writeFile(OUT_FILE);

  cout << "Routing completed." << endl;

  return 0;
}
