#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

// Profiler utility classes
class Profiler {
  unordered_map<string, double> time_map_;

public:
  static Profiler &instance() {
    static Profiler inst;
    return inst;
  }
  void addTime(const string &name, double ms) { time_map_[name] += ms; }
  void report() const {
    cerr << "\n===== Profiling Report =====\n";
    for (const auto &kv : time_map_) {
      cerr << kv.first << " : " << kv.second << " ms\n";
    }
  }
};

class ScopedTimer {
  string name_;
  std::chrono::high_resolution_clock::time_point start_;

public:
  explicit ScopedTimer(const string &name)
      : name_(name), start_(std::chrono::high_resolution_clock::now()) {}
  ~ScopedTimer() {
    auto end = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(end - start_).count();
    Profiler::instance().addTime(name_, ms);
  }
};

struct Pin {
  string name;
  int x;
  int y;
};

struct Net {
  int id;
  string name;
  vector<Pin> pins;
  vector<pair<int, int>> path;

  vector<array<pair<int, int>, 2>> transformToSegment() const {

    vector<array<pair<int, int>, 2>> segments;

    if (path.size() <= 1) {
      return segments;
    }

    vector<pair<int, int>> turning_points;
    turning_points.push_back(path[0]);

    for (size_t i = 1; i < path.size(); i++) {
      if (i == path.size() - 1) {
        turning_points.push_back(path[i]);
      } else {
        // 檢查是否為轉折點
        int prev_x = path[i].first - path[i - 1].first;
        int prev_y = path[i].second - path[i - 1].second;
        int next_x = path[i + 1].first - path[i].first;
        int next_y = path[i + 1].second - path[i].second;

        bool prev_horizontal = (prev_y == 0 && prev_x != 0);
        bool prev_vertical = (prev_x == 0 && prev_y != 0);
        bool next_horizontal = (next_y == 0 && next_x != 0);
        bool next_vertical = (next_x == 0 && next_y != 0);

        if ((prev_horizontal && next_vertical) ||
            (prev_vertical && next_horizontal)) {
          turning_points.push_back(path[i]);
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

  bool hasDuplicate() const {
    if (path.size() < 2)
      return false;

    // 檢查節點是否重覆
    unordered_set<uint64_t> seen_node;
    auto packNode = [](int x, int y) {
      return (static_cast<uint64_t>(x) << 32) | static_cast<uint32_t>(y);
    };
    for (const auto &pt : path) {
      uint64_t k = packNode(pt.first, pt.second);
      if (!seen_node.insert(k).second)
        return true;
    }

    return false;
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
  void getNets(vector<int> &out) const {
    out.clear();
    out.reserve(net_ids.size());
    out.insert(out.end(), net_ids.begin(), net_ids.end());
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
  GlobalRouter() : last_iteration_time_(0.0) {}
  void parseInput(const string &in_file);
  void writeFile(const string &out_file);
  void route();
  void setStartTime(std::chrono::high_resolution_clock::time_point start_time) {
    start_time_ = start_time;
  }

private:
  inline bool inGrid(int x, int y) const {
    // x,y coordinate is reverse of x major coordinate
    return y >= 0 && y < NUM_ROW && x >= 0 && x < NUM_COL;
  }

  const int MAX_ITER = 25;
  int NUM_ROW, NUM_COL;
  int VERTICAL_CAP, HORIZONTAL_CAP;
  vector<vector<Channel>> horizontal_edges; // (NUM_ROW, NUM_COL-1)
  vector<vector<Channel>> vertical_edges;   // (NUM_ROW-1, NUM_COL)
  vector<vector<int>> prefix_sum;
  vector<Net> nets;
  vector<Pin> pins;
  vector<vector<double>> dp;
  vector<vector<pair<int, int>>> predecessor_mono;
  vector<vector<pair<int, int>>> predecessor_A_start;
  vector<vector<bool>> marked;
  vector<vector<double>> g_cost;

  // === Timestamp buffers for optimized search ===
  vector<double> g_cost_buf; // flattened grid, size NUM_ROW*NUM_COL
  vector<pair<int, int>> pred_buf;
  vector<uint32_t> closed_stamp;
  vector<uint32_t> cost_stamp;
  uint32_t stamp = 1;

  // === Time management ===
  std::chrono::high_resolution_clock::time_point start_time_;
  static constexpr double TIME_LIMIT = 445.0;
  double last_iteration_time_; // seconds
  bool shouldStopDueToTimeLimit() const;
  bool shouldStopBeforeNextIteration() const;

  void buildGridGraph();
  void buildPinCountGrid();
  void sortNetByPins(vector<int> &net_order);
  void sortNetByBBoxSize(vector<int> &net_order);
  void AStarSearch(Net &net, int iter);
  void ripUpNet(Net &net);
  void ripUpReroute(const vector<int> &overflow_nets, int iter);
  void solveCongestion(int iter);
  void processCongestionEdge(const vector<EdgeInfo> &seeds, int iter);
  void refineWireLength();
  void H_EdgeShifting(Net &net);
  void V_EdgeShifting(Net &net);
  void insertIntermediatePoints(vector<pair<int, int>> &path);
  void removeDuplicateNodes(vector<pair<int, int>> &path);

  int computeNetHPWL(const Net &net);
  int computeNetPathLen(const Net &net);
  bool wouldOverflowIfAddPath(const Net &net,
                              const vector<pair<int, int>> &path);
  int computeWireLength();
  int checkOverflow();

  double getMaxCongestionValue();
  double computeAvgCong(const vector<EdgeInfo> &edges);

  bool monotonicRouting(Net &net, int iter);

  vector<vector<EdgeInfo>> getCongestionEdgesByInterval(int num_intervals);
  CongestionRegion expandRegion(const EdgeInfo &edge, double lower_bound);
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

  // 暫存用的 nets 容器，重複使用以避免大量小型配置
  vector<int> nets_in_edge_tmp;
  nets_in_edge_tmp.reserve(32);

  for (const auto &seed : seeds) {

    CongestionRegion R = expandRegion(seed, seed.lower_bound);

    // find each net in region
    unordered_set<int> nets_set;
    for (const EdgeInfo &edge : R.edges) {
      int x = edge.c;
      int y = edge.r;
      Channel &C =
          edge.is_horizontal ? horizontal_edges[y][x] : vertical_edges[y][x];

      nets_in_edge_tmp.clear();
      C.getNets(nets_in_edge_tmp);
      nets_set.insert(nets_in_edge_tmp.begin(), nets_in_edge_tmp.end());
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
int GlobalRouter::computeNetHPWL(const Net &net) {

  int min_x = net.pins[0].x, max_x = net.pins[0].x;
  int min_y = net.pins[0].y, max_y = net.pins[0].y;
  for (const auto &p : net.pins) {
    min_x = min(min_x, p.x);
    max_x = max(max_x, p.x);
    min_y = min(min_y, p.y);
    max_y = max(max_y, p.y);
  }
  return (max_x - min_x) + (max_y - min_y);
}

int GlobalRouter::computeNetPathLen(const Net &net) {
  int wl = 0;
  auto segs = net.transformToSegment();
  for (const auto &seg : segs) {
    wl += abs(seg[1].first - seg[0].first) + abs(seg[1].second - seg[0].second);
  }
  return wl;
}

bool GlobalRouter::wouldOverflowIfAddPath(const Net &net,
                                          const vector<pair<int, int>> &path) {
  if (path.size() < 2)
    return false;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    auto [x1, y1] = path[i];
    auto [x2, y2] = path[i + 1];
    if (y1 == y2) {
      int c = min(x1, x2);
      if (horizontal_edges[y1][c].getUsage() + 1 >
          horizontal_edges[y1][c].getCapacity())
        return true;
    } else if (x1 == x2) {
      int r = min(y1, y2);
      if (vertical_edges[r][x1].getUsage() + 1 >
          vertical_edges[r][x1].getCapacity())
        return true;
    } else {
      // 出現非水平/垂直 segment 視為不合法
      return true;
    }
  }
  return false;
}
bool GlobalRouter::shouldStopDueToTimeLimit() const {
  auto current_time = std::chrono::high_resolution_clock::now();
  auto elapsed =
      std::chrono::duration<double>(current_time - start_time_).count();
  return elapsed >= TIME_LIMIT;
}

bool GlobalRouter::shouldStopBeforeNextIteration() const {
  auto current_time = std::chrono::high_resolution_clock::now();
  auto elapsed =
      std::chrono::duration<double>(current_time - start_time_).count();
  double remaining_time = TIME_LIMIT - elapsed;

  // If we haven't tracked any iteration time yet, use a conservative estimate
  // Otherwise, check if remaining time is less than last iteration time
  if (last_iteration_time_ <= 0.0) {
    // For first iteration, use a conservative estimate (e.g., 5 seconds)
    return remaining_time < 5.0;
  }

  // Stop if remaining time is less than last iteration time (with small buffer)
  return remaining_time < last_iteration_time_ * 1.1; // 1.1x buffer for safety
}

int GlobalRouter::computeWireLength() {
  ScopedTimer timer(__func__);
  long long wl = 0;
  for (const auto &net : nets) {
    wl += computeNetPathLen(net);
  }
  return static_cast<int>(wl);
}
void GlobalRouter::buildPinCountGrid() {
  ScopedTimer timer(__func__);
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
  ScopedTimer timer(__func__);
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

  g_cost.resize(NUM_ROW, vector<double>(NUM_COL));
  marked.resize(NUM_ROW, vector<bool>(NUM_COL));
  predecessor_A_start.resize(NUM_ROW, vector<pair<int, int>>(NUM_COL));

  // allocate timestamp buffers once
  int gridN = NUM_ROW * NUM_COL;
  g_cost_buf.resize(gridN);
  pred_buf.resize(gridN);
  closed_stamp.assign(gridN, 0);
  cost_stamp.assign(gridN, 0);
}
void GlobalRouter::parseInput(const string &in_file) {
  ScopedTimer timer(__func__);
  FILE *f = fopen(in_file.c_str(), "rb");
  if (!f) {
    cerr << "Error opening file: " << in_file << endl;
    return;
  }

  fseek(f, 0, SEEK_END);
  long fileSize = ftell(f);
  fseek(f, 0, SEEK_SET);

  vector<char> buffer(fileSize + 1);
  size_t bytesRead = fread(buffer.data(), 1, fileSize, f);
  (void)bytesRead; // suppress unused warning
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
  ScopedTimer timer(__func__);
  net.path.clear();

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

  net.path = path;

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
  const auto &path = net.path;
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
  ScopedTimer timer(__func__);

  const int sx = net.pins[0].x;
  const int sy = net.pins[0].y;
  const int tx = net.pins[1].x;
  const int ty = net.pins[1].y;

  auto heuristic = [&](int x, int y) -> int {
    return max(abs(tx - x), abs(ty - y));
  };
  auto edgeCost = [&](int x1, int y1, int x2, int y2) -> double {
    if (y1 == y2) {
      return horizontal_edges[y1][min(x1, x2)].computeCost(iter);
    } else {
      return vertical_edges[min(y1, y2)][x1].computeCost(iter);
    }
  };

  ++stamp;
  uint32_t S = stamp;
  auto idx1D = [&](int x, int y) { return y * NUM_COL + x; };

  int si = idx1D(sx, sy);
  g_cost_buf[si] = 0.0;
  cost_stamp[si] = S;

  struct Node {
    int x, y;
    double g;
    int h;
    double f() const { return g + h; }
  };
  auto cmp = [&, tx, ty](const Node &a, const Node &b) {
    double af = a.f(), bf = b.f();
    if (abs(af - bf) < 1e-9) {
      // breaking tie use manhattan distance
      int a_manhattan = abs(tx - a.x) + abs(ty - a.y);
      int b_manhattan = abs(tx - b.x) + abs(ty - b.y);
      return a_manhattan != b_manhattan ? a_manhattan > b_manhattan : a.g > b.g;
    }
    return af > bf;
  };
  priority_queue<Node, vector<Node>, decltype(cmp)> Q(cmp);
  Q.push({sx, sy, 0.0, heuristic(sx, sy)});

  constexpr array<pair<int, int>, 4> DIR{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};

  while (!Q.empty()) {
    Node cur = Q.top();
    Q.pop();
    int ci = idx1D(cur.x, cur.y);
    if (closed_stamp[ci] == S)
      continue;
    closed_stamp[ci] = S;

    if (cur.x == tx && cur.y == ty) {
      vector<pair<int, int>> path;
      for (int x = tx, y = ty;;) {
        path.push_back({x, y});
        if (x == sx && y == sy)
          break;
        auto prev = pred_buf[idx1D(x, y)];
        x = prev.first;
        y = prev.second;
      }
      reverse(path.begin(), path.end());
      net.path.swap(path);

      // update demand
      for (size_t i = 0; i + 1 < net.path.size(); ++i) {
        int x1 = net.path[i].first;
        int y1 = net.path[i].second;
        int x2 = net.path[i + 1].first;
        int y2 = net.path[i + 1].second;
        if (y1 == y2) {
          horizontal_edges[y1][min(x1, x2)].addNet(net.id);
        } else {
          vertical_edges[min(y1, y2)][x1].addNet(net.id);
        }
      }
      return;
    }

    for (auto [dx, dy] : DIR) {
      int nx = cur.x + dx;
      int ny = cur.y + dy;
      if (!inGrid(nx, ny))
        continue;
      int ni = idx1D(nx, ny);
      if (closed_stamp[ni] == S)
        continue;

      double new_g = cur.g + edgeCost(cur.x, cur.y, nx, ny);
      double old_g = (cost_stamp[ni] == S) ? g_cost_buf[ni]
                                           : numeric_limits<double>::infinity();
      if (new_g < old_g) {
        g_cost_buf[ni] = new_g;
        cost_stamp[ni] = S;
        pred_buf[ni] = {cur.x, cur.y};
        Q.push({nx, ny, new_g, heuristic(nx, ny)});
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
  ScopedTimer timer(__func__);
  const int NUM_INTERVALS = 10;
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

  ScopedTimer timer(__func__);
  buildGridGraph();
  buildPinCountGrid();
  vector<int> net_order(nets.size());
  iota(net_order.begin(), net_order.end(), 0);
  sortNetByPins(net_order);

  // first iteration only minimize wire length
  for (const auto &idx : net_order) {
    Net &net = nets[idx];
    AStarSearch(net, 1);
  }

  cout << "====================================\n";
  cout << "best wire length : " << computeWireLength() << endl;
  cout << "====================================\n";

  // solve overflow
  int iteration = 2;
  int overflowCount = checkOverflow();
  bool writeNow = false;
  while (overflowCount > 0 && iteration++ < MAX_ITER) {

    if (shouldStopBeforeNextIteration()) {
      writeNow = true;
      break;
    }

    auto iter_start = std::chrono::high_resolution_clock::now();

    cout << "overflow channel count : " << overflowCount << endl;
    solveCongestion(iteration);
    overflowCount = checkOverflow();

    // Update last iteration time
    auto iter_end = std::chrono::high_resolution_clock::now();
    last_iteration_time_ =
        std::chrono::duration<double>(iter_end - iter_start).count();
  }

  if (writeNow)
    return;

  int baseline_wl = computeWireLength();
  cout << "====================================\n";
  cout << "current wire length : " << baseline_wl << endl;
  cout << "====================================\n";

  // try to reduce wire length
  refineWireLength();

  int refine_wl = computeWireLength();
  cout << "====================================\n";
  cout << "refined wire length : " << refine_wl << endl;
  cout << "====================================\n";
}

void GlobalRouter::insertIntermediatePoints(vector<pair<int, int>> &path) {

  if (path.size() < 2)
    return;

  vector<pair<int, int>> fixed;
  fixed.reserve(path.size() * 2);
  auto pushUniq = [&](int x, int y) {
    if (fixed.empty() || fixed.back().first != x || fixed.back().second != y)
      fixed.emplace_back(x, y);
  };

  for (size_t i = 0; i + 1 < path.size(); ++i) {

    auto [x1, y1] = path[i];
    auto [x2, y2] = path[i + 1];

    pushUniq(x1, y1);

    if (x1 == x2) {
      int step = (y2 > y1) ? 1 : -1;
      for (int y = y1 + step; y != y2; y += step)
        pushUniq(x1, y);
    } else if (y1 == y2) {
      int step = (x2 > x1) ? 1 : -1;
      for (int x = x1 + step; x != x2; x += step)
        pushUniq(x, y1);
    } else {
      int step_x = (x2 > x1) ? 1 : -1;
      for (int x = x1 + step_x; x != x2; x += step_x)
        pushUniq(x, y1);

      pushUniq(x2, y1);

      int step_y = (y2 > y1) ? 1 : -1;
      for (int y = y1 + step_y; y != y2; y += step_y)
        pushUniq(x2, y);
    }
  }

  pushUniq(path.back().first, path.back().second);
  path.swap(fixed);
}

void GlobalRouter::removeDuplicateNodes(vector<pair<int, int>> &path) {
  vector<pair<int, int>> cleaned;
  cleaned.reserve(path.size());
  for (const auto &p : path) {
    if (cleaned.empty() || cleaned.back() != p)
      cleaned.emplace_back(p);
  }
  path.swap(cleaned);
}

void GlobalRouter::V_EdgeShifting(Net &net) {

  if (net.path.size() < 3)
    return;

  int tx = net.path.back().first;
  const vector<array<pair<int, int>, 2>> &segs = net.transformToSegment();

  for (size_t s = 0; s < segs.size(); ++s) {
    auto p0 = segs[s][0];
    auto p1 = segs[s][1];
    if (p0.first != p1.first)
      continue; // skip horizontal edge

    int x = p0.first;
    int yB = min(p0.second, p1.second);
    int yT = max(p0.second, p1.second);

    int dx = (tx > x) ? 1 : (tx < x ? -1 : 0);
    if (dx == 0)
      continue;

    int best_x = x;
    int best_dl = 0;
    int k = 1;
    int newX = x + dx;

    while (newX >= 0 && newX < NUM_COL - 1) {
      // capacity check on vertical and crossing horizontals
      bool ok = true;
      for (int y = yB; y < yT; ++y) {
        if (vertical_edges[y][newX].getUsage() + 1 >
            vertical_edges[y][newX].getCapacity()) {
          ok = false;
          break;
        }
        if (horizontal_edges[y][min(x, newX)].isOverflow()) {
          ok = false;
          break;
        }
      }
      if (!ok)
        break;

      // compute delta length
      auto prev = (s == 0) ? p0 : segs[s - 1][0];
      auto next = (s + 1 == segs.size()) ? p1 : segs[s + 1][1];
      int dL = abs(newX - prev.first) + abs(newX - next.first) -
               (abs(x - prev.first) + abs(x - next.first));

      if (dL < best_dl) {
        best_dl = dL;
        best_x = newX;
      }

      ++k;
      newX = x + k * dx;
    }

    if (best_x == x)
      continue;

    ripUpNet(net);

    // update x-coordinate
    for (auto &pt : net.path)
      if (pt.first == x && pt.second >= yB && pt.second <= yT)
        pt.first = best_x;

    // remove duplicate nodes
    removeDuplicateNodes(net.path);

    // insert intermediate points
    insertIntermediatePoints(net.path);

    if (net.hasDuplicate()) {
      cout << "d";
    }

    // re-add rest of path demand
    for (size_t i = 0; i + 1 < net.path.size(); ++i) {
      auto [x1, y1] = net.path[i];
      auto [x2, y2] = net.path[i + 1];
      if (y1 == y2) {
        int hc = min(x1, x2);
        // if (hc >= horizontal_edges[y1].size()) {
        //   cout << "a";
        // }
        horizontal_edges[y1][hc].addNet(net.id);
      } else if (x1 == x2) {
        int vc_r = min(y1, y2);
        // if (vc_r >= vertical_edges.size()) {
        //   cout << "A";
        // }
        vertical_edges[vc_r][x1].addNet(net.id);
      } else {
        cerr << "invalid segment !!!" << endl;
        exit(1);
      }
    }
  }
}
void GlobalRouter::H_EdgeShifting(Net &net) {

  if (net.path.size() < 3)
    return;

  int ty = net.pins[1].y;

  const vector<array<pair<int, int>, 2>> &segs = net.transformToSegment();

  for (size_t s = 0; s < segs.size(); ++s) {
    auto p0 = segs[s][0];
    auto p1 = segs[s][1];
    if (p0.second != p1.second)
      continue; // skip vertical edge

    int y = p0.second;
    int xL = min(p0.first, p1.first);
    int xR = max(p0.first, p1.first);

    int dy = (ty > y) ? 1 : (ty < y ? -1 : 0);
    if (dy == 0)
      continue;

    int k = 1;
    int best_y = y;
    int best_dl = 0;
    int newY = y + k * dy;
    while (newY >= 0 && newY < NUM_ROW - 1) {
      // check overflow
      bool ok = true;
      for (int x = xL; x < xR; ++x) {
        if (horizontal_edges[newY][x].getUsage() + 1 >
            horizontal_edges[newY][x].getCapacity()) {
          ok = false;
          break;
        }
        if (vertical_edges[min(y, newY)][x].isOverflow()) {
          ok = false;
          break;
        }
      }
      if (!ok)
        break;

      // compute ΔL
      auto prev = (s == 0) ? p0 : segs[s - 1][0];
      auto next = (s + 1 == segs.size()) ? p1 : segs[s + 1][1];
      int dL = abs(newY - prev.second) + abs(newY - next.second) -
               (abs(y - prev.second) + abs(y - next.second));

      if (dL < best_dl) {
        best_dl = dL;
        best_y = newY;
      }

      ++k;
      newY = y + k * dy;
    }

    if (best_y == y)
      continue;

    ripUpNet(net);

    // update new y-coordinate
    for (auto &pt : net.path) {
      if (pt.second == y && pt.first >= xL && pt.first <= xR) {
        pt.second = best_y;
      }
    }

    // remove duplicate nodes
    removeDuplicateNodes(net.path);

    // insert intermediate points
    insertIntermediatePoints(net.path);

    if (net.hasDuplicate()) {
      cout << "d";
    }
    // add net to channel
    for (size_t i = 0; i + 1 < net.path.size(); ++i) {
      auto [x1, y1] = net.path[i];
      auto [x2, y2] = net.path[i + 1];
      if (y1 == y2) {
        int hc = min(x1, x2);
        // if (hc >= horizontal_edges[y1].size()) {
        //   cout << "a";
        // }
        horizontal_edges[y1][hc].addNet(net.id);
      } else if (x1 == x2) {
        int vc_r = min(y1, y2);
        // if (vc_r >= vertical_edges.size()) {
        //   cout << "A";
        // }
        vertical_edges[vc_r][x1].addNet(net.id);
      } else {
        cerr << "invalid segment !!!" << endl;
        exit(1);
      }
    }
  }
}
void GlobalRouter::refineWireLength() {
  ScopedTimer timer(__func__);

  const int MAX_REFINE_ITER = 3;
  int prev_wl = computeWireLength();
  last_iteration_time_ = 0.0; // Reset for refine iterations

  for (int iter = 0; iter < MAX_REFINE_ITER; ++iter) {
    // Check if we have enough time for next iteration
    if (shouldStopBeforeNextIteration()) {
      return;
    }

    // Track iteration start time
    auto refine_iter_start = std::chrono::high_resolution_clock::now();

    // 每輪重新計算候選（基於當前 slack）
    struct Cand {
      int id, slack;
    };
    vector<Cand> cands;

    for (size_t i = 0; i < nets.size(); ++i) {
      const Net &net = nets[i];
      if (net.path.size() < 2 || net.pins.size() < 2)
        continue;
      int hpwl = computeNetHPWL(net);
      int len = computeNetPathLen(net);
      int slack = len - hpwl;
      if (slack > 0) {
        cands.push_back({static_cast<int>(i), slack});
      }
    }

    if (cands.empty())
      break;

    // 按 slack 從大到小排序
    sort(cands.begin(), cands.end(),
         [](const Cand &a, const Cand &b) { return a.slack > b.slack; });

    cout << "Refine iter " << iter + 1 << ": candidates=" << cands.size();

    int improved = 0;

    for (const auto &c : cands) {
      Net &net = nets[c.id];
      vector<pair<int, int>> old_path = net.path;
      int old_len = computeNetPathLen(net);

      ripUpNet(net);

      // 嘗試 monotonic routing
      bool overflow = monotonicRouting(net, 1);
      if (!overflow) {
        int new_len = computeNetPathLen(net);
        if (new_len < old_len && !wouldOverflowIfAddPath(net, net.path)) {
          improved++;
          continue;
        }
      }

      // 嘗試 A* search
      AStarSearch(net, 1);
      int new_len = computeNetPathLen(net);

      if (wouldOverflowIfAddPath(net, net.path) || new_len >= old_len) {
        net.path = old_path;
      } else {
        improved++;
      }

      // 添加 usage
      const auto &final_path = net.path;
      for (size_t i = 0; i + 1 < final_path.size(); ++i) {
        auto [x1, y1] = final_path[i];
        auto [x2, y2] = final_path[i + 1];
        if (y1 == y2) {
          horizontal_edges[y1][min(x1, x2)].addNet(net.id);
        } else {
          vertical_edges[min(y1, y2)][x1].addNet(net.id);
        }
      }
    }

    int curr_wl = computeWireLength();
    cout << ", improved=" << improved << ", WL: " << prev_wl << " -> "
         << curr_wl << endl;

    // Update last iteration time
    auto refine_iter_end = std::chrono::high_resolution_clock::now();
    last_iteration_time_ =
        std::chrono::duration<double>(refine_iter_end - refine_iter_start)
            .count();

    // 無改善則提前結束
    if (curr_wl >= prev_wl) {
      break;
    }
    prev_wl = curr_wl;
  }
}
int main(int argc, char *argv[]) {

  if (argc != 3) {
    cerr << "command should be ./hw4 <input file> <output file>" << endl;
  }

  // Record program start time
  auto program_start_time = std::chrono::high_resolution_clock::now();

  string IN_FILE = argv[1];
  string OUT_FILE = argv[2];

  GlobalRouter router;
  router.setStartTime(program_start_time);
  router.parseInput(IN_FILE);
  router.route();
  router.writeFile(OUT_FILE);

  cout << "Routing completed." << endl;

  // Profiler::instance().report();

  return 0;
}
