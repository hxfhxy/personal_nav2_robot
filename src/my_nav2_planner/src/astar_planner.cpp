// 全局规划：栅格 A*。
// 输入 map 系下的起点、终点位姿，输出 nav_msgs::Path，每个点是格子中心的世界坐标。
// 只读全局代价地图（加锁访问，不修改代价地图）；这里不做平滑，折线交给 my_nav2_smoother 变成曲线。
#include "my_nav2_planner/astar_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <cmath>
#include <mutex>
#include <queue>
#include <vector>
#include <limits>
#include <algorithm>

namespace my_nav2_planner
{
  void MyAStarPlanner::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> /*tf*/,  // 全局规划在 map 坐标系做，这里不用 TF
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros){
      costmap_ = costmap_ros->getCostmap();                 // 真正的二维栅格
      global_frame_ = costmap_ros->getGlobalFrameID();      // 通常 "map"
      name_ = name;
      auto node = parent.lock();
      clock_ = node->get_clock();
      logger_ = node->get_logger();

      nav2_util::declare_parameter_if_not_declared(
        node, name + ".allow_unknown", rclcpp::ParameterValue(true));
      nav2_util::declare_parameter_if_not_declared(
        node, name + ".lethal_cost",
        rclcpp::ParameterValue(static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)));
      nav2_util::declare_parameter_if_not_declared(
        node, name + ".tolerance", rclcpp::ParameterValue(0.5));
      nav2_util::declare_parameter_if_not_declared(
        node, name + ".path_hysteresis_ratio", rclcpp::ParameterValue(0.82));
      nav2_util::declare_parameter_if_not_declared(
        node, name + ".reversal_hysteresis_ratio", rclcpp::ParameterValue(0.65));

      node->get_parameter(name + ".allow_unknown", allow_unknown_);
      int lethal = static_cast<int>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
      node->get_parameter(name + ".lethal_cost", lethal);
      lethal_cost_ = static_cast<unsigned char>(std::clamp(lethal, 1, 254));
      node->get_parameter(name + ".tolerance", tolerance_);
      node->get_parameter(name + ".path_hysteresis_ratio", path_hysteresis_ratio_);
      node->get_parameter(name + ".reversal_hysteresis_ratio", reversal_hysteresis_ratio_);
      path_hysteresis_ratio_ = std::clamp(path_hysteresis_ratio_, 0.1, 1.0);
      reversal_hysteresis_ratio_ = std::clamp(reversal_hysteresis_ratio_, 0.1, 1.0);
      if (!std::isfinite(tolerance_) || tolerance_ < 0.0) {
        tolerance_ = 0.0;
      }
      has_last_plan_ = false;
      last_plan_was_frontier_ = false;
    }

  void MyAStarPlanner::cleanup(){
    RCLCPP_INFO(logger_, "Cleaning up MyAStarPlanner");
    has_last_plan_ = false;
    last_plan_.poses.clear();
  }

  void MyAStarPlanner::activate(){
    RCLCPP_INFO(logger_, "Activating MyAStarPlanner");
  }
  void MyAStarPlanner::deactivate(){
    RCLCPP_INFO(logger_, "Deactivating MyAStarPlanner");
    has_last_plan_ = false;
  }

  // 返回 true = 这格不能走。
  bool MyAStarPlanner::isBlocked(unsigned int mx, unsigned int my) const {
    if(mx>=costmap_->getSizeInCellsX() || my>=costmap_->getSizeInCellsY()){
      return true;  // 地图外面
    }
    const unsigned char cost = costmap_->getCost(mx,my);
    if(cost==nav2_costmap_2d::NO_INFORMATION){
      return !allow_unknown_;
    }
    // 默认 253=贴身膨胀，254=致命障碍，都当墙
    return cost >= lethal_cost_;
  }

  bool MyAStarPlanner::findNearestFreeGoal(
    unsigned int goal_x, unsigned int goal_y,
    unsigned int & out_x, unsigned int & out_y) const
  {
    if (!isBlocked(goal_x, goal_y)) {
      out_x = goal_x;
      out_y = goal_y;
      return true;
    }
    if (tolerance_ <= 0.0) {
      return false;
    }
    const double resolution = std::max(costmap_->getResolution(), 1e-3);
    const int radius = static_cast<int>(std::ceil(tolerance_ / resolution));
    const int nx = static_cast<int>(costmap_->getSizeInCellsX());
    const int ny = static_cast<int>(costmap_->getSizeInCellsY());
    const int gx = static_cast<int>(goal_x);
    const int gy = static_cast<int>(goal_y);

    double best_dist2 = std::numeric_limits<double>::infinity();
    bool found = false;
    for (int dy = -radius; dy <= radius; ++dy) {
      for (int dx = -radius; dx <= radius; ++dx) {
        const double dist2 = static_cast<double>(dx * dx + dy * dy);
        if (dist2 * resolution * resolution > tolerance_ * tolerance_ || dist2 >= best_dist2) {
          continue;
        }
        const int x = gx + dx;
        const int y = gy + dy;
        if (x < 0 || y < 0 || x >= nx || y >= ny) {
          continue;
        }
        if (!isBlocked(static_cast<unsigned int>(x), static_cast<unsigned int>(y))) {
          best_dist2 = dist2;
          out_x = static_cast<unsigned int>(x);
          out_y = static_cast<unsigned int>(y);
          found = true;
        }
      }
    }
    return found;
  }

  std::vector<std::pair<unsigned int, unsigned int>> MyAStarPlanner::searchAstarToFrontier(
    unsigned int start_x, unsigned int start_y,
    double goal_wx, double goal_wy,
    bool allow_map_border) const
  {
    const int nx = static_cast<int>(costmap_->getSizeInCellsX());
    const int ny = static_cast<int>(costmap_->getSizeInCellsY());
    const int ns = nx * ny;
    if (ns <= 0) {
      return {};
    }
    auto idx = [nx](int x, int y) { return y * nx + x; };
    auto valid = [nx, ny](int x, int y) { return x >= 0 && y >= 0 && x < nx && y < ny; };

    const int start = idx(static_cast<int>(start_x), static_cast<int>(start_y));
    const double res = std::max(costmap_->getResolution(), 1e-3);
    double start_wx = 0.0, start_wy = 0.0;
    costmap_->mapToWorld(start_x, start_y, start_wx, start_wy);

    std::vector<double> g(ns, std::numeric_limits<double>::infinity());
    std::vector<int> parent(ns, -1);
    std::vector<char> closed(ns, 0);

    const bool start_blocked = isBlocked(start_x, start_y);
    auto is_start_escape_cell = [&](int cx, int cy, int x, int y) {
      if (!start_blocked) {
        return false;
      }
      if (std::max(std::abs(x - static_cast<int>(start_x)),
                   std::abs(y - static_cast<int>(start_y))) > 2)
      {
        return false;
      }
      const unsigned char next_cost = costmap_->getCost(
        static_cast<unsigned int>(x), static_cast<unsigned int>(y));
      if (next_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
        (next_cost == nav2_costmap_2d::NO_INFORMATION && !allow_unknown_))
      {
        return false;
      }
      return isBlocked(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy));
    };

    const int dx4[4] = {1, -1, 0, 0};
    const int dy4[4] = {0, 0, 1, -1};
    auto is_frontier_cell = [&](int x, int y) {
      const unsigned char c = costmap_->getCost(
        static_cast<unsigned int>(x), static_cast<unsigned int>(y));
      if (c == nav2_costmap_2d::NO_INFORMATION) {
        return true;
      }
      if (allow_map_border && (x == 0 || y == 0 || x == nx - 1 || y == ny - 1)) {
        return true;
      }
      for (int k = 0; k < 4; ++k) {
        const int tx = x + dx4[k];
        const int ty = y + dy4[k];
        if (valid(tx, ty) &&
          costmap_->getCost(static_cast<unsigned int>(tx), static_cast<unsigned int>(ty)) ==
            nav2_costmap_2d::NO_INFORMATION)
        {
          return true;
        }
      }
      return false;
    };

    const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const double step[8] = {
      1.0, 1.0, 1.0, 1.0,
      std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0)
    };

    std::priority_queue<std::pair<double, int>,
                        std::vector<std::pair<double, int>>,
                        std::greater<std::pair<double, int>>> open;
    g[start] = 0.0;
    open.push({0.0, start});

    int best_frontier = -1;
    double best_frontier_score = std::numeric_limits<double>::infinity();
    int best_any = -1;
    double best_any_dist = std::numeric_limits<double>::infinity();
    int expanded = 0;
    constexpr int kMaxExpansions = 250000;

    while (!open.empty() && expanded < kMaxExpansions) {
      const int cur = open.top().second;
      open.pop();
      if (closed[cur]) {
        continue;
      }
      closed[cur] = 1;
      ++expanded;

      const int cx = cur % nx;
      const int cy = cur / nx;
      double wx = 0.0, wy = 0.0;
      costmap_->mapToWorld(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy), wx, wy);
      const double dist_to_goal = std::hypot(wx - goal_wx, wy - goal_wy);
      const double dist_from_start = std::hypot(wx - start_wx, wy - start_wy);

      if (cur != start && is_frontier_cell(cx, cy)) {
        // 以到真实目标的距离为主，附带轻微路程权重避免在对称岔口来回跳变
        const double score = dist_to_goal + 0.15 * g[cur] * res;
        if (score < best_frontier_score) {
          best_frontier_score = score;
          best_frontier = cur;
        }
      }
      if (allow_map_border && dist_from_start >= 0.30 && dist_to_goal < best_any_dist) {
        best_any_dist = dist_to_goal;
        best_any = cur;
      }

      for (int k = 0; k < 8; ++k) {
        const int x = cx + dx[k];
        const int y = cy + dy[k];
        if (!valid(x, y)) {
          continue;
        }
        const bool next_blocked = isBlocked(
          static_cast<unsigned int>(x), static_cast<unsigned int>(y));
        if (next_blocked && !is_start_escape_cell(cx, cy, x, y)) {
          continue;
        }
        if (dx[k] && dy[k]) {
          const bool side1_blocked = isBlocked(
            static_cast<unsigned int>(cx + dx[k]), static_cast<unsigned int>(cy));
          const bool side2_blocked = isBlocked(
            static_cast<unsigned int>(cx), static_cast<unsigned int>(cy + dy[k]));
          if (cur != start && (side1_blocked || side2_blocked)) {
            continue;
          }
          if (cur == start &&
            (costmap_->getCost(static_cast<unsigned int>(cx + dx[k]), static_cast<unsigned int>(cy)) ==
              nav2_costmap_2d::LETHAL_OBSTACLE ||
             costmap_->getCost(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy + dy[k])) ==
              nav2_costmap_2d::LETHAL_OBSTACLE))
          {
            continue;
          }
        }
        const int nxt = idx(x, y);
        if (closed[nxt]) {
          continue;
        }
        const unsigned char cell_cost = costmap_->getCost(
          static_cast<unsigned int>(x), static_cast<unsigned int>(y));
        const double cost_penalty = (cell_cost == nav2_costmap_2d::NO_INFORMATION)
          ? 0.25
          : static_cast<double>(cell_cost) / static_cast<double>(lethal_cost_);
        const double tent = g[cur] + step[k] + cost_penalty;
        if (tent >= g[nxt]) {
          continue;
        }
        g[nxt] = tent;
        parent[nxt] = cur;
        open.push({tent, nxt});
      }
    }

    const int chosen = (best_frontier >= 0) ? best_frontier : best_any;
    if (chosen < 0 || chosen == start) {
      return {};
    }

    std::vector<std::pair<unsigned int, unsigned int>> cells;
    for (int cur = chosen; cur != -1; cur = parent[cur]) {
      cells.emplace_back(
        static_cast<unsigned int>(cur % nx),
        static_cast<unsigned int>(cur / nx));
    }
    std::reverse(cells.begin(), cells.end());
    return cells;
  }

  double MyAStarPlanner::computePathLength(const nav_msgs::msg::Path & path)
  {
    double len = 0.0;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      len += std::hypot(b.x - a.x, b.y - a.y);
    }
    return len;
  }

  bool MyAStarPlanner::isDepartureReversal(
    const nav_msgs::msg::Path & old_path,
    const nav_msgs::msg::Path & new_path)
  {
    auto heading_vec = [](const nav_msgs::msg::Path & p, double & vx, double & vy) -> bool {
      if (p.poses.size() < 2) {
        return false;
      }
      const auto & p0 = p.poses.front().pose.position;
      double acc = 0.0;
      size_t pick = p.poses.size() - 1;
      for (size_t i = 1; i < p.poses.size(); ++i) {
        const auto & a = p.poses[i - 1].pose.position;
        const auto & b = p.poses[i].pose.position;
        acc += std::hypot(b.x - a.x, b.y - a.y);
        if (acc >= 0.50) {
          pick = i;
          break;
        }
      }
      const auto & pt = p.poses[pick].pose.position;
      const double dx = pt.x - p0.x;
      const double dy = pt.y - p0.y;
      const double n = std::hypot(dx, dy);
      if (n < 0.08) {
        return false;
      }
      vx = dx / n;
      vy = dy / n;
      return true;
    };

    double ox = 0.0, oy = 0.0, nx = 0.0, ny = 0.0;
    if (!heading_vec(old_path, ox, oy) || !heading_vec(new_path, nx, ny)) {
      return false;
    }
    // 初始出发方向夹角 > 90° 视为反向绕行拓扑切换
    return (ox * nx + oy * ny) < 0.0;
  }

  bool MyAStarPlanner::extractValidLastPlanSuffix(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    nav_msgs::msg::Path & suffix,
    double & remaining_length) const
  {
    if (!has_last_plan_ || last_plan_was_frontier_ || last_plan_.poses.size() < 2) {
      return false;
    }
    const double gx = goal.pose.position.x;
    const double gy = goal.pose.position.y;
    if (std::hypot(gx - last_goal_.x, gy - last_goal_.y) > 0.15) {
      return false;
    }
    const auto & last_end = last_plan_.poses.back().pose.position;
    if (std::hypot(gx - last_end.x, gy - last_end.y) > tolerance_ + 0.15) {
      return false;
    }

    const double sx = start.pose.position.x;
    const double sy = start.pose.position.y;
    size_t best_idx = 0;
    double best_dist = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < last_plan_.poses.size(); ++i) {
      const auto & p = last_plan_.poses[i].pose.position;
      const double d = std::hypot(p.x - sx, p.y - sy);
      if (d < best_dist) {
        best_dist = d;
        best_idx = i;
      }
    }
    if (best_dist > 0.45) {
      return false;
    }

    const double res = std::max(costmap_->getResolution(), 1e-3);
    auto segment_clear = [&](double ax, double ay, double bx, double by, bool skip_start) {
      const double len = std::hypot(bx - ax, by - ay);
      const int steps = std::max(1, static_cast<int>(std::ceil(len / res)));
      for (int k = skip_start ? 1 : 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        unsigned int mx = 0, my = 0;
        if (!costmap_->worldToMap(ax + (bx - ax) * t, ay + (by - ay) * t, mx, my) ||
          isBlocked(mx, my))
        {
          return false;
        }
      }
      return true;
    };

    const auto & anchor = last_plan_.poses[best_idx].pose.position;
    if (!segment_clear(sx, sy, anchor.x, anchor.y, /*skip_start=*/true)) {
      return false;
    }
    for (size_t i = best_idx; i < last_plan_.poses.size(); ++i) {
      const auto & p = last_plan_.poses[i].pose.position;
      unsigned int mx = 0, my = 0;
      if (!costmap_->worldToMap(p.x, p.y, mx, my) || isBlocked(mx, my)) {
        return false;
      }
      if (i + 1 < last_plan_.poses.size()) {
        const auto & q = last_plan_.poses[i + 1].pose.position;
        if (!segment_clear(p.x, p.y, q.x, q.y, /*skip_start=*/true)) {
          return false;
        }
      }
    }

    suffix.header.frame_id = global_frame_;
    suffix.header.stamp = clock_->now();
    suffix.poses.clear();
    suffix.poses.reserve(last_plan_.poses.size() - best_idx + 1);
    if (best_dist > res) {
      geometry_msgs::msg::PoseStamped sp;
      sp.header = suffix.header;
      sp.pose = start.pose;
      suffix.poses.push_back(sp);
    }
    for (size_t i = best_idx; i < last_plan_.poses.size(); ++i) {
      auto ps = last_plan_.poses[i];
      ps.header = suffix.header;
      if (i + 1 == last_plan_.poses.size()) {
        ps.pose.orientation = goal.pose.orientation;
      }
      suffix.poses.push_back(ps);
    }
    remaining_length = computePathLength(suffix);
    return suffix.poses.size() >= 2;
  }

  nav_msgs::msg::Path MyAStarPlanner::createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal){
      nav_msgs::msg::Path path;
      path.header.frame_id = global_frame_;
      path.header.stamp=clock_->now();
      //坐标系检查
      if(start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_){
        RCLCPP_ERROR(logger_, "Start or goal is not in the global frame");
        return path;
      }
      if (!costmap_) {
        RCLCPP_ERROR(logger_, "Global costmap is null");
        return path;
      }
      // 读取共享全局代价地图前加锁，防止与 Costmap2DROS 更新线程并发竞争
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));

      double sx = start.pose.position.x;
      double sy = start.pose.position.y;
      double gx = goal.pose.position.x;
      double gy = goal.pose.position.y;

      // 已经站在终点附近，一格都不用搜
      if(std::hypot(gx-sx,gy-sy)<costmap_->getResolution()){
        geometry_msgs::msg::PoseStamped pose;      // 草稿点
        pose.header = path.header;                 // 时间戳 + 坐标系跟 path 一致
        pose.pose = start.pose;                    // 位置抄起点
        pose.pose.orientation = goal.pose.orientation;   // 朝向改成终点的
        path.poses.push_back(pose);                // 装进数组，此时 size()==1
        return path;                               // 直接出去，不跑 A*
      }
      // 世界坐标 格子索引。worldToMap 第三个参数必须是 unsigned int&
      unsigned int smx = 0, smy = 0, gmx = 0, gmy = 0;
      if (!costmap_->worldToMap(sx, sy, smx, smy)) {
        RCLCPP_ERROR(logger_, "Start is out of the costmap bounds");
        return path;
      }
      // 不修改共享代价地图：若起点因定位抖动/贴墙落入受阻格（253/254），在容差内找最近可行格起搜
      unsigned int search_smx = smx;
      unsigned int search_smy = smy;
      const bool start_was_blocked = isBlocked(smx, smy);
      if (start_was_blocked && !findNearestFreeGoal(smx, smy, search_smx, search_smy)) {
        RCLCPP_WARN(logger_, "Start is blocked and no free cell within tolerance %.2f m", tolerance_);
        return path;
      }

      std::vector<std::pair<unsigned int, unsigned int>> cells;
      bool used_frontier = false;
      const bool goal_in_map = costmap_->worldToMap(gx, gy, gmx, gmy);
      if (!goal_in_map) {
        if (!allow_unknown_) {
          RCLCPP_ERROR(logger_, "Goal is out of the costmap bounds");
          return path;
        }
        RCLCPP_INFO_THROTTLE(
          logger_, *clock_, 2000,
          "Goal (%.2f, %.2f) is outside current map; planning toward best reachable frontier",
          gx, gy);
        cells = searchAstarToFrontier(search_smx, search_smy, gx, gy, /*allow_map_border=*/true);
        used_frontier = !cells.empty();
      } else {
        unsigned int target_gmx = gmx;
        unsigned int target_gmy = gmy;
        if (!findNearestFreeGoal(gmx, gmy, target_gmx, target_gmy)) {
          RCLCPP_WARN(logger_, "Goal is blocked and no free cell within tolerance %.2f m", tolerance_);
          return path;
        }
        cells = searchAstar(search_smx, search_smy, target_gmx, target_gmy);
        // 在线 SLAM 地图尚未闭环时，图内未知目标可能暂时被当前包围盒截断，回退到前沿引导
        if (cells.empty() && allow_unknown_ &&
          costmap_->getCost(target_gmx, target_gmy) == nav2_costmap_2d::NO_INFORMATION)
        {
          cells = searchAstarToFrontier(search_smx, search_smy, gx, gy, /*allow_map_border=*/false);
          used_frontier = !cells.empty();
        }
      }

      if (cells.empty()) {
        RCLCPP_WARN(logger_, "A* failed to find a path");
        return path;
      }
      // 格子序列 Path：每个格子取中心点世界坐标
      path.poses.reserve(cells.size() + (start_was_blocked ? 1 : 0) + (used_frontier ? 1 : 0));
      if (start_was_blocked && (search_smx != smx || search_smy != smy)) {
        geometry_msgs::msg::PoseStamped start_pose;
        start_pose.header = path.header;
        start_pose.pose = start.pose;
        path.poses.push_back(start_pose);
      }
      for (size_t i = 0; i < cells.size(); ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path.header;
        costmap_->mapToWorld(
          cells[i].first, cells[i].second,
          pose.pose.position.x, pose.pose.position.y);
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;  // 中间点朝向先填单位四元数
        if (i + 1 == cells.size() && !used_frontier) {
          pose.pose.orientation = goal.pose.orientation;  // 最后一个点用目标朝向
        }
        path.poses.push_back(pose);
      }
      if (used_frontier && !path.poses.empty()) {
        // 防止 FollowPath 把当前前沿格误判为“已到达真实终点”而提前结束导航：
        // 沿前沿指向真实目标的方向追加一段超过 xy_goal_tolerance 的虚拟引导尾点。
        const auto & frontier_pos = path.poses.back().pose.position;
        const double rem_dx = gx - frontier_pos.x;
        const double rem_dy = gy - frontier_pos.y;
        const double rem_dist = std::hypot(rem_dx, rem_dy);
        if (rem_dist > 0.05) {
          const double ext = std::min(rem_dist, 0.60);
          geometry_msgs::msg::PoseStamped tail;
          tail.header = path.header;
          tail.pose.position.x = frontier_pos.x + (rem_dx / rem_dist) * ext;
          tail.pose.position.y = frontier_pos.y + (rem_dy / rem_dist) * ext;
          tail.pose.position.z = 0.0;
          tail.pose.orientation = goal.pose.orientation;
          path.poses.push_back(tail);
        }
      }

      // 路径滞回防抖：同一目标 1 Hz 重规划时，只要上一周期剩余路径依然无碰撞，
      // 仅当新路径显著更短时才切换（若涉及 >90° 反向绕行切换，要求更严格的收益门槛）。
      if (!used_frontier) {
        nav_msgs::msg::Path old_suffix;
        double old_len = 0.0;
        if (extractValidLastPlanSuffix(start, goal, old_suffix, old_len)) {
          const double new_len = computePathLength(path);
          const bool reversal = isDepartureReversal(old_suffix, path);
          const double threshold = reversal
            ? (reversal_hysteresis_ratio_ * old_len - 0.50)
            : (path_hysteresis_ratio_ * old_len - 0.40);
          if (new_len >= threshold) {
            last_plan_ = old_suffix;
            last_goal_ = goal.pose.position;
            has_last_plan_ = true;
            last_plan_was_frontier_ = false;
            return old_suffix;
          }
          RCLCPP_INFO_THROTTLE(
            logger_, *clock_, 2000,
            "Switching global path (old=%.2fm -> new=%.2fm, reversal=%s)",
            old_len, new_len, reversal ? "true" : "false");
        }
      }

      last_plan_ = path;
      last_goal_ = goal.pose.position;
      has_last_plan_ = !path.poses.empty();
      last_plan_was_frontier_ = used_frontier;
      return path;
  }

  std::vector<std::pair<unsigned int, unsigned int>> MyAStarPlanner::searchAstar(
    unsigned int start_x, unsigned int start_y,
    unsigned int goal_x, unsigned int goal_y){
      const int nx=static_cast<int>(costmap_->getSizeInCellsX());
      const int ny=static_cast<int>(costmap_->getSizeInCellsY());
      const int ns=nx*ny;  // 格子总数，一维数组按下标 y*nx+x 排
      auto idx=[nx](int x, int y){return y*nx+x;};//坐标转索引

      const int start = idx(static_cast<int>(start_x), static_cast<int>(start_y));
      const int goal  = idx(static_cast<int>(goal_x),   static_cast<int>(goal_y));

      std::vector<double> g(ns, std::numeric_limits<double>::infinity());  // 起点到该格的实际代价
      std::vector<int>    parent(ns, -1);  // 回溯用：谁把我更新的
      std::vector<char>   closed(ns, 0);   // 1=已经弹出过，不再扩展

      auto valid = [nx, ny](int x, int y) {
        return x >= 0 && y >= 0 && x < nx && y < ny;
      };
      if (isBlocked(goal_x, goal_y) && start != goal) {
        return {};  // 终点在墙里直接return
      }
      // 仅当起点本身在膨胀/受阻格时，允许在起点极小邻域（2 格内）不改地图直接向外脱困，但不穿 254 墙。
      const bool start_blocked = isBlocked(start_x, start_y);
      auto is_start_escape_cell = [&](int cx, int cy, int x, int y) {
        if (!start_blocked) {
          return false;
        }
        if (std::max(std::abs(x - static_cast<int>(start_x)),
                     std::abs(y - static_cast<int>(start_y))) > 2)
        {
          return false;
        }
        const unsigned char next_cost = costmap_->getCost(
          static_cast<unsigned int>(x), static_cast<unsigned int>(y));
        if (next_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
          (next_cost == nav2_costmap_2d::NO_INFORMATION && !allow_unknown_))
        {
          return false;
        }
        return isBlocked(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy));
      };
      // 八邻域对角距离octile
      auto heuristic = [&](int x, int y) {
        const int dx = std::abs(x - static_cast<int>(goal_x));
        const int dy = std::abs(y - static_cast<int>(goal_y));
        return (std::sqrt(2.0) - 1.0) * std::min(dx, dy) + std::max(dx, dy);
      };
      // 四直 + 四斜
      const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
      const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
      const double step[8] = {1, 1, 1, 1, std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0), std::sqrt(2.0)};

      // pair.first = f = g+h，pair.second = 格子下标
      std::priority_queue<std::pair<double, int>,
                          std::vector<std::pair<double, int>>,
                          std::greater<std::pair<double, int>>> open;
      g[start] = 0.0;
      open.push({heuristic(static_cast<int>(start_x), static_cast<int>(start_y)), start});

      while (!open.empty()) {
        const int cur = open.top().second;
        open.pop();
        if (closed[cur]) continue;  // 同一格可能入堆多次，只处理第一次弹出
        closed[cur] = 1;
        if (cur == goal) break;     // 终点第一次弹出时路径已最优

        const int cx = cur % nx;
        const int cy = cur / nx;
        for (int k = 0; k < 8; ++k) {
          const int x = cx + dx[k];
          const int y = cy + dy[k];
          if (!valid(x, y)) continue;
          const bool next_blocked = isBlocked(static_cast<unsigned int>(x), static_cast<unsigned int>(y));
          if (next_blocked && !is_start_escape_cell(cx, cy, x, y)) continue;
          // 斜走时两侧直邻有墙就剪掉，避免穿墙角（起点正在膨胀格脱困时只拦截 254 真实墙）
          if (dx[k] && dy[k]) {
            const bool side1_blocked = isBlocked(static_cast<unsigned int>(cx + dx[k]), static_cast<unsigned int>(cy));
            const bool side2_blocked = isBlocked(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy + dy[k]));
            if (cur != start && (side1_blocked || side2_blocked)) continue;
            if (cur == start &&
              (costmap_->getCost(static_cast<unsigned int>(cx + dx[k]), static_cast<unsigned int>(cy)) ==
                nav2_costmap_2d::LETHAL_OBSTACLE ||
               costmap_->getCost(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy + dy[k])) ==
                nav2_costmap_2d::LETHAL_OBSTACLE))
            {
              continue;
            }
          }
          const int nxt = idx(x, y);
          if (closed[nxt]) continue;
          // 步长 + 归一化代价值；未知格 (255) 单独给轻度惩罚，避免比贴墙 (252) 更贵
          const unsigned char cell_cost = costmap_->getCost(
            static_cast<unsigned int>(x), static_cast<unsigned int>(y));
          const double cost_penalty = (cell_cost == nav2_costmap_2d::NO_INFORMATION)
            ? 0.25
            : static_cast<double>(cell_cost) / static_cast<double>(lethal_cost_);
          const double tent = g[cur] + step[k] + cost_penalty;
          if (tent >= g[nxt]) continue;  // 没有更优，丢掉
          g[nxt] = tent;
          parent[nxt] = cur;
          open.push({tent + heuristic(x, y), nxt});
        }
      }

      if (parent[goal] < 0 && start != goal) return {};  // 终点从未被更新过

      // 从终点顺着 parent 走回起点，再反转成正序
      std::vector<std::pair<unsigned int, unsigned int>> cells;
      for (int p = goal; p >= 0; p = parent[p]) {
        cells.emplace_back(p % nx, p / nx);
        if (p == start) break;
      }
      if (cells.empty() || cells.back() != std::make_pair(start_x, start_y)) return {};
      std::reverse(cells.begin(), cells.end());
      return cells;
  }
}



PLUGINLIB_EXPORT_CLASS(my_nav2_planner::MyAStarPlanner, nav2_core::GlobalPlanner)
