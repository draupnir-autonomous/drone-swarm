/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2024-03-01 15:10:53
 * @LastEditTime: 2024-03-01 17:18:07
 * @Description:
 * @
 * @Copyright (c) 2024 by ning-zelin, All Rights Reserved.
 */
#include "pointcloud_topo/parallel_bubble_astar.h"

void ParallelBubbleAstar::init(ros::NodeHandle &nh, const LIOInterface::Ptr &lidar_map) {
  nh.param("bubble_astar/resolution_astar", resolution_, 0.1);
  nh.param("bubble_astar/lambda_heu", lambda_heu_, 1.0);
  nh.param("bubble_astar/allocate_num", allocate_num_, -1);
  nh.param("bubble_astar/safe_distance", safe_distance_, -1.0);
  nh.param("bubble_astar/debug", debug_, false);
  tie_breaker_ = 1.0 + 1.0 / 1000;
  this->lidar_map_interface_ = lidar_map;
  origin_ = lidar_map->lp_->global_map_min_boundary_;
  this->inv_resolution_ = 1.0 / resolution_;
  // frontier_manager_ = frontier_manager_;
}

bool ParallelBubbleAstar::isNodeSafe(Node::Ptr node, const Eigen::Vector3f &bbox_min, const Eigen::Vector3f &bbox_max,
                                     unordered_set<Eigen::Vector3i, v3i_hash> &safe_set, unordered_set<Eigen::Vector3i, v3i_hash> &danger_set) {

  if (!lidar_map_interface_->IsInMap(node->position))
    return false;

  if (node->position.x() < bbox_min.x() || node->position.y() < bbox_min.y() || node->position.z() < bbox_min.z() ||
      node->position.x() > bbox_max.x() || node->position.y() > bbox_max.y() || node->position.z() > bbox_max.z())
    return false;
  Eigen::Vector3i idx;
  posToIndex(node->position, idx);
  if (safe_set.count(idx))
    return true;
  if (danger_set.count(idx))
    return false;

  double radius = lidar_map_interface_->getDisToOcc(node->position) - safe_distance_ - 1e-1;

  if (radius > 0) {
    int width = (int)((radius * 0.57737) * inv_resolution_) - 1;
    width = min(0, width);
    for (int i = -width; i <= width; i++) {
      for (int j = -width; j <= width; j++) {
        for (int k = -width; k <= width; k++) {
          Eigen::Vector3i idx_tmp = idx + Eigen::Vector3i(i, j, k);
          safe_set.insert(idx_tmp);
        }
      }
    }
    return true;
  }
  danger_set.insert(idx);
  return false;
}

int ParallelBubbleAstar::search(const Eigen::Vector3f &start, const Eigen::Vector3f &goal, vector<Eigen::Vector3f> &path, double timeout,
                                bool best_result, bool only_raycast, const Eigen::Vector3f &bbox_min, const Eigen::Vector3f &bbox_max) {
  // Porting ROS2 (10 dicembre 2026): l'A* e' in Ricerca, qui in una fetta sola di `timeout` s.
  Ricerca r(*this, start, goal, best_result, only_raycast, bbox_min, bbox_max);
  int esito = r.esito() == IN_CORSO ? r.continua(timeout) : r.esito();
  path.swap(r.path);
  return esito == IN_CORSO ? TIME_OUT : esito;
}

ParallelBubbleAstar::Ricerca::Ricerca(ParallelBubbleAstar &astar, const Eigen::Vector3f &start, const Eigen::Vector3f &goal,
                                      bool best_result, bool only_raycast, const Eigen::Vector3f &bbox_min,
                                      const Eigen::Vector3f &bbox_max)
    : a_(astar), goal_(goal), bbox_min_(bbox_min), bbox_max_(bbox_max), best_result_(best_result) {
  // step 1 one-shot
  goal_r_ = min(1.5, a_.lidar_map_interface_->getDisToOcc(goal) - a_.safe_distance_ - 1e-3);
  if (goal_r_ <= 1e-2) {
    esito_ = NO_PATH;
    return;
  }
  double len = (goal - start).norm();
  Eigen::Vector3f dir = (goal - start).normalized();
  Eigen::Vector3f curr_pos = start;
  vector<Eigen::Vector3f> path_tmp;
  path_tmp.push_back(curr_pos);
  while (true) {
    double step;
    step = min(1.5, a_.lidar_map_interface_->getDisToOcc(curr_pos) - a_.safe_distance_ - 1e-3);
    if (step <= 1e-2)
      break;
    if (step + goal_r_ > (goal - curr_pos).norm()) {
      path.swap(path_tmp);
      path.push_back((goal + curr_pos) / 2.0);
      path.push_back(goal);
      // ROS_INFO("one shot! reach goal");
      esito_ = REACH_END;
      return;
    } else {
      curr_pos += step * dir;
      path_tmp.push_back(curr_pos);
    }
    len -= step;
    if (len < 0) {
      ROS_ERROR("one shot has bug");
      exit(0);
    }
  }
  if (only_raycast) {
    esito_ = NO_PATH;
    return;
  }
  // ROS_INFO("one shot fail");
  safe_set_.reserve(1000);
  danger_set_.reserve(1000);
  close_set_.reserve(1000);
  open_set_map_.reserve(1000);
  Node::Ptr curr_node = std::make_shared<Node>();
  Node::Ptr end_node = std::make_shared<Node>();
  curr_node->parent = nullptr;
  curr_node->position = start;
  end_node->position = goal;
  if (!a_.isNodeSafe(curr_node, bbox_min_, bbox_max_, safe_set_, danger_set_)) {
    // ROS_ERROR("ParallelBubbleAstar: unsafe start point");
    esito_ = START_FAIL;
    return;
  }
  if (!a_.isNodeSafe(end_node, bbox_min_, bbox_max_, safe_set_, danger_set_)) {
    // ROS_ERROR("ParallelBubbleAstar: unsafe end point");
    esito_ = END_FAIL;
    return;
  }
  curr_node->g_score = 0.0;
  if (!best_result_)
    curr_node->f_score = a_.lambda_heu_ * heu(start);
  else
    curr_node->f_score = heu(start);

  open_set_.push(curr_node);
  Eigen::Vector3i curr_idx;
  a_.posToIndex(curr_node->position, curr_idx);
  open_set_map_.insert(make_pair(curr_idx, curr_node));
}

double ParallelBubbleAstar::Ricerca::heu(const Eigen::Vector3f &x) const {
  if (best_result_) {
    return a_.tie_breaker_ * (x - goal_).norm() * 0.9;
  }
  double dx = fabs(x(0) - goal_(0));
  double dy = fabs(x(1) - goal_(1));
  double dz = fabs(x(2) - goal_(2));
  return a_.tie_breaker_ * (dx + dy + dz);
}

int ParallelBubbleAstar::Ricerca::continua(double tempo) {
  if (esito_ != IN_CORSO)
    return esito_;
  const double res = a_.resolution_;
  const Eigen::Vector3f step_lis[6] = {Eigen::Vector3f(res, 0, 0), Eigen::Vector3f(-res, 0, 0), Eigen::Vector3f(0, res, 0),
                                       Eigen::Vector3f(0, -res, 0), Eigen::Vector3f(0, 0, res), Eigen::Vector3f(0, 0, -res)};
  const auto t1 = ros::WallTime::now();
  Eigen::Vector3i curr_idx;
  while (!open_set_.empty()) {
    auto curr_node = open_set_.top();
    double curr_radius = a_.lidar_map_interface_->getDisToOcc(curr_node->position) - a_.safe_distance_;
    if (curr_radius + goal_r_ > (curr_node->position - goal_).norm()) {   // arrivo
      Node::Ptr n = curr_node;
      while (n->parent != nullptr) {
        path.push_back(n->position);
        n = n->parent;
      }
      path.push_back(n->position);
      std::reverse(path.begin(), path.end());
      path.push_back(goal_);
      bool safe = a_.collisionCheck_shortenPath(path);
      if (!safe) {
        // ROS_ERROR("path just found not safe");
        return esito_ = NO_PATH;
      }
      return esito_ = REACH_END;
    }
    // Porting ROS2: limite sul tempo di CALCOLO (vedi ros::WallTime in ros_compat.hpp); finita la
    // fetta l'A* resta com'e', e continua() lo riprende da qui.
    if ((ros::WallTime::now() - t1).toSec() > tempo) {
      // ROS_ERROR("ParallelBubbleAstar: TIME_OUT");
      return IN_CORSO;
    }
    open_set_.pop();
    a_.posToIndex(curr_node->position, curr_idx);
    open_set_map_.erase(curr_idx);
    close_set_.insert(curr_idx);
    Eigen::Vector3f nbr_pos;
    for (auto &step : step_lis) {
      nbr_pos = curr_node->position + step;
      Eigen::Vector3i nbr_idx;
      a_.posToIndex(nbr_pos, nbr_idx);
      a_.IndexToPos(nbr_pos, nbr_idx);

      if (close_set_.find(nbr_idx) != close_set_.end())
        continue;
      auto nei_node = std::make_shared<Node>();
      nei_node->position = nbr_pos;

      if (!a_.isNodeSafe(nei_node, bbox_min_, bbox_max_, safe_set_, danger_set_))
        continue;
      nei_node->parent = curr_node;
      double tmp_g_score = step.norm() + curr_node->g_score;
      auto node_iter = open_set_map_.find(nbr_idx);
      if (node_iter == open_set_map_.end()) {
        nei_node->g_score = tmp_g_score;
        if (!best_result_)
          nei_node->f_score = a_.lambda_heu_ * heu(nbr_pos) + tmp_g_score;
        else
          nei_node->f_score = heu(nbr_pos) + tmp_g_score;

        open_set_map_.insert(make_pair(nbr_idx, nei_node));
        open_set_.push(nei_node);
      } else if (tmp_g_score < node_iter->second->g_score) {
        nei_node = node_iter->second;
      } else {
        continue;
      }
    }
  }
  // ROS_INFO("all space searched");
  return esito_ = NO_PATH;
}

void ParallelBubbleAstar::reset() {
  unordered_set<Eigen::Vector3i, v3i_hash>().swap(safe_node);
  unordered_set<Eigen::Vector3i, v3i_hash>().swap(dangerous_node);
}

void ParallelBubbleAstar::posToIndex(const Eigen::Vector3f &pt, Eigen::Vector3i &idx) {
  idx = ((pt - origin_) * inv_resolution_).array().floor().cast<int>();
}

void ParallelBubbleAstar::IndexToPos(Eigen::Vector3f &pt, Eigen::Vector3i &idx) {
  pt = ((idx.cast<float>() + Eigen::Vector3f(0.5, 0.5, 0.5)) * resolution_ + origin_);
}

bool ParallelBubbleAstar::collisionCheck_shortenPath(vector<Eigen::Vector3f> &path) {
  // if (path.size() < 2)
  //   return false;
  // vector<Eigen::Vector3f> path_shorten;
  // std::vector<double> raduis_lis;
  // for (int i = 0; i < path.size(); i++) {
  //   double dis = lidar_map_interface_->getDisToOcc(path[i]) - safe_distance_;
  //   raduis_lis.push_back(dis);
  //   if (raduis_lis.back() < 1e-3) {
  //     return false;
  //   }
  // }
  // vector<int> path_shorten_idx;
  // path_shorten_idx.push_back(0);
  // for (int i = 1; i < path.size() - 1; i++) {
  //   Eigen::Vector3f back_node = path[path_shorten_idx.back()];
  //   Eigen::Vector3f cur = path[i];
  //   Eigen::Vector3f next = path[i + 1];
  //   bool cur_connect = (cur - back_node).norm() < raduis_lis[i] + raduis_lis[path_shorten_idx.back()];
  //   bool next_connect = ((next - back_node).norm() < raduis_lis[i + 1] + raduis_lis[path_shorten_idx.back()]);
  //   if (cur_connect && next_connect)
  //     continue;
  //   else if (cur_connect && !next_connect) {
  //     path_shorten_idx.push_back(i);
  //   } else if (!cur_connect) {
  //     return false;
  //   }
  // }
  // path_shorten_idx.push_back(path.size() - 1);

  // for (int i = 0; i < path_shorten_idx.size() ; i++) {
  //   path_shorten.push_back(path[path_shorten_idx[i]]);
  // }
  // path.swap(path_shorten);
  // return true;
  if (path.size() < 2)
    return false;
  std::vector<Eigen::Vector3f> path_shorten;
  std::vector<double> raduis_lis;
  for (int i = 0; i < path.size(); i++) {
    double dis = min(2.0, lidar_map_interface_->getDisToOcc(path[i]) - safe_distance_);
    raduis_lis.push_back(dis);
    if (raduis_lis.back() < 1e-3) {
      return false;
    }
  }

  std::deque<int> indices;
  indices.push_front(path.size() - 1); // goal
  for (int i = path.size() - 1; i > 0; i--) {
    double i_raduis = raduis_lis[i];
    bool connected = false;
    for (int j = 0; j < i; j++) {
      double j_raduis = raduis_lis[j];
      double distance = (path[i] - path[j]).norm();
      if (i_raduis + j_raduis + 1e-3 > distance) {
        indices.push_front(j);
        connected = true;
        i = j + 1;
        break;
      }
    }
    if (!connected) {
      return false;
    }
  }
  for (auto &idx : indices) {
    path_shorten.emplace_back(path[idx]);
  }
  path.swap(path_shorten);
  return true;
}

void ParallelBubbleAstar::calculatePathCost(const vector<Eigen::Vector3f> &path, double &cost) {
  cost = 0;
  for (int i = 0; i < path.size() - 1; i++) {
    cost += (path[i + 1] - path[i]).norm();
  }
}
