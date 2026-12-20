#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
bool same_plate_geometry(const cv::Rect & lhs, const cv::Rect & rhs)
{
  if (lhs.area() <= 0 || rhs.area() <= 0) {
    return false;
  }
  const double intersection = static_cast<double>((lhs & rhs).area());
  const double union_area = static_cast<double>(lhs.area() + rhs.area()) - intersection;
  if (union_area > 0.0 && intersection / union_area >= 0.45) {
    return true;
  }

  // During a fast gimbal correction a 40 px-wide armor can move 15--40 px
  // between camera frames. IoU then falls below 0.45 even though size and
  // trajectory still identify the same physical plate. Accept that motion
  // only when the two boxes remain similarly sized and within one box
  // diagonal; this path is used solely to survive a detector class flicker.
  const double smaller_area = static_cast<double>(std::min(lhs.area(), rhs.area()));
  const double larger_area = static_cast<double>(std::max(lhs.area(), rhs.area()));
  if (smaller_area / larger_area < 0.55) {
    return false;
  }
  const cv::Point2d lhs_center(
    lhs.x + lhs.width * 0.5, lhs.y + lhs.height * 0.5);
  const cv::Point2d rhs_center(
    rhs.x + rhs.width * 0.5, rhs.y + rhs.height * 0.5);
  const double max_diagonal = std::max(
    std::hypot(static_cast<double>(lhs.width), static_cast<double>(lhs.height)),
    std::hypot(static_cast<double>(rhs.width), static_cast<double>(rhs.height)));
  return cv::norm(lhs_center - rhs_center) <= 1.25 * max_diagonal;
}
}  // namespace

Tracker::Tracker(
  const std::string & config_path, Solver & solver, TrackingFrame tracking_frame)
: solver_{solver},
  tracking_frame_(tracking_frame),
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now())
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  outpost_config_.fixed_omega_rad_s = yaml["outpost_fixed_omega_rad_s"].as<double>();
  outpost_config_.direction_window_frames = yaml["outpost_direction_window_frames"].as<int>();
  outpost_config_.direction_compare_interval = yaml["outpost_direction_compare_interval"].as<int>();
  outpost_config_.stable_angle_threshold_rad = yaml["outpost_stable_angle_threshold_rad"].as<double>();
  outpost_config_.jump_angle_threshold_rad = yaml["outpost_jump_angle_threshold_rad"].as<double>();
  outpost_config_.min_valid_votes = yaml["outpost_min_valid_votes"].as<int>();
  outpost_config_.winner_ratio = yaml["outpost_winner_ratio"].as<double>();
  outpost_config_.max_abs_height_offset_m = yaml["outpost_max_abs_height_offset_m"].as<double>();
  outpost_config_.validate();
  normal_temp_lost_count_ = max_temp_lost_count_;
  keep_last_id_area_ratio_ =
    yaml["tracker_keep_last_id_area_ratio"].IsDefined()
      ? yaml["tracker_keep_last_id_area_ratio"].as<double>()
      : 0.90;
  keep_last_score_margin_rad_ =
    yaml["tracker_keep_last_score_margin_rad"].IsDefined()
      ? yaml["tracker_keep_last_score_margin_rad"].as<double>()
      : 0.18;
  keep_last_distance_margin_m_ =
    yaml["tracker_keep_last_distance_margin_m"].IsDefined()
      ? yaml["tracker_keep_last_distance_margin_m"].as<double>()
      : 0.15;
  target_switch_hold_margin_rad_ =
    yaml["target_switch_hold_margin_rad"].IsDefined()
      ? yaml["target_switch_hold_margin_rad"].as<double>()
      : 0.18;
  target_switch_confirm_frames_ =
    yaml["target_switch_confirm_frames"].IsDefined()
      ? yaml["target_switch_confirm_frames"].as<int>()
      : 2;
  // EKF 过程噪声(越大越信量测);缺省保持历史硬编码值 4/8/0.4
  ekf_process_noise_xy_ =
    yaml["ekf_process_noise_xy"].IsDefined() ? yaml["ekf_process_noise_xy"].as<double>() : 4.0;
  ekf_process_noise_yaw_ =
    yaml["ekf_process_noise_yaw"].IsDefined() ? yaml["ekf_process_noise_yaw"].as<double>() : 8.0;
  ekf_process_noise_z_ =
    yaml["ekf_process_noise_z"].IsDefined() ? yaml["ekf_process_noise_z"].as<double>() : 0.4;
  distance_noise_k_ =
    yaml["observation_distance_noise_k"].IsDefined()
      ? yaml["observation_distance_noise_k"].as<double>()
      : 0.0125;
  pnp_noise_k_ =
    yaml["observation_pnp_noise_k"].IsDefined()
      ? yaml["observation_pnp_noise_k"].as<double>()
      : 2.0;
  divergence_confirm_frames_ = yaml["tracker_divergence_confirm_frames"].IsDefined()
                                 ? std::max(1, yaml["tracker_divergence_confirm_frames"].as<int>())
                                 : 3;
  // 关联模式配置(清单 6.2/6.3):默认 score 保持既有打分关联行为
  association_mode_ =
    yaml["tracker_association_mode"].IsDefined()
      ? yaml["tracker_association_mode"].as<std::string>()
      : "score";
  if (association_mode_ != "score" && association_mode_ != "mahalanobis") {
    tools::logger()->warn(
      "[Tracker] unknown tracker_association_mode '{}', fallback to 'score'", association_mode_);
    association_mode_ = "score";
  }
  assoc_gate_chi2_ =
    yaml["tracker_assoc_gate_chi2"].IsDefined()
      ? yaml["tracker_assoc_gate_chi2"].as<double>()
      : 13.277;  // 4 自由度 99% 卡方
}

std::string Tracker::state() const { return state_; }

const Tracker::DebugSelectionInfo & Tracker::last_selection_info() const
{
  return last_selection_info_;
}

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color,
  double gimbal_dpsi_rad, const Eigen::Matrix3d & gimbal_dR)
{
  last_selection_info_ = {};
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // 过滤掉非我方装甲板
  if (use_enemy_color) {
    armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });
  }

  // 过滤前哨站顶部装甲板
  // armors.remove_if([this](const auto_aim::Armor & a) {
  //   return a.name == ArmorName::outpost &&
  //          solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
  //            solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  // });

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    const cv::Point2f img_center_norm(0.5F, 0.5F);
    auto distance_1 = cv::norm(a.center_norm - img_center_norm);
    auto distance_2 = cv::norm(b.center_norm - img_center_norm);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t, gimbal_dpsi_rad, gimbal_dR);
  }

  state_machine(found);

  // 发散检测:连续 divergence_confirm_frames_ 帧越界才重置。单帧越界多发于
  // 猛推/急停时 PnP 姿态摆动(实测 2026-09-13 trace 776.29:pnp_valid=0 且
  // radius 越界 → 立即重置 → 红框跳到检测框、速度清零后前冲)。
  if (state_ != "lost" && target_.diverged()) {
    divergence_count_++;
    if (divergence_count_ >= divergence_confirm_frames_) {
      tools::logger()->debug("[Tracker] Target diverged for {} frames!", divergence_count_);
      state_ = "lost";
      divergence_count_ = 0;
      return {};
    }
  } else {
    divergence_count_ = 0;
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  const auto assign_target =
    [&](const Armor & armor, double radius, int armor_num, const Eigen::VectorXd & P0_dig) {
      target_ = Target(
        armor, t, radius, armor_num, P0_dig, outpost_config_, target_switch_hold_margin_rad_,
        target_switch_confirm_frames_, ekf_process_noise_xy_, ekf_process_noise_yaw_,
        ekf_process_noise_z_, tracking_frame_);
      target_.set_distance_noise_k(distance_noise_k_);
      target_.set_pnp_noise_k(pnp_noise_k_);
      // 重建接力:上一滤波器 0.5s 内收敛过的高度优先于首帧原始 PnP z
      // 高度是缓变量:归中/扫描后重锁普遍超出任何短窗,种子过期后 z 只能
      // 从单帧 PnP(±0.1m 噪声)收敛,q_z=0.001 下收敛要数秒,红框竖直爬行
      // (22:16 台架 |dy| p90 40px)。60s 窗口等效"长期保留上次收敛高度"——
      // 它永远优于单帧噪声;epoch/generation 变化时 tracker 重建自然会换世界系
      if (seeded_height_ && t - seeded_height_time_ <= std::chrono::milliseconds(60000)) {
        target_.seed_height(*seeded_height_);
      }
      last_selection_info_.confirmed_armor_id = target_.last_id;
      last_selection_info_.area_ratio = 1.0;
      last_selection_info_.score = 0.0;
      last_selection_info_.keep_last_id = false;
      last_selection_info_.selected_observation_available = true;
      last_selection_info_.selected_observation_armor_id = target_.last_id;
      last_selection_info_.selected_observation_pnp_valid = armor.pnp_valid;
      last_selection_info_.selected_observation_pnp_error = armor.pnp_reprojection_error;
      last_selection_info_.selected_observation_world_x = armor.xyz_in_world.x();
      last_selection_info_.selected_observation_world_y = armor.xyz_in_world.y();
      last_selection_info_.selected_observation_world_z = armor.xyz_in_world.z();
      last_selection_info_.selected_observation_used_bbox_fallback = armor.pnp_used_bbox_fallback;
      last_observation_box_ = armor.box;
      has_last_observation_box_ = true;
    };

  for (auto & armor : armors) {
    if (!solver_.solve(armor)) {
      continue;
    }
    const double solved_distance = armor.xyz_in_gimbal.norm();
    if (!(solved_distance > 0.0 && solved_distance < 10.0)) {
      continue;
    }

    // 根据兵种优化初始化参数
    auto is_balance = (armor.type == ArmorType::big) &&
                      (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                       armor.name == ArmorName::five);

    if (is_balance) {
      Eigen::VectorXd P0_dig{{1, 4, 1, 4, 0.01, 4, 0.4, 4.0, 1, 1, 1}};
      assign_target(armor, 0.2, 2, P0_dig);
    }

    else if (armor.name == ArmorName::outpost) {
      Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0.1, 0.1}};
      assign_target(armor, 0.2765, 3, P0_dig);
    }

    else if (armor.name == ArmorName::base) {
      Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
      assign_target(armor, 0.3205, 3, P0_dig);
    }

    else {
      Eigen::VectorXd P0_dig{{1, 4, 1, 4, 0.01, 4, 0.4, 4.0, 1, 1, 1}};
      assign_target(armor, 0.2, 4, P0_dig);
    }

    return true;
  }

  return false;
}

bool Tracker::update_target(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, double gimbal_dpsi_rad,
  const Eigen::Matrix3d & gimbal_dR)
{
  target_.predict(t, gimbal_dpsi_rad, gimbal_dR);

  struct Candidate
  {
    Armor * armor = nullptr;
    Target::MatchResult match;
    Target::MahalanobisMatchResult mahalanobis;  // 仅 mahalanobis 模式填充
    double area = 0.0;
  };

  const bool mahalanobis_mode = association_mode_ == "mahalanobis";

  std::vector<Candidate> candidates;
  candidates.reserve(armors.size());
  double max_area = 0.0;
  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) {
      // RM4PT's number class can flicker frame-to-frame even while the box is
      // locked to the same physical plate. Preserve the established target
      // model only for a geometrically consistent observation; a spatially
      // new detection must still go through normal target acquisition.
      if (!has_last_observation_box_ || !same_plate_geometry(armor.box, last_observation_box_)) {
        continue;
      }
      armor.name = target_.name;
      armor.type = target_.armor_type;
    }
    if (!solver_.solve(armor)) {
      continue;
    }
    const double solved_distance = armor.xyz_in_gimbal.norm();
    if (!(solved_distance > 0.0 && solved_distance < 10.0)) {
      continue;
    }

    const auto area = static_cast<double>(std::max(0, armor.box.area()));
    Candidate candidate;
    candidate.armor = &armor;
    candidate.match = target_.preview_match(armor);
    if (mahalanobis_mode) {
      candidate.mahalanobis = target_.preview_match_mahalanobis(armor, assoc_gate_chi2_);
    }
    candidate.area = area;
    candidates.push_back(candidate);
    max_area = std::max(max_area, area);
  }

  if (candidates.empty()) {
    return false;
  }

  const auto fill_selection_info = [this, max_area](const Candidate & selected, bool keep_last_id) {
    last_selection_info_.confirmed_armor_id = target_.last_id;
    last_selection_info_.area_ratio = max_area > 0.0 ? selected.area / max_area : 0.0;
    last_selection_info_.score = selected.match.best_score;
    last_selection_info_.keep_last_id = keep_last_id;
    last_selection_info_.selected_observation_available = true;
    last_selection_info_.selected_observation_armor_id = target_.last_id;
    last_selection_info_.selected_observation_pnp_valid = selected.armor->pnp_valid;
    last_selection_info_.selected_observation_pnp_error = selected.armor->pnp_reprojection_error;
    last_selection_info_.selected_observation_world_x = selected.armor->xyz_in_world.x();
    last_selection_info_.selected_observation_world_y = selected.armor->xyz_in_world.y();
    last_selection_info_.selected_observation_world_z = selected.armor->xyz_in_world.z();
    last_selection_info_.selected_observation_used_bbox_fallback =
      selected.armor->pnp_used_bbox_fallback;
  };

  if (mahalanobis_mode) {
    // 清单 6.3 + 清单 6.4/6.6:同帧同 ID 多板序贯更新。
    // 1) 关联:对帧先验(predict 之后、update 之前)统一计算每块板的最佳槽位与
    //    d²,保证同槽位冲突仲裁时各板的 d² 可比;全部超 gate 一律拒绝,
    //    不得无脑取最小(否则坏 PnP 野值会把 EKF 带偏)。
    // 2) 同槽位仲裁:一帧内同一槽位只接受 d² 最小的一块(防重复计数),
    //    d² 相当(≤1e-6)时取面积大者,与既有单板选择规则一致。
    // 3) 序贯更新:胜者按候选顺序依次 target_.update(每次 update 的先验为
    //    上一次的后验,即 x_pri = x_post,天然序贯)。
    std::map<int, const Candidate *> slot_winners;
    const Candidate * min_d2 = &candidates.front();
    for (const auto & candidate : candidates) {
      if (candidate.mahalanobis.best_d2 < min_d2->mahalanobis.best_d2) {
        min_d2 = &candidate;
      }
      if (!candidate.mahalanobis.gate_passed) {
        continue;
      }
      const auto emplace_result = slot_winners.emplace(candidate.mahalanobis.best_id, &candidate);
      if (emplace_result.second) {
        continue;
      }
      const Candidate & incumbent = *emplace_result.first->second;
      const bool better =
        candidate.mahalanobis.best_d2 + 1e-6 < incumbent.mahalanobis.best_d2 ||
        (std::abs(candidate.mahalanobis.best_d2 - incumbent.mahalanobis.best_d2) <= 1e-6 &&
         candidate.area > incumbent.area);
      if (better) {
        emplace_result.first->second = &candidate;
      }
    }

    // 调试输出:无论是否通过 gate 都给出最小 d²(Task 5 数据源)
    last_selection_info_.assoc_d2 = min_d2->mahalanobis.best_d2;
    last_selection_info_.assoc_gate_pass = !slot_winners.empty();

    if (slot_winners.empty()) {
      // 关联失败:走既有 temp_lost 计数(state_machine)
      tools::logger()->debug(
        "[Tracker] Mahalanobis gate rejected all candidates (min d2={:.3f} > gate {:.3f})",
        min_d2->mahalanobis.best_d2, assoc_gate_chi2_);
      last_selection_info_.n_rejected_armors = static_cast<int>(candidates.size());
      return false;
    }

    // 按候选顺序序贯更新各槽位胜者；主观测板稳定选用面积最大的板（并保留
    // keep_last_id_area_ratio_ 迟滞），避免双板 45° 同框时 target_.last_id
    // 被检测列表顺序每帧改写、导致非小陀螺观测门控互相拒收。
    const int prev_last_id = target_.last_id;
    const Candidate * largest_winner = nullptr;
    const Candidate * prev_winner = nullptr;
    int n_updated = 0;
    for (const auto & candidate : candidates) {
      const auto winner = slot_winners.find(candidate.mahalanobis.best_id);
      if (winner == slot_winners.end() || winner->second != &candidate) {
        continue;
      }
      target_.update(*candidate.armor, candidate.mahalanobis.best_id);
      if (largest_winner == nullptr || candidate.area > largest_winner->area) {
        largest_winner = &candidate;
      }
      if (candidate.mahalanobis.best_id == prev_last_id) {
        prev_winner = &candidate;
      }
      n_updated++;
    }
    const Candidate * primary_candidate = largest_winner;
    bool kept_prev = false;
    if (
      prev_winner != nullptr && largest_winner != nullptr &&
      prev_winner != largest_winner && largest_winner->area > 0.0 &&
      prev_winner->area >= keep_last_id_area_ratio_ * largest_winner->area)
    {
      primary_candidate = prev_winner;
      kept_prev = true;
    }
    if (primary_candidate != nullptr) {
      target_.last_id = primary_candidate->mahalanobis.best_id;
      last_observation_box_ = primary_candidate->armor->box;
      has_last_observation_box_ = true;
      fill_selection_info(*primary_candidate, kept_prev);
    }
    last_selection_info_.n_updated_armors = n_updated;
    last_selection_info_.n_rejected_armors = static_cast<int>(candidates.size()) - n_updated;
    seeded_height_ = target_.ekf_x()[4];
    seeded_height_time_ = t;
    return true;
  }

  const auto better_candidate = [](const Candidate & lhs, const Candidate & rhs) {
    const auto score_eps = 1e-6;
    if (lhs.match.best_score + score_eps < rhs.match.best_score) {
      return true;
    }
    if (rhs.match.best_score + score_eps < lhs.match.best_score) {
      return false;
    }
    if (lhs.match.best_distance_error + score_eps < rhs.match.best_distance_error) {
      return true;
    }
    if (rhs.match.best_distance_error + score_eps < lhs.match.best_distance_error) {
      return false;
    }
    return lhs.area > rhs.area;
  };

  Candidate * best_overall = nullptr;
  Candidate * last_id_candidate = nullptr;
  for (auto & candidate : candidates) {
    if (best_overall == nullptr || better_candidate(candidate, *best_overall)) {
      best_overall = &candidate;
    }
    if (candidate.match.best_id != target_.last_id) {
      continue;
    }
    if (last_id_candidate == nullptr || better_candidate(candidate, *last_id_candidate)) {
      last_id_candidate = &candidate;
    }
  }

  Candidate * selected = best_overall;
  bool keep_last_id = false;
  if (best_overall != nullptr && last_id_candidate != nullptr && max_area > 0.0) {
    const double area_ratio = last_id_candidate->area / max_area;
    const bool keep_last_id_candidate =
      area_ratio >= keep_last_id_area_ratio_ &&
      last_id_candidate->match.best_score <=
        best_overall->match.best_score + keep_last_score_margin_rad_ &&
      last_id_candidate->match.best_distance_error <=
        best_overall->match.best_distance_error + keep_last_distance_margin_m_;
    if (keep_last_id_candidate) {
      selected = last_id_candidate;
      keep_last_id = true;
    }
  }

  if (selected == nullptr || selected->armor == nullptr) {
    return false;
  }

  // score 模式保持升级前行为:每帧只选中一块板、update 一次(清单 6.4)
  last_selection_info_.n_updated_armors = 1;
  last_selection_info_.n_rejected_armors = static_cast<int>(candidates.size()) - 1;
  target_.update(*selected->armor);
  last_observation_box_ = selected->armor->box;
  has_last_observation_box_ = true;
  fill_selection_info(*selected, keep_last_id);
  seeded_height_ = target_.ekf_x()[4];
  seeded_height_time_ = t;
  return true;
}

}  // namespace auto_aim
