/**
 * @file action_names.hpp
 * @brief 全项目 action 名常量（常量配置层，自动生成）。
 * @details 所属包：`robot_utils`；所在层次：常量配置层。
 *
 * 这里是 action 名的唯一来源：`rclcpp_action::create_server` /
 * `rclcpp_action::create_client` 应引用本文件常量，不再手写
 * `"/mission/navigate_sequence"` 这类字面量（由 `tools/check_conventions.py` 把关）。
 *
 * 生成方式：`python3 tools/gen_names.py`，真源是 `config/names.yaml`，**勿手改本文件**。
 */

#pragma once

namespace robot_utils::actions
{

  // ---------------- mission ----------------
  constexpr const char *kMissionNavigateSequence = "/mission/navigate_sequence";  // 多目标导航 action（NavigateSequence）

}  // namespace robot_utils::actions
