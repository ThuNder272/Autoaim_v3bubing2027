// sf2_ec_probe: EC 执行特性台架探针(自瞄优化第 0 步工具)。
//
// 用途:量化云台 yaw/pitch 的启动死区与指令-转速增益,正负方向分别测量,
// 用于回答"向左顿挫是否为死区/摩擦左右不对称"以及为速度前馈提供参数。
//
// 指令语义对齐 app/uart_command_policy.cpp 的注释:该 EC 对 has_target=1
// 的指令是"|cmd| 超过死区就持续旋转,小指令/零停"。因此探针在测试窗口内
// 发恒定小指令,测"是否起转"(死区)与"转多快"(增益曲线);窗口外发
// has_target=1 + 0/0(Hold 语义:原地刹停待命,不进巡逻、不扩包络)。
//
// 安全:默认 dry-run,必须加 --run 才真正发指令;SIGINT 立即刹停退出;
// 单窗口行程超过 --abort-deg 提前刹停并标记 aborted。
// 测试前请:车架固定、摩擦轮断电、弹仓清空、EC 处于自瞄模式。

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "io/uart_link.hpp"
#include "protocol/armor_packet.hpp"

namespace
{
std::atomic<bool> g_stop{false};

void handle_sigint(int)
{
  g_stop = true;
}

using Clock = std::chrono::steady_clock;

double elapsed_s(Clock::time_point t0)
{
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

struct AxisSample
{
  bool valid = false;
  double angle_deg = 0.0;
  double rate_dps = 0.0;
};

AxisSample read_axis(const sf2::io::Feedback & feedback, const std::string & axis)
{
  AxisSample sample;
  sample.valid = feedback.valid;
  if (axis == "pitch") {
    sample.angle_deg = feedback.pitch_deg;
    sample.rate_dps = feedback.pitch_rate_dps;
  } else {
    sample.angle_deg = feedback.yaw_deg;
    sample.rate_dps = feedback.yaw_rate_dps;
  }
  return sample;
}
}  // namespace

int main(int argc, char * argv[])
{
  std::string config_path = "configs/default.yaml";
  std::string axis = "yaw";
  double amp_start = 0.2;
  double amp_step = 0.2;
  double amp_max = 2.0;
  double dwell_s = 1.0;
  double settle_s = 0.6;
  double abort_deg = 10.0;
  bool run = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::cerr << "missing value for " << arg << "\n";
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--config") {
      config_path = next();
    } else if (arg == "--axis") {
      axis = next();
      if (axis != "yaw" && axis != "pitch") {
        std::cerr << "--axis must be yaw or pitch\n";
        return 2;
      }
    } else if (arg == "--start") {
      amp_start = std::stod(next());
    } else if (arg == "--step") {
      amp_step = std::stod(next());
    } else if (arg == "--max") {
      amp_max = std::stod(next());
    } else if (arg == "--dwell") {
      dwell_s = std::stod(next());
    } else if (arg == "--settle") {
      settle_s = std::stod(next());
    } else if (arg == "--abort-deg") {
      abort_deg = std::stod(next());
    } else if (arg == "--run") {
      run = true;
    } else {
      std::cerr << "unknown argument " << arg << "\n";
      return 2;
    }
  }

  std::cout << "sf2_ec_probe plan:\n"
            << "  config   : " << config_path << "\n"
            << "  axis     : " << axis << "\n"
            << "  amplitude: " << amp_start << " .. " << amp_max << " deg, step " << amp_step
            << ", signs {+,-}\n"
            << "  dwell    : " << dwell_s << " s per test, settle " << settle_s
            << " s, travel abort at " << abort_deg << " deg\n";
  if (!run) {
    std::cout << "DRY RUN (add --run to actually move the gimbal)\n";
    return 0;
  }

  std::signal(SIGINT, handle_sigint);
  sf2::io::UartLink uart(config_path);
  if (uart.simulate_feedback()) {
    std::cerr << "config has simulate_feedback=true; refusing to probe a simulated link\n";
    return 1;
  }
  for (int waited = 0; !uart.feedback_fresh() && waited < 3000; waited += 20) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (!uart.feedback_fresh()) {
    std::cerr << "no fresh EC feedback on this link; check port/mode and retry\n";
    return 1;
  }

  const auto send_hold = [&uart]() {
    sf2::protocol::AimPacketCommand cmd;
    cmd.has_target = true;  // Hold 语义:刹停待命
    cmd.armor_x = 320;
    cmd.armor_y = 320;
    uart.send(cmd);
  };
  const auto send_axis = [&uart, &axis](double amplitude_deg) {
    sf2::protocol::AimPacketCommand cmd;
    cmd.has_target = true;
    // 实测(2026-09-11):armor 坐标为 0 时 EC 无视指令包,必须填有效像素值
    cmd.armor_x = 320;
    cmd.armor_y = 320;
    if (axis == "pitch") {
      cmd.pitch_deg = amplitude_deg;
    } else {
      cmd.yaw_deg = amplitude_deg;
    }
    uart.send(cmd);
  };
  const auto run_for = [&](double seconds, const auto & send_once) {
    const auto t0 = Clock::now();
    while (!g_stop && elapsed_s(t0) < seconds) {
      send_once();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  };

  run_for(settle_s, send_hold);

  std::cout << "\naxis,sign,amp_deg,moved_deg,onset_ms,steady_rate_dps,max_rate_dps,started,aborted\n";
  std::cout << std::fixed << std::setprecision(3);
  for (const int sign : {+1, -1}) {
    for (double amp = amp_start; amp <= amp_max + 1e-9; amp += amp_step) {
      if (g_stop) {
        break;
      }
      run_for(settle_s, send_hold);
      const auto baseline = read_axis(uart.latest_feedback(), axis);

      // 窗口内采集带时间戳的角度序列,离线算启动时间与稳态转速
      std::vector<std::pair<double, double>> samples;  // (t_rel, angle_deg)
      double max_excursion_deg = 0.0;
      double max_rate_dps = 0.0;
      bool aborted = false;
      const auto t0 = Clock::now();
      while (!g_stop && elapsed_s(t0) < dwell_s) {
        send_axis(static_cast<double>(sign) * amp);
        const auto sample = read_axis(uart.latest_feedback(), axis);
        if (sample.valid && baseline.valid) {
          const double excursion = std::abs(sample.angle_deg - baseline.angle_deg);
          max_excursion_deg = std::max(max_excursion_deg, excursion);
          max_rate_dps = std::max(max_rate_dps, std::abs(sample.rate_dps));
          samples.emplace_back(elapsed_s(t0), sample.angle_deg);
          if (max_excursion_deg > abort_deg) {
            aborted = true;
            break;
          }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      run_for(0.5, send_hold);

      // onset: 角度偏离基线 0.3° 的首个采样时刻(0.3° 明显高于 0.044° 编码器量化)
      double onset_ms = -1.0;
      for (const auto & [t_rel, angle] : samples) {
        if (std::abs(angle - baseline.angle_deg) > 0.3) {
          onset_ms = t_rel * 1000.0;
          break;
        }
      }
      // steady_rate: onset 之后的角度斜率(线性回归),比反馈 rate 字段更抗毛刺
      double steady_rate_dps = 0.0;
      if (onset_ms >= 0.0 && samples.size() >= 5) {
        double n = 0.0, sum_t = 0.0, sum_a = 0.0, sum_tt = 0.0, sum_ta = 0.0;
        for (const auto & [t_rel, angle] : samples) {
          if (t_rel * 1000.0 < onset_ms) {
            continue;
          }
          n += 1.0;
          sum_t += t_rel;
          sum_a += angle;
          sum_tt += t_rel * t_rel;
          sum_ta += t_rel * angle;
        }
        if (n >= 3.0) {
          const double denom = n * sum_tt - sum_t * sum_t;
          if (std::abs(denom) > 1e-9) {
            steady_rate_dps = (n * sum_ta - sum_t * sum_a) / denom;
          }
        }
      }
      const bool started = max_excursion_deg > 0.3;
      std::cout << axis << ',' << (sign > 0 ? "+" : "-") << ',' << amp << ',' << max_excursion_deg
                << ',' << onset_ms << ',' << steady_rate_dps << ',' << max_rate_dps << ','
                << (started ? 1 : 0) << ',' << (aborted ? 1 : 0) << '\n';
      if (aborted) {
        std::cout << "# travel abort at " << amp << " deg (sign " << sign
                  << "), held; Ctrl-C to stop\n";
      }
    }
  }
  run_for(0.6, send_hold);
  std::cout << "\ndone. 死区 = 该方向最后一行 started=0 与第一行 started=1 的幅值之间;"
               " avg_rate 随 amp 的斜率即指令-转速增益(前馈参数)。\n";
  return 0;
}
