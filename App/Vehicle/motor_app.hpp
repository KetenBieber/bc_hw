#pragma once
// DWT 初始化后在前台每拍、MotorApp::Control() 之前调用一次，首次调用开始计时。
void ep_set_target() noexcept;

namespace MotorApp {
// 仅前台调用。两轮目标为输出轴 rpm，前进为正，下次 Control 生效。
void SetTargets(float left_rpm, float right_rpm) noexcept;
// 硬件启动后每个控制节拍调用一次。失败撤销两轮输出并重新预热。
void Control() noexcept;
} // namespace MotorApp
