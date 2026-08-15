#pragma once

#include <cstdint>

namespace antidrone_turret {

// центр кадру 640x480, як у завданні
constexpr float kFrameCenterX = 320.0F;
constexpr float kFrameCenterY = 240.0F;

enum class TargetState : std::uint8_t {
  kNone = 0,
  kLowConfidence = 1,
  kLocked = 2,
};

enum class Action : std::uint8_t {
  kIdle = 0,
  kTrack = 1,
};

enum class TriggerState : std::uint8_t {
  kSkip = 0,
  kRequested = 1,
  kReloading = 2,
};

enum class ServoDirection : std::int8_t {
  kLeft = -1,
  kCenter = 0,
  kRight = 1,
};

enum class GimbalDirection : std::int8_t {
  kDown = -1,
  kCenter = 0,
  kUp = 1,
};

struct TargetInput {
  bool visible{false};
  float x{0.0F};
  float y{0.0F};
  float distance_m{0.0F};
  float confidence{0.0F};
};

struct ServoCommandData {
  ServoDirection direction{ServoDirection::kCenter};
  float target_x{0.0F};
  float error_x{0.0F};
};

struct GimbalCommandData {
  GimbalDirection direction{GimbalDirection::kCenter};
  float target_y{0.0F};
  float error_y{0.0F};
};

struct TurretStatusData {
  TargetState target_state{TargetState::kNone};
  Action action{Action::kIdle};
  TriggerState trigger_state{TriggerState::kSkip};
  float confidence{0.0F};
  float distance_m{0.0F};
};

// оцінка цілі по visible і confidence
inline TargetState evaluate_target(
  bool visible,
  float confidence,
  float confidence_threshold)
{
  if (!visible) {
    return TargetState::kNone;
  }
  if (confidence < confidence_threshold) {
    return TargetState::kLowConfidence;
  }
  return TargetState::kLocked;
}

// горизонтальне наведення: x росте праворуч
inline ServoCommandData make_servo_command(float target_x)
{
  ServoCommandData command;
  command.target_x = target_x;
  command.error_x = target_x - kFrameCenterX;

  if (command.error_x > 0.0F) {
    command.direction = ServoDirection::kRight;
  } else if (command.error_x < 0.0F) {
    command.direction = ServoDirection::kLeft;
  } else {
    command.direction = ServoDirection::kCenter;
  }

  return command;
}

// вертикальне наведення: y в кадрі росте вниз, тому error_y = 240 - y
inline GimbalCommandData make_gimbal_command(float target_y)
{
  GimbalCommandData command;
  command.target_y = target_y;
  command.error_y = kFrameCenterY - target_y;

  if (command.error_y > 0.0F) {
    command.direction = GimbalDirection::kUp;
  } else if (command.error_y < 0.0F) {
    command.direction = GimbalDirection::kDown;
  } else {
    command.direction = GimbalDirection::kCenter;
  }

  return command;
}

// постріл тільки якщо ціль locked, близько і актуатор READY
inline TriggerState decide_trigger(
  TargetState target_state,
  float distance_m,
  float max_distance_m,
  bool actuator_ready)
{
  if (target_state != TargetState::kLocked) {
    return TriggerState::kSkip;
  }
  if (distance_m > max_distance_m) {
    return TriggerState::kSkip;
  }
  if (!actuator_ready) {
    return TriggerState::kReloading;
  }
  return TriggerState::kRequested;
}

inline Action decide_action(TargetState target_state)
{
  if (target_state == TargetState::kLocked) {
    return Action::kTrack;
  }
  return Action::kIdle;
}

// збираємо статус, який потім піде в /turret/status
inline TurretStatusData make_turret_status(
  const TargetInput& target,
  float confidence_threshold,
  float max_distance_m,
  bool actuator_ready)
{
  TurretStatusData status;
  status.confidence = target.confidence;
  status.distance_m = target.distance_m;
  status.target_state =
    evaluate_target(target.visible, target.confidence, confidence_threshold);
  status.action = decide_action(status.target_state);
  status.trigger_state = decide_trigger(
    status.target_state,
    target.distance_m,
    max_distance_m,
    actuator_ready);
  return status;
}

}  // namespace antidrone_turret
