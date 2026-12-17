#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ets2la {

struct LkaConfig {
  // Hotkey virtual key code ('X' = 0x58)
  std::uint32_t toggleVirtualKey = 0x58;

  // Speed boundaries (km/h)
  float minEngageSpeedKph = 20.0f;
  float fadeBandSpeedKph = 10.0f;
  float highwayRefSpeedKph = 85.0f;

  // Lateral & heading PID/PD gains (at reference speed)
  float lateralKp = 0.380f;
  float lateralKi = 0.045f;
  float headingKd = 0.520f;
  float curvatureFeedforward = 0.650f;

  // Real-truck anti-jerk & smoothing parameters
  float inputFilterHz = 4.5f;
  float maxSteerMagnitude = 0.65f;
  float maxSteerRatePerSec = 0.420f;
  float maxSteerAccelPerSec2 = 1.600f;
  float lateralDeadbandMeters = 0.04f;

  // Driver cooperation & safety overrides
  float driverOverrideSteer = 0.160f;
  float engageRampSec = 1.25f;
  float disengageRampSec = 0.35f;
  bool suppressOnBlinker = true;
};

struct TelemetrySnapshot {
  float speedMps = 0.0f;
  float driverSteer = 0.0f;
  float effectiveSteer = 0.0f;
  bool leftBlinker = false;
  bool rightBlinker = false;
  bool brakeActive = false;
  bool paused = false;
};

struct LaneObservation {
  bool valid = false;
  float lateralOffsetMeters = 0.0f;
  float headingErrorRad = 0.0f;
  float roadCurvatureInvM = 0.0f;
  float confidence = 0.0f;
  double feedAgeSeconds = 0.0;
};

enum class LkaState : std::uint8_t {
  Disabled = 0,
  Standby = 1,
  Active = 2,
  DriverOverride = 3
};

struct LkaOutput {
  LkaState state = LkaState::Disabled;
  bool toggledOn = false;
  float targetSteer = 0.0f;
  float authority = 0.0f;
  bool steerAxisActive = false;
};

class AdaptiveLaneController {
 public:
  explicit AdaptiveLaneController(const LkaConfig& cfg = LkaConfig{})
      : config_(cfg) {}

  void setConfig(const LkaConfig& cfg) { config_ = cfg; }
  const LkaConfig& config() const { return config_; }
  bool isToggledOn() const { return toggledOn_; }

  bool processHotkey(bool keyDown) {
    const bool risingEdge = keyDown && !prevKeyDown_;
    prevKeyDown_ = keyDown;
    if (risingEdge) {
      toggledOn_ = !toggledOn_;
      if (!toggledOn_) {
        integralError_ = 0.0f;
      }
    }
    return risingEdge;
  }

  void setToggledOn(bool enabled) {
    if (toggledOn_ != enabled) {
      toggledOn_ = enabled;
      if (!toggledOn_) {
        integralError_ = 0.0f;
      }
    }
  }

  LkaOutput step(const TelemetrySnapshot& tel, const LaneObservation& lane, float dtSeconds) {
    const float dt = std::clamp(dtSeconds, 0.001f, 0.1f);
    const float speedKph = std::abs(tel.speedMps) * 3.6f;

    LkaOutput out;
    out.toggledOn = toggledOn_;

    if (!toggledOn_ || tel.paused) {
      currentState_ = LkaState::Disabled;
      authority_ = moveToward(authority_, 0.0f, dt / std::max(0.05f, config_.disengageRampSec));
      integralError_ = 0.0f;
      return finishStep(0.0f, dt, out);
    }

    const bool feedFresh = lane.valid && lane.confidence >= 0.35f && lane.feedAgeSeconds <= 0.25;
    const bool blinkerYield = config_.suppressOnBlinker && (tel.leftBlinker || tel.rightBlinker);
    const bool driverYield = std::abs(tel.driverSteer) >= config_.driverOverrideSteer;
    const bool speedReady = speedKph >= config_.minEngageSpeedKph;

    if (blinkerYield || driverYield || tel.brakeActive) {
      currentState_ = LkaState::DriverOverride;
      authority_ = moveToward(authority_, 0.0f, dt / std::max(0.05f, config_.disengageRampSec));
      integralError_ *= std::exp(-3.0f * dt);
      return finishStep(0.0f, dt, out);
    }

    if (!feedFresh || !speedReady) {
      currentState_ = LkaState::Standby;
      authority_ = moveToward(authority_, 0.0f, dt / std::max(0.05f, config_.disengageRampSec));
      integralError_ *= std::exp(-2.0f * dt);
      return finishStep(0.0f, dt, out);
    }

    currentState_ = LkaState::Active;

    const float speedFactor = std::clamp(
        (speedKph - config_.minEngageSpeedKph) / std::max(1.0f, config_.fadeBandSpeedKph),
        0.0f, 1.0f);
    const float targetAuthority = speedFactor * std::clamp(lane.confidence, 0.35f, 1.0f);
    authority_ = moveToward(authority_, targetAuthority, dt / std::max(0.1f, config_.engageRampSec));

    const float alpha = 1.0f - std::exp(-2.0f * 3.14159265f * config_.inputFilterHz * dt);
    filteredLat_ += alpha * (lane.lateralOffsetMeters - filteredLat_);
    filteredHeading_ += alpha * (lane.headingErrorRad - filteredHeading_);
    filteredCurvature_ += alpha * (lane.roadCurvatureInvM - filteredCurvature_);

    float effectiveLat = 0.0f;
    if (std::abs(filteredLat_) > config_.lateralDeadbandMeters) {
      effectiveLat = filteredLat_ - std::copysign(config_.lateralDeadbandMeters, filteredLat_);
    }

    const float speedRatio = std::clamp(config_.highwayRefSpeedKph / std::max(30.0f, speedKph), 0.65f, 1.45f);
    integralError_ = std::clamp(integralError_ + effectiveLat * dt, -1.2f, 1.2f);

    const float rawCommand =
        -(config_.lateralKp * speedRatio * effectiveLat) -
        (config_.lateralKi * integralError_) -
        (config_.headingKd * std::sqrt(speedRatio) * filteredHeading_) +
        (config_.curvatureFeedforward * filteredCurvature_ * 12.0f);

    const float clampedRaw = std::clamp(rawCommand, -config_.maxSteerMagnitude, config_.maxSteerMagnitude);
    return finishStep(clampedRaw * authority_, dt, out);
  }

 private:
  LkaOutput finishStep(float desiredSteer, float dt, LkaOutput& out) {
    const float error = desiredSteer - steerPos_;
    const float desiredVel = std::clamp(error / dt, -config_.maxSteerRatePerSec, config_.maxSteerRatePerSec);
    const float maxDeltaVel = config_.maxSteerAccelPerSec2 * dt;
    steerVel_ += std::clamp(desiredVel - steerVel_, -maxDeltaVel, maxDeltaVel);
    steerPos_ = std::clamp(steerPos_ + steerVel_ * dt, -config_.maxSteerMagnitude, config_.maxSteerMagnitude);

    if (std::abs(desiredSteer) < 0.0005f && std::abs(steerPos_) < 0.001f && authority_ < 0.01f) {
      steerPos_ = 0.0f;
      steerVel_ = 0.0f;
    }

    out.state = currentState_;
    out.authority = authority_;
    out.targetSteer = steerPos_;
    out.steerAxisActive = (authority_ > 0.01f) || (std::abs(steerPos_) > 0.001f);
    return out;
  }

  static float moveToward(float current, float target, float maxDelta) {
    if (std::abs(target - current) <= maxDelta) return target;
    return current + std::copysign(maxDelta, target - current);
  }

  LkaConfig config_;
  bool toggledOn_ = false;
  bool prevKeyDown_ = false;
  LkaState currentState_ = LkaState::Disabled;
  float authority_ = 0.0f;
  float filteredLat_ = 0.0f;
  float filteredHeading_ = 0.0f;
  float filteredCurvature_ = 0.0f;
  float integralError_ = 0.0f;
  float steerPos_ = 0.0f;
  float steerVel_ = 0.0f;
};

}  // namespace ets2la
