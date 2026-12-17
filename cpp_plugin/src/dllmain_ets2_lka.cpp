#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#include <chrono>
#include <cstring>
#include <mutex>

#include "ets2la_shm.hpp"
#include "lka_controller.hpp"
#include "scs_sdk_minimal.hpp"

namespace {

using ets2la::AdaptiveLaneController;
using ets2la::Ets2LaLkaFeedSharedMemory;
using ets2la::LaneObservation;
using ets2la::LkaConfig;
using ets2la::LkaOutput;
using ets2la::ScsControlsSharedMemory;
using ets2la::TelemetrySnapshot;

std::mutex g_stateMutex;
LkaConfig g_config{};
AdaptiveLaneController g_controller(g_config);
TelemetrySnapshot g_telemetry{};
LkaOutput g_lastOutput{};
scs_log_t g_scsLog = nullptr;

HANDLE g_controlsMap = nullptr;
ScsControlsSharedMemory* g_controlsView = nullptr;
HANDLE g_lkaFeedMap = nullptr;
Ets2LaLkaFeedSharedMemory* g_lkaFeedView = nullptr;

std::chrono::steady_clock::time_point g_lastTick = std::chrono::steady_clock::now();
bool g_eventQueuePending = false;

std::uint64_t nowMs() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

void logMessage(scs_log_type_t type, const char* msg) {
  if (g_scsLog) g_scsLog(type, msg);
}

void initSharedMemory() {
  if (!g_controlsMap) {
    g_controlsMap = CreateFileMappingA(
        INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
        sizeof(ScsControlsSharedMemory), ets2la::kScsControlsMapName);
    if (g_controlsMap) {
      g_controlsView = static_cast<ScsControlsSharedMemory*>(
          MapViewOfFile(g_controlsMap, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(ScsControlsSharedMemory)));
      if (g_controlsView && GetLastError() != ERROR_ALREADY_EXISTS) {
        std::memset(g_controlsView, 0, sizeof(ScsControlsSharedMemory));
      }
    }
  }

  if (!g_lkaFeedMap) {
    g_lkaFeedMap = CreateFileMappingA(
        INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
        sizeof(Ets2LaLkaFeedSharedMemory), ets2la::kEts2LaLkaFeedMapName);
    if (g_lkaFeedMap) {
      g_lkaFeedView = static_cast<Ets2LaLkaFeedSharedMemory*>(
          MapViewOfFile(g_lkaFeedMap, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(Ets2LaLkaFeedSharedMemory)));
      if (g_lkaFeedView && GetLastError() != ERROR_ALREADY_EXISTS) {
        std::memset(g_lkaFeedView, 0, sizeof(Ets2LaLkaFeedSharedMemory));
        g_lkaFeedView->magic = ets2la::kLkaFeedMagic;
        g_lkaFeedView->version = ets2la::kLkaFeedVersion;
      }
    }
  }
}

void shutdownSharedMemory() {
  if (g_controlsView) { UnmapViewOfFile(g_controlsView); g_controlsView = nullptr; }
  if (g_controlsMap) { CloseHandle(g_controlsMap); g_controlsMap = nullptr; }
  if (g_lkaFeedView) { UnmapViewOfFile(g_lkaFeedView); g_lkaFeedView = nullptr; }
  if (g_lkaFeedMap) { CloseHandle(g_lkaFeedMap); g_lkaFeedMap = nullptr; }
}

bool isEts2ForegroundWindow() {
  HWND fg = GetForegroundWindow();
  if (!fg) return false;
  DWORD pid = 0;
  GetWindowThreadProcessId(fg, &pid);
  return pid == GetCurrentProcessId();
}

void SCSAPI_CALL onTelemetryFloat(scs_string_t name, scs_u32_t, const scs_value_t* value, scs_context_t) {
  if (!value || value->type != SCS_VALUE_TYPE_float) return;
  std::lock_guard<std::mutex> lock(g_stateMutex);
  if (std::strcmp(name, "truck.speed") == 0) g_telemetry.speedMps = value->value_u.value_float;
  else if (std::strcmp(name, "truck.user.steer") == 0) g_telemetry.driverSteer = value->value_u.value_float;
  else if (std::strcmp(name, "truck.effective.steering") == 0) g_telemetry.effectiveSteer = value->value_u.value_float;
  else if (std::strcmp(name, "truck.user.brake") == 0) g_telemetry.brakeActive = value->value_u.value_float > 0.12f;
}

void SCSAPI_CALL onTelemetryBool(scs_string_t name, scs_u32_t, const scs_value_t* value, scs_context_t) {
  if (!value || value->type != SCS_VALUE_TYPE_bool) return;
  std::lock_guard<std::mutex> lock(g_stateMutex);
  const bool flag = value->value_u.value_bool != 0;
  if (std::strcmp(name, "truck.blinker.left.active") == 0) g_telemetry.leftBlinker = flag;
  else if (std::strcmp(name, "truck.blinker.right.active") == 0) g_telemetry.rightBlinker = flag;
}

void SCSAPI_CALL onTelemetryEvent(scs_event_t event, const void*, scs_context_t) {
  std::lock_guard<std::mutex> lock(g_stateMutex);
  if (event == SCS_TELEMETRY_EVENT_paused) g_telemetry.paused = true;
  else if (event == SCS_TELEMETRY_EVENT_started) g_telemetry.paused = false;
  else if (event == SCS_TELEMETRY_EVENT_frame_start) {
    const auto now = std::chrono::steady_clock::now();
    const float dt = std::chrono::duration<float>(now - g_lastTick).count();
    g_lastTick = now;

    const bool keyDown = isEts2ForegroundWindow() &&
                         ((GetAsyncKeyState(static_cast<int>(g_config.toggleVirtualKey)) & 0x8000) != 0);
    if (g_controller.processHotkey(keyDown)) {
      logMessage(SCS_LOG_TYPE_message,
                 g_controller.isToggledOn()
                     ? "[ETS2LA-LKA] Adaptive Lane Keep ENABLED"
                     : "[ETS2LA-LKA] Adaptive Lane Keep DISABLED");
    }

    LaneObservation lane{};
    const std::uint64_t currentMs = nowMs();

    if (g_lkaFeedView && g_lkaFeedView->magic == ets2la::kLkaFeedMagic) {
      lane.valid = (g_lkaFeedView->laneValid != 0);
      lane.lateralOffsetMeters = g_lkaFeedView->lateralOffsetMeters;
      lane.headingErrorRad = g_lkaFeedView->headingErrorRad;
      lane.roadCurvatureInvM = g_lkaFeedView->roadCurvatureInvM;
      lane.confidence = g_lkaFeedView->confidence;
      lane.feedAgeSeconds = currentMs >= g_lkaFeedView->frameTimestampMs
                                ? static_cast<double>(currentMs - g_lkaFeedView->frameTimestampMs) / 1000.0
                                : 0.0;
    }

    g_lastOutput = g_controller.step(g_telemetry, lane, dt);

    if (!lane.valid && g_lastOutput.toggledOn && g_controlsView) {
      const double age = currentMs >= g_controlsView->timestampMs
                             ? static_cast<double>(currentMs - g_controlsView->timestampMs) / 1000.0
                             : 0.0;
      if (age <= 0.25 && std::abs(g_controlsView->steering) > 0.0001f) {
        LaneObservation bridgeLane{};
        bridgeLane.valid = true;
        bridgeLane.confidence = 0.85f;
        bridgeLane.lateralOffsetMeters = -g_controlsView->steering * 1.4f;
        bridgeLane.feedAgeSeconds = age;
        g_lastOutput = g_controller.step(g_telemetry, bridgeLane, dt);
      }
    }

    if (g_lkaFeedView) g_lkaFeedView->lkaActiveState = static_cast<std::uint8_t>(g_lastOutput.state);
    if (g_controlsView) g_controlsView->lkaEnabled = g_lastOutput.toggledOn;
    g_eventQueuePending = g_lastOutput.steerAxisActive;
  }
}

scs_result_t SCSAPI_CALL onInputEventCallback(scs_input_event_t* event_info, scs_u32_t, scs_context_t) {
  std::lock_guard<std::mutex> lock(g_stateMutex);
  if (!g_eventQueuePending || !event_info) return SCS_RESULT_not_found;
  event_info->input_index = 0;
  event_info->value_float = g_lastOutput.targetSteer;
  g_eventQueuePending = false;
  return SCS_RESULT_ok;
}

const scs_input_device_input_t kDeviceInputs[] = {
    {"lka_steering", "ETS2LA Adaptive LKA Steering", SCS_VALUE_TYPE_float},
};

}  // namespace

SCSAPI_EXPORT scs_result_t SCSAPI_CALL scs_telemetry_init(
    const scs_u32_t version, const scs_telemetry_init_params_v101_t* const params) {
  if (version != SCS_TELEMETRY_VERSION_1_01 || !params) return SCS_RESULT_unsupported;
  g_scsLog = params->common.log;
  initSharedMemory();

  params->register_for_event(SCS_TELEMETRY_EVENT_frame_start, onTelemetryEvent, nullptr);
  params->register_for_event(SCS_TELEMETRY_EVENT_paused, onTelemetryEvent, nullptr);
  params->register_for_event(SCS_TELEMETRY_EVENT_started, onTelemetryEvent, nullptr);

  params->register_for_channel("truck.speed", 0, SCS_VALUE_TYPE_float, 0, onTelemetryFloat, nullptr);
  params->register_for_channel("truck.user.steer", 0, SCS_VALUE_TYPE_float, 0, onTelemetryFloat, nullptr);
  params->register_for_channel("truck.effective.steering", 0, SCS_VALUE_TYPE_float, 0, onTelemetryFloat, nullptr);
  params->register_for_channel("truck.user.brake", 0, SCS_VALUE_TYPE_float, 0, onTelemetryFloat, nullptr);
  params->register_for_channel("truck.blinker.left.active", 0, SCS_VALUE_TYPE_bool, 0, onTelemetryBool, nullptr);
  params->register_for_channel("truck.blinker.right.active", 0, SCS_VALUE_TYPE_bool, 0, onTelemetryBool, nullptr);

  logMessage(SCS_LOG_TYPE_message, "[ETS2LA-LKA] Telemetry initialized (ETS2 1.62 compatible).");
  return SCS_RESULT_ok;
}

SCSAPI_EXPORT void SCSAPI_CALL scs_telemetry_shutdown() {
  shutdownSharedMemory();
}

SCSAPI_EXPORT scs_result_t SCSAPI_CALL scs_input_init(
    const scs_u32_t version, const scs_input_init_params_v100_t* const params) {
  if (version != SCS_INPUT_VERSION_1_00 || !params) return SCS_RESULT_unsupported;
  if (!g_scsLog) g_scsLog = params->common.log;
  initSharedMemory();

  scs_input_device_t device{};
  device.name = "ets2la_adaptive_lka";
  device.display_name = "ETS2LA Adaptive Lane Assist";
  device.type = SCS_INPUT_DEVICE_TYPE_generic;
  device.input_count = 1;
  device.inputs = kDeviceInputs;
  device.input_event_callback = onInputEventCallback;

  const scs_result_t regResult = params->register_device(&device);
  if (regResult != SCS_RESULT_ok) return regResult;
  return SCS_RESULT_ok;
}

SCSAPI_EXPORT void SCSAPI_CALL scs_input_shutdown() {
  shutdownSharedMemory();
}

BOOL APIENTRY DllMain(HMODULE, DWORD ul_reason_for_call, LPVOID) {
  if (ul_reason_for_call == DLL_PROCESS_DETACH) shutdownSharedMemory();
  return TRUE;
}
