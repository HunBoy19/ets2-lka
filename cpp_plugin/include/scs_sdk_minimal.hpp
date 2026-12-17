#pragma once

#include <cstdint>

#ifdef _WIN32
#define SCSAPI_CALL __stdcall
#define SCSAPI_EXPORT extern "C" __declspec(dllexport)
#else
#define SCSAPI_CALL
#define SCSAPI_EXPORT extern "C"
#endif

using scs_u8_t = std::uint8_t;
using scs_u32_t = std::uint32_t;
using scs_u64_t = std::uint64_t;
using scs_s32_t = std::int32_t;
using scs_float_t = float;
using scs_double_t = double;
using scs_string_t = const char*;
using scs_context_t = void*;
using scs_result_t = scs_s32_t;
using scs_value_type_t = scs_u32_t;
using scs_event_t = scs_u32_t;
using scs_log_type_t = scs_s32_t;

inline constexpr scs_result_t SCS_RESULT_ok = 0;
inline constexpr scs_result_t SCS_RESULT_unsupported = -1;
inline constexpr scs_result_t SCS_RESULT_not_found = -4;

inline constexpr scs_u32_t SCS_TELEMETRY_VERSION_1_01 = 0x00010001;
inline constexpr scs_u32_t SCS_INPUT_VERSION_1_00 = 0x00010000;

inline constexpr scs_log_type_t SCS_LOG_TYPE_message = 0;
inline constexpr scs_log_type_t SCS_LOG_TYPE_error = 2;

inline constexpr scs_value_type_t SCS_VALUE_TYPE_bool = 1;
inline constexpr scs_value_type_t SCS_VALUE_TYPE_float = 5;

inline constexpr scs_event_t SCS_TELEMETRY_EVENT_frame_start = 1;
inline constexpr scs_event_t SCS_TELEMETRY_EVENT_paused = 3;
inline constexpr scs_event_t SCS_TELEMETRY_EVENT_started = 4;

inline constexpr scs_u32_t SCS_INPUT_DEVICE_TYPE_generic = 0;

struct scs_value_t {
  scs_value_type_t type;
  union {
    scs_u8_t value_bool;
    scs_s32_t value_s32;
    scs_u32_t value_u32;
    scs_float_t value_float;
    scs_double_t value_double;
  } value_u;
};

using scs_log_t = void(SCSAPI_CALL*)(scs_log_type_t type, scs_string_t message);
using scs_telemetry_event_callback_t = void(SCSAPI_CALL*)(scs_event_t event, const void* event_info, scs_context_t context);
using scs_telemetry_channel_callback_t = void(SCSAPI_CALL*)(scs_string_t name, scs_u32_t index, const scs_value_t* value, scs_context_t context);

using scs_telemetry_register_for_event_t = scs_result_t(SCSAPI_CALL*)(scs_event_t event, scs_telemetry_event_callback_t callback, scs_context_t context);
using scs_telemetry_unregister_from_event_t = scs_result_t(SCSAPI_CALL*)(scs_event_t event);
using scs_telemetry_register_for_channel_t = scs_result_t(SCSAPI_CALL*)(scs_string_t name, scs_u32_t index, scs_value_type_t type, scs_u32_t flags, scs_telemetry_channel_callback_t callback, scs_context_t context);
using scs_telemetry_unregister_from_channel_t = scs_result_t(SCSAPI_CALL*)(scs_string_t name, scs_u32_t index, scs_value_type_t type);

struct scs_sdk_init_params_v100_t {
  scs_string_t game_name;
  scs_string_t game_id;
  scs_u32_t game_version;
  scs_log_t log;
};

struct scs_telemetry_init_params_v101_t {
  scs_sdk_init_params_v100_t common;
  scs_telemetry_register_for_event_t register_for_event;
  scs_telemetry_unregister_from_event_t unregister_from_event;
  scs_telemetry_register_for_channel_t register_for_channel;
  scs_telemetry_unregister_from_channel_t unregister_from_channel;
};

struct scs_input_event_t {
  scs_u32_t input_index;
  union {
    scs_value_t value_float_compat;
    scs_float_t value_float;
    scs_u8_t value_bool;
  };
};

struct scs_input_device_input_t {
  scs_string_t name;
  scs_string_t display_name;
  scs_value_type_t value_type;
};

using scs_input_event_callback_t = scs_result_t(SCSAPI_CALL*)(scs_input_event_t* event_info, scs_u32_t flags, scs_context_t context);

struct scs_input_device_t {
  scs_string_t name;
  scs_string_t display_name;
  scs_u32_t type;
  scs_u32_t input_count;
  const scs_input_device_input_t* inputs;
  scs_input_event_callback_t input_event_callback;
  scs_context_t callback_context;
};

using scs_input_register_device_t = scs_result_t(SCSAPI_CALL*)(const scs_input_device_t* device_info);

struct scs_input_init_params_v100_t {
  scs_sdk_init_params_v100_t common;
  scs_input_register_device_t register_device;
};
