#pragma once

#include <cstdint>

namespace ets2la {

inline constexpr const char* kScsControlsMapName = "Local\\SCSControls";
inline constexpr const char* kEts2LaLkaFeedMapName = "Local\\Ets2LaLkaFeed";
inline constexpr std::uint32_t kLkaFeedMagic = 0x45324C41;
inline constexpr std::uint32_t kLkaFeedVersion = 1;

#pragma pack(push, 1)

struct ScsControlsSharedMemory {
  float steering;
  float aforward;
  float abackward;
  bool parking;
  bool lblinker;
  bool rblinker;
  bool light;
  bool hblight;
  bool wipers;
  bool horn;
  bool airhorn;
  bool cruise;
  bool creset;
  bool cinc;
  bool cdec;
  bool lkaEnabled;
  std::uint64_t timestampMs;
};

struct Ets2LaLkaFeedSharedMemory {
  std::uint32_t magic;
  std::uint32_t version;
  std::uint64_t frameTimestampMs;
  float lateralOffsetMeters;
  float headingErrorRad;
  float roadCurvatureInvM;
  float confidence;
  std::uint8_t laneValid;
  std::uint8_t lkaActiveState;
  std::uint8_t reserved[2];
};

#pragma pack(pop)

}  // namespace ets2la
