
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <format>
#include <limits>
#include <optional>
#include <string_view>

namespace dsf {

  using Id = uint64_t;
  using Delay = uint16_t;

  enum class SpeedFunction : uint8_t { CUSTOM = 0, LINEAR = 1, CONSTANT = 2 };
  enum Direction : uint8_t {
    RIGHT = 0,  // delta < 0
    RIGHTANDSTRAIGHT = 1,
    STRAIGHT = 2,  // delta == 0
    ANY = 3,
    LEFTANDSTRAIGHT = 4,
    LEFT = 5,  // delta > 0
    UTURN = 6  // std::abs(delta) > std::numbers::pi
  };
  inline constexpr std::array<std::string_view, 7> directionToString{
      "RIGHT", "RIGHT&STRAIGHT", "STRAIGHT", "ANY", "LEFT&STRAIGHT", "LEFT", "UTURN"};
  enum class TrafficLightOptimization : uint8_t { SINGLE_TAIL = 0, DOUBLE_TAIL = 1 };
  enum train_t : uint8_t {
    BUS = 0,           // Autobus
    SFM = 1,           // Servizio Ferroviario Metropolitano
    R = 2,             // Regionale
    RV = 3,            // Regionale Veloce
    IC = 4,            // InterCity (Notte)
    FRECCIA = 5,       // Frecciabianca / Frecciargento
    FRECCIAROSSA = 6,  // Frecciarossa
    ES = 7,            // Eurostar
  };
  /// @brief Get the train_t matching a train class name
  /// @param name The class name: Autobus, SFM, Regionale, RV, IC, ICN, Frecciabianca,
  ///   Frecciaargento, Frecciarossa, EC (which takes the same priority as Frecciarossa) or ES
  /// @return std::optional<train_t> The matching train_t, or std::nullopt if unknown
  constexpr std::optional<train_t> trainTypeFromString(std::string_view name) noexcept {
    if (name == "Autobus") {
      return train_t::BUS;
    }
    if (name == "SFM") {
      return train_t::SFM;
    }
    if (name == "Regionale") {
      return train_t::R;
    }
    if (name == "RV") {
      return train_t::RV;
    }
    if (name == "IC" || name == "ICN") {
      return train_t::IC;
    }
    if (name == "Frecciabianca" || name == "Frecciaargento") {
      return train_t::FRECCIA;
    }
    if (name == "Frecciarossa" || name == "EC") {
      return train_t::FRECCIAROSSA;
    }
    if (name == "ES") {
      return train_t::ES;
    }
    return std::nullopt;
  }
  enum class FileExt : std::size_t { CSV, JSON, GEOJSON };
  /// @brief Get the FileExt matching a file extension (without the leading dot)
  /// @param ext The file extension, e.g. "csv"
  /// @return std::optional<FileExt> The matching FileExt, or std::nullopt if unsupported
  constexpr std::optional<FileExt> fileExtFromString(std::string_view ext) noexcept {
    if (ext == "csv") {
      return FileExt::CSV;
    }
    if (ext == "json") {
      return FileExt::JSON;
    }
    if (ext == "geojson") {
      return FileExt::GEOJSON;
    }
    return std::nullopt;
  }

  /// @brief Conversion factor from m/s to km/h
  inline constexpr double MS_TO_KMH = 3.6;

};  // namespace dsf

template <>
struct std::formatter<dsf::Direction> {
  constexpr auto parse(std::format_parse_context& ctx) { return ctx.begin(); }
  template <typename FormatContext>
  auto format(dsf::Direction const& direction, FormatContext& ctx) {
    return std::format_to(
        ctx.out(), "{}", dsf::directionToString[static_cast<size_t>(direction)]);
  }
};
