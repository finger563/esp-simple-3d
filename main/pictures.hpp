#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <span>
#include <vector>

#include "gltf.hpp"
#include "render3d.hpp"

/// The bytes of a file, or none if it cannot be read.
std::vector<uint8_t> read_file(const std::filesystem::path &path);

/// Decode a JPEG picture. It has the form that espp::gltf::Model takes for pictures that are no
/// PNG.
/// @param file The bytes of it.
/// @param size Is told how large it is, before the rows.
/// @param row Gets one row after another: red, green, blue and 255 for each pixel.
/// @return Whether that was all of it.
bool decode_jpeg(std::span<const uint8_t> file, const std::function<bool(int, int)> &size,
                 const espp::gltf::RowFunction &row);

/// A picture to put on something. It has to stay where it is while it is drawn.
struct Picture {
  std::vector<uint16_t> texels{};
  espp::render3d::Texture texture{};

  Picture() = default;
  Picture(const Picture &) = delete; // (the texture looks at the texels)
  Picture &operator=(const Picture &) = delete;

  /// Read it from a JPEG file, whose width and height are powers of two up to 256.
  /// @return Whether there is one.
  bool load(const std::filesystem::path &path);
};
