#include "pictures.hpp"

#include <algorithm>
#include <bit>
#include <cstring>
#include <fstream>
#include <memory>

#include "JPEGDEC.h"

namespace {
/// Puts the blocks that the decoder gives together to rows.
struct Rows {
  const espp::gltf::RowFunction *take{nullptr};
  int width{0}, height{0};
  std::vector<uint8_t> pixels{}; ///< of the blocks beside each other
  int next{0};                   ///< the first line that was not given yet
  bool good{true};

  static int put(JPEGDRAW *block) { return static_cast<Rows *>(block->pUser)->add(*block) ? 1 : 0; }

  bool add(const JPEGDRAW &block) {
    const size_t line = static_cast<size_t>(width) * 4;
    const int wide = std::min(block.iWidth, width - block.x);
    if (block.x < 0 || wide <= 0 || block.y != next)
      return good = false;
    pixels.resize(std::max(pixels.size(), line * static_cast<size_t>(block.iHeight)));
    const auto *from = reinterpret_cast<const uint8_t *>(block.pPixels);
    for (int y = 0; y < block.iHeight; y++)
      std::memcpy(&pixels[line * static_cast<size_t>(y) + static_cast<size_t>(block.x) * 4],
                  from + static_cast<size_t>(y) * static_cast<size_t>(block.iWidth) * 4,
                  static_cast<size_t>(wide) * 4);
    if (block.x + wide < width)
      return true;
    for (int y = 0; y < block.iHeight && next < height; y++, next++) {
      if (!(*take)(next, {&pixels[line * static_cast<size_t>(y)], line}))
        return good = false;
    }
    return true;
  }
};
} // namespace

std::vector<uint8_t> read_file(const std::filesystem::path &path) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  if (!file)
    return {};
  std::vector<uint8_t> bytes(static_cast<size_t>(std::max<std::streamoff>(file.tellg(), 0)));
  file.seekg(0);
  file.read(reinterpret_cast<char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
  if (!file)
    return {};
  return bytes;
}

bool decode_jpeg(std::span<const uint8_t> file, const std::function<bool(int, int)> &size,
                 const espp::gltf::RowFunction &row) {
  // (the decoder takes 18 KB, which is too much for a stack)
  const auto decoder = std::make_unique<JPEGDEC>();
  if (!decoder->openFLASH(file.data(), static_cast<int>(file.size()), &Rows::put))
    return false;
  Rows rows{.take = &row, .width = decoder->getWidth(), .height = decoder->getHeight()};
  if (!size(rows.width, rows.height))
    return false;
  decoder->setPixelType(RGB8888);
  decoder->setUserPointer(&rows);
  const bool decoded = decoder->decode(0, 0, 0) != 0;
  decoder->close();
  return decoded && rows.good && rows.next == rows.height;
}

bool Picture::load(const std::filesystem::path &path) {
  texture = {};
  size_t place = 0;
  int wide = 0, high = 0;
  const auto file = read_file(path);
  const bool good = decode_jpeg(
      file,
      [&](int width, int height) {
        const auto fits = [](int n) {
          return n > 0 && n <= 256 && std::has_single_bit(static_cast<unsigned>(n));
        };
        if (!fits(width) || !fits(height))
          return false;
        wide = width;
        high = height;
        texels.resize(static_cast<size_t>(width) * static_cast<size_t>(height));
        return true;
      },
      [&](int, std::span<const uint8_t> pixels) {
        for (size_t i = 0; i + 3 < pixels.size(); i += 4)
          texels[place++] = espp::render3d::rgb565(pixels[i], pixels[i + 1], pixels[i + 2]);
        return true;
      });
  if (good)
    texture = {.texels = texels.data(),
               .log2_width = static_cast<uint8_t>(std::countr_zero(static_cast<unsigned>(wide))),
               .log2_height = static_cast<uint8_t>(std::countr_zero(static_cast<unsigned>(high)))};
  return good;
}
