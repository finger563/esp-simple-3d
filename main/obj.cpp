#include "obj.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <type_traits>

#include "pictures.hpp"

namespace {
struct Material {
  std::array<float, 3> color{1, 1, 1};
  std::string picture{};
  bool with_holes{false}; ///< whether the picture also says where there is nothing
};

/// What has the same material.
struct Piece {
  std::string material{};
  std::vector<float> positions{}, normals{}, places{}; ///< 3, 3 and 2 for each vertex
  std::vector<uint32_t> triangles{};
  std::map<std::array<long, 3>, uint32_t> known{}; ///< the vertices that there are
  bool has_normals{true}, has_places{true};
};

std::map<std::string, Material> read_materials(const std::filesystem::path &path) {
  std::map<std::string, Material> materials;
  Material *material = nullptr;
  std::ifstream file(path);
  for (std::string line, word; std::getline(file, line);) {
    std::istringstream words(line);
    words >> word;
    if (words.fail())
      continue;
    if (word == "newmtl" && words >> word)
      material = &materials[word];
    else if (material == nullptr)
      continue;
    else if (word == "Kd")
      words >> material->color[0] >> material->color[1] >> material->color[2];
    else if (word == "map_Kd")
      words >> material->picture;
    else if (word == "map_d")
      material->with_holes = true;
  }
  return materials;
}

/// One corner of a face: "1", "1/2", "1//3" or "1/2/3". They count from 1, or back from the last.
/// @return Which position, place on the picture and normal that is, from 0, or -1 for none.
std::array<long, 3> corner_of(const std::string &word, const std::array<size_t, 3> &counts) {
  std::array<long, 3> corner{-1, -1, -1};
  const char *at = word.c_str();
  for (size_t i = 0; i < 3; i++) {
    char *end = nullptr;
    const long number = std::strtol(at, &end, 10), count = static_cast<long>(counts[i]);
    if (number > 0 && number <= count)
      corner[i] = number - 1;
    else if (number < 0 && number >= -count)
      corner[i] = count + number;
    if (*end != '/')
      break;
    at = end + 1;
  }
  return corner;
}

/// The parts of a .glb file: a text that says what the bytes are.
class Glb {
public:
  /// @return The number of the view of these bytes.
  size_t add(const void *bytes, size_t size) {
    const size_t begin = data_.size();
    data_.resize((begin + size + 3) / 4 * 4);
    std::memcpy(data_.data() + begin, bytes, size);
    append(views_, "{\"buffer\":0,\"byteOffset\":" + std::to_string(begin) +
                       ",\"byteLength\":" + std::to_string(size) + "}");
    return views_count_++;
  }
  /// @return The number of the accessor of these numbers.
  template <typename T> size_t add(const std::vector<T> &numbers, size_t each) {
    static constexpr std::array<const char *, 4> kTypes{"", "SCALAR", "VEC2", "VEC3"};
    const size_t view = add(numbers.data(), numbers.size() * sizeof(T));
    append(accessors_, "{\"bufferView\":" + std::to_string(view) +
                           ",\"componentType\":" + (std::is_same_v<T, float> ? "5126" : "5125") +
                           ",\"count\":" + std::to_string(numbers.size() / each) + ",\"type\":\"" +
                           kTypes[each] + "\"}");
    return accessors_count_++;
  }
  static void append(std::string &list, const std::string &one) {
    list += (list.empty() ? "" : ",") + one;
  }

  std::vector<uint8_t> file(const std::string &rest) const {
    std::string text = "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":" +
                       std::to_string(data_.size()) + "}],\"bufferViews\":[" + views_ +
                       "],\"accessors\":[" + accessors_ + "]," + rest + "}";
    text.resize((text.size() + 3) / 4 * 4, ' ');
    std::vector<uint8_t> all;
    all.reserve(28 + text.size() + data_.size());
    const auto put = [&](size_t number) {
      for (int i = 0; i < 4; i++)
        all.push_back(static_cast<uint8_t>(number >> (8 * i)));
    };
    put(0x46546c67); // "glTF"
    put(2);
    put(28 + text.size() + data_.size());
    put(text.size());
    put(0x4e4f534a); // "JSON"
    all.insert(all.end(), text.begin(), text.end());
    put(data_.size());
    put(0x004e4942); // "BIN"
    all.insert(all.end(), data_.begin(), data_.end());
    return all;
  }

private:
  std::vector<uint8_t> data_{};
  std::string views_{}, accessors_{};
  size_t views_count_{0}, accessors_count_{0};
};
} // namespace

std::vector<uint8_t> glb_of_obj(const std::filesystem::path &path) {
  std::ifstream file(path);
  std::vector<std::array<float, 3>> positions, normals;
  std::vector<std::array<float, 2>> places;
  std::map<std::string, Material> materials;
  std::vector<Piece> pieces(1);
  for (std::string line, word; std::getline(file, line);) {
    std::istringstream words(line);
    words >> word;
    if (words.fail())
      continue;
    if (word == "v") {
      auto &[x, y, z] = positions.emplace_back();
      words >> x >> y >> z;
    } else if (word == "vn") {
      auto &[x, y, z] = normals.emplace_back();
      words >> x >> y >> z;
    } else if (word == "vt") {
      auto &[u, v] = places.emplace_back();
      words >> u >> v;
    } else if (word == "mtllib" && words >> word) {
      materials.merge(read_materials(path.parent_path() / word));
    } else if (word == "usemtl" && words >> word) {
      const auto found = std::find_if(pieces.begin(), pieces.end(),
                                      [&](const Piece &piece) { return piece.material == word; });
      if (found != pieces.end()) {
        std::iter_swap(found, std::prev(pieces.end())); // the last one is what faces go to
      } else {
        pieces.emplace_back().material = word;
      }
    } else if (word == "f") {
      Piece &piece = pieces.back();
      std::vector<uint32_t> face;
      bool good = true;
      while (words >> word) {
        const auto corner = corner_of(word, {positions.size(), places.size(), normals.size()});
        const auto [position, place, normal] = corner;
        if (position < 0) {
          good = false;
          break;
        }
        const auto [known, is_new] =
            piece.known.try_emplace(corner, static_cast<uint32_t>(piece.known.size()));
        face.push_back(known->second);
        if (!is_new)
          continue;
        const auto at = [](const auto &list, long i) { return list[static_cast<size_t>(i)]; };
        const auto p = at(positions, position);
        piece.positions.insert(piece.positions.end(), p.begin(), p.end());
        const auto n = normal < 0 ? std::array<float, 3>{} : at(normals, normal);
        piece.normals.insert(piece.normals.end(), n.begin(), n.end());
        piece.has_normals = piece.has_normals && normal >= 0;
        const auto t = place < 0 ? std::array<float, 2>{} : at(places, place);
        piece.places.insert(piece.places.end(), {t[0], 1 - t[1]}); // from the top in a .glb
        piece.has_places = piece.has_places && place >= 0;
      }
      for (size_t i = 2; good && i < face.size(); i++)
        piece.triangles.insert(piece.triangles.end(), {face[0], face[i - 1], face[i]});
    }
  }

  Glb glb;
  std::string primitives, looks, images, textures;
  size_t looks_count = 0, images_count = 0;
  for (const auto &piece : pieces) {
    if (piece.triangles.empty())
      continue;
    std::string attributes = "\"POSITION\":" + std::to_string(glb.add(piece.positions, 3));
    if (piece.has_normals)
      attributes += ",\"NORMAL\":" + std::to_string(glb.add(piece.normals, 3));
    if (piece.has_places)
      attributes += ",\"TEXCOORD_0\":" + std::to_string(glb.add(piece.places, 2));
    Glb::append(primitives, "{\"attributes\":{" + attributes +
                                "},\"indices\":" + std::to_string(glb.add(piece.triangles, 1)) +
                                ",\"material\":" + std::to_string(looks_count++) + "}");

    // the colors of a .glb are amounts of light. An .obj does not tell what has two sides
    const auto &material = materials[piece.material];
    std::string color;
    for (const float part : material.color)
      color += std::to_string(std::pow(std::clamp(part, 0.0f, 1.0f), 2.2f)) + ",";
    std::string look = "{\"doubleSided\":true,\"alphaMode\":\"" +
                       std::string(material.with_holes ? "MASK" : "OPAQUE") +
                       "\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[" + color + "1]";
    if (!material.picture.empty()) {
      const auto picture = path.parent_path() / material.picture;
      if (const auto bytes = read_file(picture); !bytes.empty()) {
        auto kind = picture.extension().string();
        std::transform(kind.begin(), kind.end(), kind.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        Glb::append(images,
                    "{\"bufferView\":" + std::to_string(glb.add(bytes.data(), bytes.size())) +
                        ",\"mimeType\":\"image/" + (kind == ".png" ? "png" : "jpeg") + "\"}");
        Glb::append(textures, "{\"source\":" + std::to_string(images_count) + "}");
        look += ",\"baseColorTexture\":{\"index\":" + std::to_string(images_count++) + "}";
      }
    }
    Glb::append(looks, look + "}}");
  }
  if (primitives.empty())
    return {};
  std::string rest = "\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}],"
                     "\"meshes\":[{\"primitives\":[" +
                     primitives + "]}],\"materials\":[" + looks + "]";
  if (!images.empty())
    rest += ",\"images\":[" + images + "],\"textures\":[" + textures + "]";
  return glb.file(rest);
}
