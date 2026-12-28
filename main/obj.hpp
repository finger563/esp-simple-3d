#pragma once

#include <cstdint>
#include <filesystem>
#include <vector>

/// Read a model from a Wavefront .obj file, with the .mtl file and the pictures that it names.
/// @return The same as a .glb file, for espp::gltf::Model to load, or nothing if there is no model
///         in it.
std::vector<uint8_t> glb_of_obj(const std::filesystem::path &path);
