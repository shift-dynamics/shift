#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/geometry/mesh.h"
#include "shift/core/log.h"
#include "shift/core/utility.h"

#ifdef SHIFT_FP_TRAP
#include <fenv.h>
#endif

#include <algorithm>
#include <cmath>
#include <sstream>

#include <assimp/DefaultIOSystem.h>
#include <assimp/Importer.hpp>
#include <assimp/GltfMaterial.h>
#include <assimp/ObjMaterial.h>
#include <assimp/material.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include <json/json.h>

#include <fstream>
#include <map>

namespace shift {
namespace core {
namespace geometry {

bool shift::core::geometry::Mesh::registered_ =
  shift::core::Factory<shift::core::geometry::Base>::get()->RegisterModule(
    "mesh", shift::core::geometry::Mesh::Create);

std::unique_ptr<shift::core::geometry::Mesh>
shift::core::geometry::Mesh::Create() {
  return std::make_unique<shift::core::geometry::Mesh>();
}

void shift::core::geometry::Mesh::DeclareParameters() {
  DeclareParameter("filename", &filenames_,
                   "Specify one or more filenames to load", true);
  DeclareParameter(
    "color_space", &color_space_,
    "color space of material colors in OBJ/MTL files, 'linear' (default, as "
    "written by Blender) or 'srgb'; glTF colors are always linear", false,
                   {"linear", "srgb"});
  DeclareParameter(
    "texture_mapping", &texture_mapping_,
    "how textures are mapped: 'uv' (default) uses the texture coordinates of "
    "the mesh, 'triplanar' projects textures along the body axes, for meshes "
    "without usable texture coordinates", false, {"uv", "triplanar"});
  DeclareParameter("texture_scale", &texture_scale_,
                   "size of one texture tile for triplanar mapping, in model "
                   "length units, defaults to 1",
                   false);
  DeclareParameter("scale", &scale_,
                   "scale factors of the mesh about its origin: [s], or "
                   "[sx, sy, sz] along its x, y and z axes, none zero; a "
                   "negative factor mirrors the mesh across the plane "
                   "perpendicular to that axis. Defaults to [1]. Applied "
                   "before the mesh is placed on the body, e.g. [0.001] for "
                   "a mesh drawn in millimeters, or [1, 1, -1] for the "
                   "mirror image of a mesh in its x-y plane",
                   false)
    .set_row_dim(-1);
}

static float SrgbToLinear(float c) {
  return c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

void shift::core::geometry::Mesh::Load() {

  assert(context_);

  if(color_space_ != "linear" && color_space_ != "srgb") {
    throw shift::core::Exception("Invalid mesh color_space: " + color_space_);
  }
  if(texture_mapping_ != "uv" && texture_mapping_ != "triplanar") {
    throw shift::core::Exception("Invalid mesh texture_mapping: " +
                                 texture_mapping_);
  }
  if(texture_scale_ <= 0.0) {
    throw shift::core::Exception("Mesh texture_scale must be positive");
  }
  if(!scale_.empty() && scale_.size() != 1 && scale_.size() != 3) {
    throw shift::core::Exception("Mesh scale takes one factor or three");
  }
  for(int k = 0; k < 3; k++) {
    scale_xyz_[k] =
      scale_.empty() ? 1.0 : scale_.size() == 1 ? scale_[0] : scale_[k];
    if(!(std::fabs(scale_xyz_[k]) > 0.0)) {
      throw shift::core::Exception("Mesh scale factors must not be zero");
    }
  }

  // resolve the supported files: next to the model file, else in the
  // include directories
  std::vector<std::string> files;
  for(const auto& str : filenames_) {
    const std::string extension = shift::core::utility::GetFileExtension(str);
    if(extension != ".obj" && extension != ".gltf" && extension != ".glb") {
      continue;
    }
    const std::string file = context_->FindFile(str, get_source());
    if(file.empty()) {
      throw shift::core::Exception("File: " + str + " not found");
    }
    files.push_back(file);
  }
  if(files.empty()) {
    throw shift::core::Exception("No file found for mesh");
  }

  // meshes with the same files and options share the imported data, e.g.
  // many bodies of one part
  std::ostringstream key;
  key.precision(17);
  key << color_space_ << "|" << texture_mapping_ << "|" << texture_scale_
      << "|" << scale_xyz_[0] << "," << scale_xyz_[1] << "," << scale_xyz_[2];
  for(const auto& file : files) {
    key << "|" << file;
  }
  if(auto asset = context_->FindMeshAsset(key.str())) {
    asset_ = std::move(asset);
    return;
  }
  auto asset = std::make_shared<MeshAsset>();
  for(const auto& file : files) {
    Import(file, *asset);
  }
  asset_ = asset;
  context_->AddMeshAsset(key.str(), std::move(asset));
}

void shift::core::geometry::Mesh::ScaleDirections(std::vector<float>& d,
                                                  bool tangent) const {
  for(size_t j = 0; j + 2 < d.size(); j += 3) {
    double length = 0.0;
    double v[3];
    for(int k = 0; k < 3; k++) {
      v[k] = tangent ? d[j + k] * scale_xyz_[k] : d[j + k] / scale_xyz_[k];
      length += v[k] * v[k];
    }
    length = std::sqrt(length);
    if(length > 0.0) {
      for(int k = 0; k < 3; k++) {
        d[j + k] = static_cast<float>(v[k] / length);
      }
    }
  }
}

/* the file system of assimp, which notes each file it opens (the mesh file
and those it names, such as an .mtl or a .bin) with Context::RecordFile */
class MeshFileRecorder : public Assimp::IOSystem {
public:
  explicit MeshFileRecorder(shift::core::Context* context)
    : context_(context) {}
  bool Exists(const char* file) const override {
    return files_.Exists(file);
  }
  char getOsSeparator() const override {
    return files_.getOsSeparator();
  }
  Assimp::IOStream* Open(const char* file, const char* mode) override {
    Assimp::IOStream* stream = files_.Open(file, mode);
    if(stream && context_ && mode && mode[0] == 'r') {
      context_->RecordFile(file);
    }
    return stream;
  }
  void Close(Assimp::IOStream* stream) override {
    files_.Close(stream);
  }
  bool ComparePaths(const char* one, const char* second) const override {
    return files_.ComparePaths(one, second);
  }

private:
  shift::core::Context* context_;
  mutable Assimp::DefaultIOSystem files_;
};

/* the "retroreflective" of the extras of each named material of the glTF
file (.gltf, or the JSON chunk of a .glb), which assimp does not import:
the share of the light on a surface of it that its retroreflective
sheeting returns toward where the light came from */
static std::map<std::string, float>
GltfRetroreflective(const std::string& path) {
  std::map<std::string, float> found;
  std::ifstream in(path, std::ios::binary);
  if(!in) {
    return found;
  }
  std::string text((std::istreambuf_iterator<char>(in)),
                   std::istreambuf_iterator<char>());
  if(text.size() >= 20 && text.compare(0, 4, "glTF") == 0) {
    /* a .glb: the header, then the JSON chunk, its length first */
    uint32_t length = 0;
    for(int k = 0; k < 4; k++) {
      length |= uint32_t(uint8_t(text[size_t(12 + k)])) << (8 * k);
    }
    if(20 + size_t(length) > text.size()) {
      return found;
    }
    text = text.substr(20, length);
  }
  Json::Value root;
  Json::CharReaderBuilder builder;
  std::string errors;
  std::istringstream stream(text);
  if(!Json::parseFromStream(builder, stream, &root, &errors)) {
    return found;
  }
  for(const Json::Value& material : root["materials"]) {
    const Json::Value& share = material["extras"]["retroreflective"];
    if(material["name"].isString() && share.isNumeric()) {
      found[material["name"].asString()] = share.asFloat();
    }
  }
  return found;
}

void shift::core::geometry::Mesh::Import(const std::string& file,
                                         MeshAsset& asset) const {
  const std::string extension = shift::core::utility::GetFileExtension(file);
  const bool gltf = extension == ".gltf" || extension == ".glb";
  Assimp::Importer importer;
  importer.SetIOHandler(new MeshFileRecorder(context_)); // owned by importer

// temporarily disable floating point divide by zero exception handling
// in Assimp loading
#ifdef SHIFT_FP_TRAP
#ifdef __APPLE__
  // TODO find fedisableexcept equivalent for Apple
#elif __linux__
  const int enabled_fe = fedisableexcept(FE_DIVBYZERO);
#endif
#endif
  const aiScene* scene = nullptr;
  try {
    scene = importer.ReadFile(
      file, aiProcess_CalcTangentSpace | aiProcess_Triangulate |
              aiProcess_JoinIdenticalVertices | aiProcess_SortByPType |
              aiProcess_PreTransformVertices);
  } catch(shift::core::Exception& e) {
    SHIFT_WARNING(e.what());
    SHIFT_WARNING("Problem detected loading: " + file);
  }
#ifdef SHIFT_FP_TRAP
#ifdef __APPLE__
  // TODO find feenableexcept equivalent for Apple
#elif __linux__
  // restore the trap only if it was enabled on entry
  if(enabled_fe != -1) {
    feenableexcept(enabled_fe & FE_DIVBYZERO);
  }
#endif
#endif

  if(!scene) {
    SHIFT_WARNING("Failed importing mesh: " + file);
    throw shift::core::Exception(importer.GetErrorString());
  }

  // material indices are local to each file; offset them into
  // the asset materials, which accumulate materials across all files
  const int material_offset = static_cast<int>(asset.material_data.size());
  for(size_t i = 0; i < scene->mNumMeshes; i++) {
    shift::gui::MeshData mesh_data;

    mesh_data.vertices.resize(3 * scene->mMeshes[i]->mNumVertices);
    for(size_t j = 0; j < scene->mMeshes[i]->mNumVertices; j++) {
      mesh_data.vertices[3 * j + 0] =
        scale_xyz_[0] * scene->mMeshes[i]->mVertices[j].x;
      mesh_data.vertices[3 * j + 1] =
        scale_xyz_[1] * scene->mMeshes[i]->mVertices[j].y;
      mesh_data.vertices[3 * j + 2] =
        scale_xyz_[2] * scene->mMeshes[i]->mVertices[j].z;
    }

    if(scene->mMeshes[i]->HasNormals()) {
      mesh_data.normals.resize(3 * scene->mMeshes[i]->mNumVertices);
      for(size_t j = 0; j < scene->mMeshes[i]->mNumVertices; j++) {
        mesh_data.normals[3 * j + 0] = scene->mMeshes[i]->mNormals[j].x;
        mesh_data.normals[3 * j + 1] = scene->mMeshes[i]->mNormals[j].y;
        mesh_data.normals[3 * j + 2] = scene->mMeshes[i]->mNormals[j].z;
      }
    }

    if(scene->mMeshes[i]->HasTangentsAndBitangents()) {
      mesh_data.tangents.resize(3 * scene->mMeshes[i]->mNumVertices);
      for(size_t j = 0; j < scene->mMeshes[i]->mNumVertices; j++) {
        mesh_data.tangents[3 * j + 0] = scene->mMeshes[i]->mTangents[j].x;
        mesh_data.tangents[3 * j + 1] = scene->mMeshes[i]->mTangents[j].y;
        mesh_data.tangents[3 * j + 2] = scene->mMeshes[i]->mTangents[j].z;
      }

      mesh_data.bitangents.resize(3 * scene->mMeshes[i]->mNumVertices);
      for(size_t j = 0; j < scene->mMeshes[i]->mNumVertices; j++) {
        mesh_data.bitangents[3 * j + 0] = scene->mMeshes[i]->mBitangents[j].x;
        mesh_data.bitangents[3 * j + 1] = scene->mMeshes[i]->mBitangents[j].y;
        mesh_data.bitangents[3 * j + 2] = scene->mMeshes[i]->mBitangents[j].z;
      }
    }
    const bool mirrored = scale_xyz_[0] * scale_xyz_[1] * scale_xyz_[2] < 0.0;
    if(mirrored || scale_xyz_[0] != scale_xyz_[1] ||
       scale_xyz_[1] != scale_xyz_[2]) {
      // under a scale S, directions in the surface (tangents) go to S t and
      // normals to S^-1 n, each normalized again
      ScaleDirections(mesh_data.normals, false);
      ScaleDirections(mesh_data.tangents, true);
      ScaleDirections(mesh_data.bitangents, true);
    }

    if(scene->mMeshes[i]->mTextureCoords[0]) {
      mesh_data.texture_coordinates.resize(3 *
                                           scene->mMeshes[i]->mNumVertices);
      for(size_t j = 0; j < scene->mMeshes[i]->mNumVertices; j++) {
        mesh_data.texture_coordinates[3 * j + 0] =
          scene->mMeshes[i]->mTextureCoords[0][j].x;
        mesh_data.texture_coordinates[3 * j + 1] =
          scene->mMeshes[i]->mTextureCoords[0][j].y;
        mesh_data.texture_coordinates[3 * j + 2] =
          scene->mMeshes[i]->mTextureCoords[0][j].z;
      }
    }

    mesh_data.faces.resize(3 * scene->mMeshes[i]->mNumFaces);
    for(size_t j = 0; j < scene->mMeshes[i]->mNumFaces; j++) {
      mesh_data.faces[3 * j + 0] = scene->mMeshes[i]->mFaces[j].mIndices[0];
      mesh_data.faces[3 * j + 1] = scene->mMeshes[i]->mFaces[j].mIndices[1];
      mesh_data.faces[3 * j + 2] = scene->mMeshes[i]->mFaces[j].mIndices[2];
      if(mirrored) {
        // a mirror reverses the winding of the faces
        std::swap(mesh_data.faces[3 * j + 1], mesh_data.faces[3 * j + 2]);
      }
    }

    mesh_data.material_index =
      material_offset + static_cast<int>(scene->mMeshes[i]->mMaterialIndex);
    asset.mesh_data.push_back(mesh_data);
  }

  std::map<std::string, float> retroreflective;
  bool retroreflective_read = false;
  for(size_t i = 0; i < scene->mNumMaterials; i++) {
    aiMaterial* mtl = scene->mMaterials[i];

    shift::gui::MaterialData material_data;
    unsigned int max = 1;
    int ret1;

    float opacity = 1.f;
    ret1 = aiGetMaterialFloatArray(mtl, AI_MATKEY_OPACITY, &opacity, 0);
    if(ret1 == AI_SUCCESS) {
      material_data.opacity = opacity;
    }

    aiColor4D diffuse;
    ret1 = aiGetMaterialColor(mtl, AI_MATKEY_COLOR_DIFFUSE, &diffuse);
    if(ret1 == AI_SUCCESS) {
      material_data.Kd[0] = diffuse.r;
      material_data.Kd[1] = diffuse.g;
      material_data.Kd[2] = diffuse.b;
    }

    aiColor4D ambient;
    ret1 = aiGetMaterialColor(mtl, AI_MATKEY_COLOR_AMBIENT, &ambient);
    if(ret1 == AI_SUCCESS) {
      material_data.Ka[0] = ambient.r;
      material_data.Ka[1] = ambient.g;
      material_data.Ka[2] = ambient.b;
    }

    aiColor4D specular;
    ret1 = aiGetMaterialColor(mtl, AI_MATKEY_COLOR_SPECULAR, &specular);
    if(ret1 == AI_SUCCESS) {
      material_data.Ks[0] = specular.r;
      material_data.Ks[1] = specular.g;
      material_data.Ks[2] = specular.b;
    }

    aiColor4D emissive;
    ret1 = aiGetMaterialColor(mtl, AI_MATKEY_COLOR_EMISSIVE, &emissive);
    if(ret1 == AI_SUCCESS) {
      material_data.Ke[0] = emissive.r;
      material_data.Ke[1] = emissive.g;
      material_data.Ke[2] = emissive.b;
      material_data.Ke[3] = emissive.a;
    }

    float shininess = 0.f;
    ret1 =
      aiGetMaterialFloatArray(mtl, AI_MATKEY_SHININESS, &shininess, &max);
    if(ret1 == AI_SUCCESS) {
      material_data.Ns = shininess;
    }

    float shininess_strength = 0.f;
    ret1 = aiGetMaterialFloatArray(mtl, AI_MATKEY_SHININESS_STRENGTH,
                                   &shininess_strength, &max);
    if(ret1 == AI_SUCCESS) {
      (void)shininess_strength;
      SHIFT_TRACE("shininess_strength: " +
                  std::to_string(shininess_strength));
    }

    float reflectivity = 0.f;
    ret1 = aiGetMaterialFloatArray(mtl, AI_MATKEY_REFLECTIVITY,
                                   &reflectivity, &max);
    if(ret1 == AI_SUCCESS) {
      (void)reflectivity;
      SHIFT_TRACE("reflectivity: " + std::to_string(reflectivity));
    }

    float refracti = 0.f;
    ret1 =
      aiGetMaterialFloatArray(mtl, AI_MATKEY_REFRACTI, &refracti, &max);
    if(ret1 == AI_SUCCESS) {
      (void)refracti;
      SHIFT_TRACE("refraction: " + std::to_string(refracti));
    }

    aiColor4D reflective;
    ret1 = aiGetMaterialColor(mtl, AI_MATKEY_COLOR_REFLECTIVE, &reflective);
    if(ret1 == AI_SUCCESS) {
      (void)reflective;
      SHIFT_TRACE("reflective: " + std::to_string(reflective.r) + " " +
                  std::to_string(reflective.g) + " " +
                  std::to_string(reflective.b) + " " +
                  std::to_string(reflective.a));
    }

    opacity = 0.f;
    ret1 = aiGetMaterialFloatArray(mtl, AI_MATKEY_COLOR_TRANSPARENT,
                                   &opacity, &max);
    if(ret1 == AI_SUCCESS) {
      (void)opacity;
      // std::cout << "  opacity: " << opacity << std::endl;
    }
    // metallic-roughness (glTF, or OBJ with Pm/Pr): the base color is
    // linear by definition
    aiColor4D base_color;
    if(aiGetMaterialColor(mtl, AI_MATKEY_BASE_COLOR, &base_color) ==
       AI_SUCCESS) {
      material_data.Kd[0] = base_color.r;
      material_data.Kd[1] = base_color.g;
      material_data.Kd[2] = base_color.b;
    } else if(!gltf && color_space_ == "srgb") {
      for(auto& k : material_data.Kd) {
        k = SrgbToLinear(k);
      }
    }
    float factor = 0.f;
    if(aiGetMaterialFloat(mtl, AI_MATKEY_METALLIC_FACTOR, &factor) ==
       AI_SUCCESS) {
      material_data.metalness = factor;
    }
    if(aiGetMaterialFloat(mtl, AI_MATKEY_ROUGHNESS_FACTOR, &factor) ==
       AI_SUCCESS) {
      material_data.roughness = factor;
    }
    // texture paths are relative to the mesh file
    const std::string directory = shift::core::utility::GetParentPath(file);
    auto texture = [&](aiTextureType type) -> std::string {
      aiString path;
      if(mtl->GetTextureCount(type) == 0 ||
         mtl->GetTexture(type, 0, &path) != AI_SUCCESS) {
        return "";
      }
      std::string name = path.C_Str();
      if(name.empty()) {
        return "";
      }
      // images inside the file: "*<index>", or the name of an image
      // stored in the file (glTF binary buffers)
      if(const aiTexture* embedded = scene->GetEmbeddedTexture(name.c_str())) {
        const std::string key = file + "#" + name;
        if(!asset.embedded_textures.count(key)) {
          shift::gui::EmbeddedTexture& image = asset.embedded_textures[key];
          image.width = embedded->mWidth;
          image.height = embedded->mHeight;
          const size_t bytes =
            embedded->mHeight == 0
              ? size_t(embedded->mWidth)
              : size_t(embedded->mWidth) * embedded->mHeight * 4;
          const auto* begin =
            reinterpret_cast<const uint8_t*>(embedded->pcData);
          image.data.assign(begin, begin + bytes);
        }
        return key;
      }
      if(name[0] == '*') {
        SHIFT_WARNING("Embedded texture " + name + " not found: " + file);
        return "";
      }
      // a texture built into the viewer, e.g. qrc:/textures/steel_normal.png
      if(shift::core::utility::IsResourcePath(name)) {
        return name;
      }
      std::replace(name.begin(), name.end(), '\\', '/');
      if(name[0] != '/') {
        name = directory + "/" + name;
      }
      if(!shift::core::utility::FileExists(name)) {
        SHIFT_WARNING("Texture not found: " + name);
        return "";
      }
      if(context_) {
        context_->RecordFile(name);
      }
      return name;
    };
    material_data.base_color_map = texture(aiTextureType_BASE_COLOR);
    if(material_data.base_color_map.empty()) {
      material_data.base_color_map = texture(aiTextureType_DIFFUSE);
    }
    material_data.metallic_roughness_map =
      texture(aiTextureType_GLTF_METALLIC_ROUGHNESS);
    if(material_data.metallic_roughness_map.empty() && gltf) {
      // older importers store it as unknown
      material_data.metallic_roughness_map = texture(aiTextureType_UNKNOWN);
    }
    material_data.metallic_map = texture(aiTextureType_METALNESS);
    material_data.roughness_map = texture(aiTextureType_DIFFUSE_ROUGHNESS);
    material_data.normal_map = texture(aiTextureType_NORMALS);
    if(material_data.normal_map.empty()) {
      material_data.normal_map = texture(aiTextureType_NORMAL_CAMERA);
    }
    // normal map strength: OBJ "norm -bm <scale>", glTF normalTexture.scale
    float normal_scale = 1.f;
    if(aiGetMaterialFloat(mtl, AI_MATKEY_OBJ_BUMPMULT_NORMALS(0),
                          &normal_scale) == AI_SUCCESS ||
       aiGetMaterialFloat(mtl,
                          AI_MATKEY_GLTF_TEXTURE_SCALE(aiTextureType_NORMALS,
                                                       0),
                          &normal_scale) == AI_SUCCESS) {
      material_data.normal_scale = normal_scale;
    }
    // glTF alphaMode MASK: leaves and blades of grass cut out of cards
    aiString alpha_mode;
    if(gltf && aiGetMaterialString(mtl, AI_MATKEY_GLTF_ALPHAMODE,
                                   &alpha_mode) == AI_SUCCESS &&
       std::string(alpha_mode.C_Str()) == "MASK") {
      float cutoff = 0.5f;
      aiGetMaterialFloat(mtl, AI_MATKEY_GLTF_ALPHACUTOFF, &cutoff);
      material_data.alpha_cutoff = std::clamp(cutoff, 1e-3f, 1.f);
    }
    // the light a glTF material gives off of itself: emissiveFactor times
    // KHR_materials_emissive_strength
    aiColor4D own_light;
    if(gltf && aiGetMaterialColor(mtl, AI_MATKEY_COLOR_EMISSIVE,
                                  &own_light) == AI_SUCCESS) {
      float strength = 1.f;
      aiGetMaterialFloat(mtl, AI_MATKEY_EMISSIVE_INTENSITY, &strength);
      const float color[3] = {own_light.r, own_light.g, own_light.b};
      for(int k = 0; k < 3; k++) {
        material_data.emissive[k] =
          std::max(color[k], 0.f) * std::max(strength, 0.f);
      }
    }
    // retroreflective sheeting (signs, markers), from the glTF's extras
    if(gltf) {
      if(!retroreflective_read) {
        retroreflective = GltfRetroreflective(file);
        retroreflective_read = true;
      }
      aiString name;
      if(aiGetMaterialString(mtl, AI_MATKEY_NAME, &name) == AI_SUCCESS) {
        const auto share = retroreflective.find(name.C_Str());
        if(share != retroreflective.end()) {
          material_data.retroreflective = std::clamp(share->second, 0.f, 1.f);
        }
      }
    }
    material_data.triplanar = texture_mapping_ == "triplanar";
    material_data.texture_scale = static_cast<float>(texture_scale_);

    asset.material_data.push_back(material_data);
  }
  SHIFT_INFO("Loaded mesh: " + file);
}

} // namespace geometry
} // namespace core
} // namespace shift
