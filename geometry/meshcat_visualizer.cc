#include "drake/geometry/meshcat_visualizer.h"

#include <algorithm>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include <fmt/format.h>

#include "drake/common/extract_double.h"
#include "drake/common/overloaded.h"
#include "drake/common/text_logging.h"
#include "drake/geometry/meshcat_graphviz.h"
#include "drake/geometry/meshcat_internal.h"
#include "drake/geometry/proximity/polygon_to_triangle_mesh.h"
#include "drake/geometry/proximity/volume_to_surface_mesh.h"
#include "drake/geometry/utilities.h"
#include "drake/systems/framework/bus_value.h"

namespace drake {
namespace geometry {
namespace {

/* Tracks the meaning of each element of the Meshcat scene tree that a
MeshcatVisualizer populates, so that we can detect when two semantically
different things (e.g., the frame of a body named "a" in the default model
instance and the model instance named "a") would share a single Meshcat path.

Every element is one of a few kinds. A frame or geometry element is owned by
its FrameId or GeometryId. A scope element (e.g., the model instance "m" in the
path "m/body") has no owner; it merely groups its children, so any number of
frames or geometries can share it. */
class MeshcatPathRegistry {
 public:
  enum class Kind { kScope, kFrame, kGeometry };

  struct Claim {
    Kind kind{};
    std::variant<std::monostate, FrameId, GeometryId> owner;
    // A human-readable description used in warnings, e.g., "frame 'm::a'".
    std::string description;
  };

  /* The outcome of a failed claim. */
  struct Collision {
    // The path at which the collision occurred (`relative_path` or one of its
    // ancestors).
    std::string path;
    // The claim that already occupies `path`.
    Claim existing;
  };

  /* Claims the path formed by appending `relative_path` to `base`. The final
  segment of `relative_path` is claimed as `leaf` and each intermediate segment
  is claimed as a scope. Empty segments (e.g., from "a//b") are ignored, just as
  Meshcat ignores them.

  The claim succeeds if, for every segment, the path is either unclaimed or
  already claimed compatibly: scopes are compatible with scopes, and frames or
  geometries are compatible only with themselves (same kind and owner). On
  success, all segments are recorded and the full path is written to
  `claimed_path` (if not null). On failure, nothing is recorded and the first
  collision is returned. */
  std::optional<Collision> TryClaim(std::string_view base,
                                    std::string_view relative_path,
                                    const Claim& leaf,
                                    std::string* claimed_path = nullptr) {
    // Build the path of each segment.
    std::vector<std::string> paths;
    std::string path(base);
    while (!relative_path.empty()) {
      const size_t loc = internal::FindMeshcatPathSeparator(relative_path);
      const std::string_view segment = relative_path.substr(0, loc);
      if (!segment.empty()) {
        path = fmt::format("{}/{}", path, segment);
        paths.push_back(path);
      }
      if (loc == std::string_view::npos) break;
      relative_path.remove_prefix(loc + 1);
    }
    if (paths.empty()) {
      // The name has no non-empty segments (e.g., "::"); it would resolve to
      // `base` itself.
      return Collision{
          .path = std::string(base),
          .existing = Claim{.kind = Kind::kScope,
                            .owner = std::monostate{},
                            .description = "its parent (its name is empty)"}};
    }

    const Claim scope{.kind = Kind::kScope,
                      .owner = std::monostate{},
                      .description = "the scope of " + leaf.description};
    // Check every segment before recording any of them.
    for (size_t i = 0; i < paths.size(); ++i) {
      const Claim& wanted = (i + 1 == paths.size()) ? leaf : scope;
      const auto iter = claims_.find(paths[i]);
      if (iter != claims_.end() && !AreCompatible(iter->second, wanted)) {
        return Collision{.path = paths[i], .existing = iter->second};
      }
    }
    for (size_t i = 0; i < paths.size(); ++i) {
      const Claim& wanted = (i + 1 == paths.size()) ? leaf : scope;
      claims_.emplace(paths[i], wanted);
    }
    if (claimed_path != nullptr) {
      *claimed_path = paths.back();
    }
    return std::nullopt;
  }

 private:
  static bool AreCompatible(const Claim& a, const Claim& b) {
    return a.kind == b.kind && (a.kind == Kind::kScope || a.owner == b.owner);
  }

  std::map<std::string, Claim> claims_;
};

}  // namespace

template <typename T>
MeshcatVisualizer<T>::MeshcatVisualizer(
    std::shared_ptr<Meshcat> meshcat, MeshcatVisualizerParams params,
    std::map<FrameId, MeshcatVisualizerSurfaceVelocityData> surface_data)
    : systems::LeafSystem<T>(systems::SystemTypeTag<MeshcatVisualizer>{}),
      meshcat_(std::move(meshcat)),
      surface_velocity_data_(std::move(surface_data)),
      params_(std::move(params)),
      alpha_slider_name_(std::string(params_.prefix + " α")) {
  DRAKE_DEMAND(meshcat_ != nullptr);
  if (!(params_.publish_period >= 0.0)) {
    throw std::runtime_error(fmt::format(
        "MeshcatVisualizer requires a non-negative publish period; {} was "
        "given",
        params_.publish_period));
  }
  if (params_.role == Role::kUnassigned) {
    throw std::runtime_error(
        "MeshcatVisualizer cannot be used for geometries with the "
        "Role::kUnassigned value. Please choose kProximity, kPerception, or "
        "kIllustration");
  }

  if (params_.publish_period > 0) {
    this->DeclarePeriodicPublishEvent(params_.publish_period, 0.0,
                                      &MeshcatVisualizer<T>::UpdateMeshcat);
  } else {
    this->DeclarePerStepPublishEvent(&MeshcatVisualizer<T>::UpdateMeshcat);
  }
  this->DeclareForcedPublishEvent(&MeshcatVisualizer<T>::UpdateMeshcat);

  if (params_.delete_on_initialization_event) {
    this->DeclareInitializationPublishEvent(
        &MeshcatVisualizer<T>::OnInitialization);
  }

  query_object_input_port_ =
      this->DeclareAbstractInputPort("query_object", Value<QueryObject<T>>())
          .get_index();

  surface_displacements_input_port_ =
      this->DeclareAbstractInputPort("surface_displacement",
                                     Value<systems::BusValue>())
          .get_index();

  if (params_.enable_alpha_slider) {
    alpha_value_ = params_.initial_alpha_slider_value;
    meshcat_->AddSlider(alpha_slider_name_, 0.02, 1.0, 0.02, alpha_value_);
  }
}

template <typename T>
template <typename U>
MeshcatVisualizer<T>::MeshcatVisualizer(const MeshcatVisualizer<U>& other)
    : MeshcatVisualizer(other.meshcat_, other.params_,
                        other.surface_velocity_data_) {}

template <typename T>
MeshcatVisualizer<T>::~MeshcatVisualizer() = default;

template <typename T>
void MeshcatVisualizer<T>::Delete() const {
  meshcat_->Delete(params_.prefix);
  version_ = std::nullopt;
}

template <typename T>
std::optional<std::string> MeshcatVisualizer<T>::GetPath(
    FrameId frame_id) const {
  // Nothing is in Meshcat before the first publish or after Delete().
  if (!version_.has_value()) return std::nullopt;
  const auto iter = frame_paths_.find(frame_id);
  if (iter == frame_paths_.end()) return std::nullopt;
  return iter->second;
}

template <typename T>
std::optional<std::string> MeshcatVisualizer<T>::GetPath(
    GeometryId geometry_id) const {
  // Nothing is in Meshcat before the first publish or after Delete().
  if (!version_.has_value()) return std::nullopt;
  const auto iter = geometries_.find(geometry_id);
  if (iter == geometries_.end()) return std::nullopt;
  return iter->second;
}

template <typename T>
MeshcatAnimation* MeshcatVisualizer<T>::StartRecording(
    bool set_transforms_while_recording) {
  if (params_.publish_period > 0.0) {
    meshcat_->StartRecording(1.0 / params_.publish_period,
                             set_transforms_while_recording);
  } else {
    // Per-step updates have no period to derive a frame rate from, so use the
    // default period. It only sets the playback resolution: each
    // transform is recorded at the frame of its simulation time.
    meshcat_->StartRecording(1.0 / MeshcatVisualizerParams{}.publish_period,
                             set_transforms_while_recording);
  }
  return &meshcat_->get_mutable_recording();
}

template <typename T>
void MeshcatVisualizer<T>::StopRecording() {
  meshcat_->StopRecording();
}

template <typename T>
void MeshcatVisualizer<T>::PublishRecording() const {
  meshcat_->PublishRecording();
}

template <typename T>
void MeshcatVisualizer<T>::DeleteRecording() {
  meshcat_->DeleteRecording();
}

template <typename T>
MeshcatAnimation* MeshcatVisualizer<T>::get_mutable_recording() {
  return &meshcat_->get_mutable_recording();
}

template <typename T>
MeshcatVisualizer<T>& MeshcatVisualizer<T>::AddToBuilder(
    systems::DiagramBuilder<T>* builder, const SceneGraph<T>& scene_graph,
    std::shared_ptr<Meshcat> meshcat, MeshcatVisualizerParams params,
    std::map<FrameId, MeshcatVisualizerSurfaceVelocityData> surface_data) {
  return AddToBuilder(builder, scene_graph.get_query_output_port(),
                      std::move(meshcat), std::move(params),
                      std::move(surface_data));
}

template <typename T>
MeshcatVisualizer<T>& MeshcatVisualizer<T>::AddToBuilder(
    systems::DiagramBuilder<T>* builder,
    const systems::OutputPort<T>& query_object_port,
    std::shared_ptr<Meshcat> meshcat, MeshcatVisualizerParams params,
    std::map<FrameId, MeshcatVisualizerSurfaceVelocityData> surface_data) {
  const std::string aspirational_name =
      fmt::format("meshcat_visualizer({})", params.prefix);
  auto& visualizer = *builder->template AddSystem<MeshcatVisualizer<T>>(
      std::move(meshcat), std::move(params), std::move(surface_data));
  if (!builder->HasSubsystemNamed(aspirational_name)) {
    visualizer.set_name(aspirational_name);
  }
  builder->Connect(query_object_port, visualizer.query_object_input_port());
  return visualizer;
}

template <typename T>
systems::EventStatus MeshcatVisualizer<T>::UpdateMeshcat(
    const systems::Context<T>& context) const {
  const auto& query_object =
      query_object_input_port().template Eval<QueryObject<T>>(context);
  const GeometryVersion& current_version =
      query_object.inspector().geometry_version();
  if (!version_.has_value()) {
    // When our current version is null, that means we haven't added any
    // geometry to Meshcat yet, which means we also need to establish our
    // default visibility just prior to sending the geometry.
    meshcat_->SetProperty(params_.prefix, "visible",
                          params_.visible_by_default);
  }
  if (!version_.has_value() ||
      !version_->IsSameAs(current_version, params_.role)) {
    SetObjects(query_object);
    SetAlphas(/* initializing = */ true);
    version_ = current_version;
  }
  SetTransforms(context, query_object);
  BroadcastDeformables(query_object);
  SetSurfaceDisplacements(context);
  if (params_.enable_alpha_slider) {
    double new_alpha_value = meshcat_->GetSliderValue(alpha_slider_name_);
    if (new_alpha_value != alpha_value_) {
      alpha_value_ = new_alpha_value;
      SetAlphas(/* initializing = */ false);
    }
  }
  meshcat_->SetSimulationTime(ExtractDoubleOrThrow(context.get_time()));

  return systems::EventStatus::Succeeded();
}

template <typename T>
void MeshcatVisualizer<T>::RegisterDeformable(
    const QueryObject<T>& query_object, GeometryId deformable_id) const {
  // We should only register after clearing all previously registered
  // deformables; so we should never redundantly register a deformable.
  DRAKE_DEMAND(!dynamic_deformable_geometries_.contains(deformable_id));

  const auto& inspector = query_object.inspector();
  const std::vector<internal::RenderMesh>& render_meshes =
      inspector.GetDrivenRenderMeshes(deformable_id, params_.role);
  const int num_render_meshes = ssize(render_meshes);
  dynamic_deformable_geometries_[deformable_id].reserve(num_render_meshes);

  // GeometryState only supports driven meshes (embedded OBJ with multiple
  // material groups) for the perception role, not illustration. For
  // illustration, RegisterDrivenMesh always produces exactly one mesh from
  // the control-mesh surface. See geometry_state.cc RegisterDrivenMesh and
  // the TODO therein. Remove this demand when illustration driven-mesh
  // support is added and update BroadcastDeformables and its tests.
  DRAKE_DEMAND(num_render_meshes == 1);
  for (int i = 0; i < num_render_meshes; ++i) {
    const Rgba& diffuse_color = render_meshes[i].material.has_value()
                                    ? render_meshes[i].material->diffuse
                                    : params_.default_color;

    dynamic_deformable_geometries_[deformable_id].push_back(
        {internal::MakeTriangleSurfaceMesh(render_meshes[i]), diffuse_color});
  }
}

template <typename T>
void MeshcatVisualizer<T>::BroadcastDeformables(
    const QueryObject<T>& query_object) const {
  for (auto& [deformable_id, colored_meshes] : dynamic_deformable_geometries_) {
    const int num_render_meshes = std::size(colored_meshes);
    const std::string& path = geometries_.at(deformable_id);

    // The driven mesh configurations are inherently double-valued (any
    // derivatives carried by T would be empty), so we discard the scalar type
    // when reporting positions to Meshcat.
    const std::vector<VectorX<T>> vertex_positions =
        query_object.GetDrivenMeshConfigurationsInWorld(deformable_id,
                                                        params_.role);
    DRAKE_DEMAND(std::ssize(vertex_positions) == num_render_meshes);

    for (int i = 0; i < num_render_meshes; ++i) {
      colored_meshes[i].mesh.SetAllPositions(
          internal::convert_to_double(vertex_positions[i]));

      const std::string final_sub_path =
          num_render_meshes == 1 ? path : fmt::format("{}/{}", path, i);
      meshcat_->SetObject(final_sub_path, colored_meshes[i].mesh,
                          colored_meshes[i].diffuse);
    }
    meshcat_->SetTransform(path, math::RigidTransformd::Identity());
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetObjects(
    const QueryObject<T>& query_object) const {
  const auto& inspector = query_object.inspector();
  // Frames registered previously that are not set again here should be deleted.
  std::map<FrameId, std::string> frames_to_delete{};
  dynamic_frames_.swap(frames_to_delete);
  dynamic_deformable_geometries_.clear();  // no need to swap

  // Geometries registered previously that are not set again here should be
  // deleted.
  std::map<GeometryId, std::string> geometries_to_delete{};
  geometries_.swap(geometries_to_delete);

  surface_velocity_geometries_.clear();
  frame_paths_.clear();

  // Two things that mean different things can end up with the same Meshcat
  // path (e.g., a body "a" in the default model instance and a body "b" in the
  // model instance "a" need "a" to be both a frame and a scope). Meshcat can't
  // distinguish them, so we claim each path in the registry before using it.
  // When a claim fails, we warn and omit the claimant (and everything attached
  // to it). Claims are made in a fixed order so the outcome is deterministic:
  // all frames first (in FrameId order, regardless of whether they have any
  // geometry for this visualizer's role, so that every visualizer agrees on
  // which frames are omitted), then geometries (in GeometryId order).
  MeshcatPathRegistry registry;
  const auto warn_about = [this](
                              const MeshcatPathRegistry::Claim& claimant,
                              const MeshcatPathRegistry::Collision& collision) {
    std::string message = fmt::format(
        "MeshcatVisualizer (prefix '{}'): {} cannot be visualized; it requires "
        "the Meshcat path '{}', which is already used by {}. It (and anything "
        "attached to it) will be omitted from the visualization.",
        params_.prefix, claimant.description, collision.path,
        collision.existing.description);
    if (reported_path_collisions_.insert(message).second) {
      log()->warn(message);
    }
  };

  std::vector<FrameId> frame_ids = inspector.GetAllFrameIds();
  std::sort(frame_ids.begin(), frame_ids.end());

  // Pass 1: claim the paths of the frames.
  // TODO(SeanCurtis-TRI): Mimic the full tree structure in SceneGraph.
  // SceneGraph supports arbitrary hierarchies of frames just like Meshcat.
  // This code is arbitrarily flattening it because the current SceneGraph API
  // is insufficient to support walking the tree.
  std::map<FrameId, std::string> frame_paths;
  for (FrameId frame_id : frame_ids) {
    if (frame_id == inspector.world_frame_id()) {
      frame_paths[frame_id] = params_.prefix;
      continue;
    }
    // MultibodyPlant declares frames with SceneGraph using "::". We replace
    // those with `/` here to expose the full tree to Meshcat. Any "/" (or "\")
    // within a name is escaped so that it doesn't introduce spurious nesting.
    const MeshcatPathRegistry::Claim claim{
        .kind = MeshcatPathRegistry::Kind::kFrame,
        .owner = frame_id,
        .description = fmt::format("frame '{}' (from source '{}')",
                                   inspector.GetName(frame_id),
                                   inspector.GetOwningSourceName(frame_id))};
    std::string frame_path;
    if (const auto collision = registry.TryClaim(
            params_.prefix,
            internal::ScopedNameToMeshcatPath(inspector.GetName(frame_id)),
            claim, &frame_path)) {
      warn_about(claim, *collision);
      continue;
    }
    frame_paths[frame_id] = std::move(frame_path);
  }

  // Pass 2: claim the paths of the geometries and send them to Meshcat.
  for (FrameId frame_id : frame_ids) {
    const auto frame_path_iter = frame_paths.find(frame_id);
    if (frame_path_iter == frame_paths.end()) {
      continue;  // The frame was omitted, so are all of its geometries.
    }
    const std::string& frame_path = frame_path_iter->second;

    const MeshcatVisualizerSurfaceVelocityData* surface_velocity_data = nullptr;
    if (const auto it = surface_velocity_data_.find(frame_id);
        it != surface_velocity_data_.end()) {
      surface_velocity_data = &it->second;
    }

    std::vector<GeometryId> geometry_ids =
        inspector.GetGeometries(frame_id, params_.role);
    std::sort(geometry_ids.begin(), geometry_ids.end());

    bool frame_has_any_geometry = false;
    for (GeometryId geom_id : geometry_ids) {
      const GeometryProperties& properties =
          *inspector.GetProperties(geom_id, params_.role);
      if (properties.HasProperty("meshcat", "accepting")) {
        if (properties.GetProperty<std::string>("meshcat", "accepting") !=
            params_.prefix) {
          continue;
        }
      } else if (!params_.include_unspecified_accepting) {
        continue;
      }

      // We'll turn scoped names into meshcat paths.
      const std::string geometry_name =
          internal::TransformGeometryName(geom_id, inspector);
      const Rgba rgba = properties.GetPropertyOrDefault("phong", "diffuse",
                                                        params_.default_color);
      const std::string diffuse_map = properties.GetPropertyOrDefault(
          "phong", "diffuse_map", std::string{});

      // The "object" will typically be the geometry's shape. But, for the
      // proximity role, we prefer, first, the hydroelastic surface if
      // available, or, second, the convex hull. We decide what to send (and
      // therefore where to put it) before claiming its path and sending it.
      std::function<void(const std::string&)> set_object;
      const bool is_a_deformable_geometry =
          inspector.IsDeformableGeometry(geom_id);

      if constexpr (std::is_same_v<T, double>) {
        if (params_.show_hydroelastic) {
          auto maybe_mesh = inspector.maybe_get_hydroelastic_mesh(geom_id);
          std::visit<void>(
              overloaded{
                  [](std::monostate) {},
                  [&](const TriangleSurfaceMesh<double>* mesh) {
                    DRAKE_DEMAND(mesh != nullptr);
                    set_object = [this, mesh, &rgba](const std::string& path) {
                      meshcat_->SetObject(path, *mesh, rgba);
                    };
                  },
                  [&](const VolumeMesh<double>* mesh) {
                    DRAKE_DEMAND(!is_a_deformable_geometry);
                    DRAKE_DEMAND(mesh != nullptr);
                    set_object = [this, mesh, &rgba](const std::string& path) {
                      meshcat_->SetObject(
                          path, ConvertVolumeToSurfaceMesh(*mesh), rgba);
                    };
                  }},
              maybe_mesh);
        }
      }

      // For non-deformables, proximity role favors convex hulls if available.
      if (const PolygonSurfaceMesh<double>* hull = nullptr;
          (!set_object) && (params_.role == Role::kProximity) &&
          (!is_a_deformable_geometry) &&  // Use convex hull for non-deformables
          (hull = inspector.GetConvexHull(geom_id))) {
        set_object = [this, hull, &rgba](const std::string& path) {
          // Convert polygonal surface mesh to triangle surface mesh.
          meshcat_->SetObject(
              path, internal::MakeTriangleFromPolygonMesh(*hull), rgba);
        };
      }

      // Test if this geometry is a deformable geometry that we want to
      // visualize. For now, we only accept deformable geometry imported from
      // a .vtk extension. Deformables are placed in their own sub-tree.
      const bool register_deformable = !set_object && is_a_deformable_geometry;
      if (!set_object && !register_deformable) {
        // Fall back to the geometry's shape.
        set_object = [this, &inspector, geom_id, &rgba,
                      &diffuse_map](const std::string& path) {
          meshcat_->SetObject(path, inspector.GetShape(geom_id), rgba,
                              diffuse_map);
        };
      }

      const MeshcatPathRegistry::Claim claim{
          .kind = MeshcatPathRegistry::Kind::kGeometry,
          .owner = geom_id,
          .description =
              fmt::format("geometry '{}' (from source '{}', on frame '{}')",
                          inspector.GetName(geom_id),
                          inspector.GetOwningSourceName(geom_id),
                          frame_id == inspector.world_frame_id()
                              ? std::string("world")
                              : inspector.GetName(frame_id))};
      std::string path;
      if (const auto collision = registry.TryClaim(
              frame_path,
              register_deformable
                  ? fmt::format("deformable_geometries/{}", geometry_name)
                  : geometry_name,
              claim, &path)) {
        warn_about(claim, *collision);
        continue;
      }

      if (register_deformable) {
        RegisterDeformable(query_object, geom_id);
      } else {
        set_object(path);
      }

      if (!is_a_deformable_geometry) {
        meshcat_->SetTransform(path, inspector.GetPoseInFrame(geom_id));
      }

      geometries_[geom_id] = path;
      geometries_to_delete.erase(geom_id);  // Don't delete this one.
      frame_has_any_geometry = true;

      if (surface_velocity_data != nullptr) {
        const Eigen::Vector3d& axis_B = surface_velocity_data->axis_B;
        // GetPoseInFrame() returns X_FG, but X_BF = I, so we're ok.
        const math::RigidTransformd& X_BG = inspector.GetPoseInFrame(geom_id);
        const Eigen::Vector3d axis_G = X_BG.rotation().inverse() * axis_B;
        meshcat_->SetProperty(
            path, "crawl_axis",
            std::vector<double>{axis_G.x(), axis_G.y(), axis_G.z()});
        surface_velocity_geometries_[geom_id] =
            surface_velocity_data->displacement_signal_name;
      }
    }

    if (frame_has_any_geometry) {
      frame_paths_[frame_id] = frame_path;
    }
    if (frame_has_any_geometry && (frame_id != inspector.world_frame_id())) {
      dynamic_frames_[frame_id] = frame_path;
      frames_to_delete.erase(frame_id);  // Don't delete this one.
    }
  }

  for (const auto& [geom_id, path] : geometries_to_delete) {
    unused(geom_id);
    meshcat_->Delete(path);
  }
  for (const auto& [frame_id, path] : frames_to_delete) {
    unused(frame_id);
    meshcat_->Delete(path);
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetTransforms(
    const systems::Context<T>& context,
    const QueryObject<T>& query_object) const {
  for (const auto& [frame_id, path] : dynamic_frames_) {
    const math::RigidTransformd X_WF =
        internal::convert_to_double(query_object.GetPoseInWorld(frame_id));
    meshcat_->SetTransform(path, X_WF,
                           ExtractDoubleOrThrow(context.get_time()));
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetAlphas(bool initializing) const {
  if (initializing) {
    for (const auto& [_, geo_path] : geometries_) {
      meshcat_->SetProperty(geo_path, "modulated_opacity", alpha_value_);
    }
  } else {
    // The geometries visualized by this visualizer (stored in geometries_) all
    // have a common prefix and for a well-configured visualizer, it is a
    // *unique* prefix. So, we can rely on meshcat's behavior to update all
    // materials in a tree with a single invocation on the root path. This
    // requires that all object instantiations are complete in the visualizer
    // instance.
    meshcat_->SetProperty(params_.prefix, "modulated_opacity", alpha_value_);
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetSurfaceDisplacements(
    const systems::Context<T>& context) const {
  if (surface_velocity_geometries_.empty()) return;
  const double time = ExtractDoubleOrThrow(context.get_time());

  // Push the cumulative crawl_displacement.
  const auto& disp_port =
      this->get_input_port(surface_displacements_input_port_);
  if (!disp_port.HasValue(context)) return;
  const auto& disp_bus = disp_port.template Eval<systems::BusValue>(context);
  for (const auto& [geom_id, displacement_signal_name] :
       surface_velocity_geometries_) {
    const AbstractValue* v = disp_bus.Find(displacement_signal_name);
    // By design, if a surface displacement signal is missing, we expect to see
    // no motion. Therefore, we don't change its "crawl_displacement" property.
    if (v == nullptr) continue;
    meshcat_->SetProperty(geometries_.at(geom_id), "crawl_displacement",
                          v->get_value<double>(), time);
  }
}

template <typename T>
systems::EventStatus MeshcatVisualizer<T>::OnInitialization(
    const systems::Context<T>&) const {
  Delete();
  return systems::EventStatus::Succeeded();
}

template <typename T>
typename systems::LeafSystem<T>::GraphvizFragment
MeshcatVisualizer<T>::DoGetGraphvizFragment(
    const typename systems::LeafSystem<T>::GraphvizFragmentParams& params)
    const {
  internal::MeshcatGraphviz meshcat_graphviz(params_.prefix,
                                             /* subscribe = */ false);
  return meshcat_graphviz.DecorateResult(
      systems::LeafSystem<T>::DoGetGraphvizFragment(
          meshcat_graphviz.DecorateParams(params)));
}

}  // namespace geometry
}  // namespace drake

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::geometry::MeshcatVisualizer);
