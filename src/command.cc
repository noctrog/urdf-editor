#include <command.h>
#include <fmt/format.h>
#include <import_mesh.h>
#include <robot.h>

#include <algorithm>
#include <filesystem>
#include <loguru.hpp>
#include <set>
#include <utility>

// Generates a visual or collision OwnedModel for geom, returning an empty OwnedModel if
// unavailable.
static OwnedModel generateModelSafely(const urdf::GeometryTypePtr& geom, bool is_visual = true) {
    if (!urdf::canGenerateGeometry(geom.get())) return OwnedModel{};
    return is_visual ? geom->generateGeometry() : geom->generateCollisionGeometry();
}

// Assigns shader to every material slot on model when shader is valid (id != 0).
static void applyShaderToModel(Model& model, const Shader& shader) {
    if (model.materials == nullptr || shader.id == 0) return;
    for (int m = 0; m < model.materialCount; ++m) {
        model.materials[m].shader = shader;
    }
}

void rebuildPrimitiveModel(const ModelTarget& target, const Shader& shader,
                           const urdf::GeometryTypePtr& geom, urdf::Robot* robot) {
    OwnedModel* slot = target.model();
    if (!slot || !geom) return;
    // Preserve diffuse color only when no owning Robot is provided (never copy a freed texture ID).
    const bool preserve_color = !robot && (*slot)->materialCount > 0 &&
                                (*slot)->materials != nullptr &&
                                (*slot)->materials[0].maps != nullptr;
    const Color saved_color =
        preserve_color ? (*slot)->materials[0].maps[MATERIAL_MAP_DIFFUSE].color : WHITE;
    const Matrix t = (*slot)->transform;

    OwnedModel replacement = generateModelSafely(geom, target.is_visual);
    *slot = std::move(replacement);

    if ((*slot)->materialCount > 0 && (*slot)->materials != nullptr && target.is_visual) {
        applyShaderToModel(slot->raw(), shader);
        if (robot) {
            robot->updateMaterial(target.link);
        } else if (preserve_color && (*slot)->materials[0].maps != nullptr) {
            (*slot)->materials[0].maps[MATERIAL_MAP_DIFFUSE].color = saved_color;
        }
    }
    (*slot)->transform = t;
}

// Returns true if reparenting joint beneath new_parent would introduce a cycle in the tree.
static bool createsCycle(const urdf::JointNodePtr& joint, const urdf::LinkNodePtr& new_parent) {
    if (!joint || !new_parent) return false;
    urdf::LinkNodePtr cur = new_parent;
    while (cur) {
        if (cur == joint->child) return true;
        auto p_joint = cur->parent.lock();
        if (!p_joint) break;
        if (p_joint == joint) return true;
        cur = p_joint->parent.lock();
    }
    return false;
}

urdf::Geometry* ModelTarget::geometry() const {
    if (!link) return nullptr;
    if (is_visual) {
        return index < link->link.visual.size() ? &link->link.visual[index].geometry : nullptr;
    }
    return index < link->link.collision.size() ? &link->link.collision[index].geometry : nullptr;
}

OwnedModel* ModelTarget::model() const {
    if (!link) return nullptr;
    if (is_visual) {
        return index < link->visual_models.size() ? &link->visual_models[index] : nullptr;
    }
    return index < link->collision_models.size() ? &link->collision_models[index] : nullptr;
}

CommandBuffer::CommandBuffer() : current_command_(0) {}

void CommandBuffer::add(CommandPtr command) {
    if (command) {
        new_commands_.emplace_back(std::move(command));
    }
}

void CommandBuffer::execute() {
    if (new_commands_.empty()) return;

    // Move queued commands out before executing so re-entrant calls cannot replay them.
    auto pending = std::move(new_commands_);
    new_commands_.clear();

    // A new edit after undo creates a new branch, so the abandoned redo branch
    // can no longer be reached.
    if (current_command_ < executed_commands_.size()) {
        executed_commands_.erase(executed_commands_.begin() + current_command_,
                                 executed_commands_.end());
        // A save point in the abandoned branch is now unreachable until the next save.
        if (save_point_ && *save_point_ > current_command_) {
            save_point_.reset();
        }
        merge_open_ = false;
    }

    for (const auto& command : pending) {
        command->execute();
        // Coalesce consecutive edits from the same active widget session unless merging would
        // cross the saved state boundary.
        const bool at_save_point =
            save_point_.has_value() && *save_point_ == executed_commands_.size();
        if (merge_open_ && !executed_commands_.empty() && !at_save_point &&
            executed_commands_.back()->mergeWith(*command)) {
            if (executed_commands_.back()->isNoOp()) {
                executed_commands_.pop_back();
                merge_open_ = false;
            }
        } else {
            executed_commands_.push_back(command);
            merge_open_ = true;
        }
    }

    if (seal_merge_after_execute_) {
        merge_open_ = false;
        seal_merge_after_execute_ = false;
    }

    current_command_ = executed_commands_.size();
    ++revision_;
}

void CommandBuffer::undo() {
    if (current_command_ == 0) return;

    executed_commands_[current_command_ - 1]->undo();
    current_command_--;
    merge_open_ = false;
    seal_merge_after_execute_ = false;
    ++revision_;
}

void CommandBuffer::redo() {
    if (current_command_ == executed_commands_.size()) return;

    executed_commands_[current_command_]->execute();
    current_command_++;
    merge_open_ = false;
    seal_merge_after_execute_ = false;
    ++revision_;
}

bool CommandBuffer::canUndo() const { return current_command_ > 0; }

bool CommandBuffer::canRedo() const { return current_command_ < executed_commands_.size(); }

bool CommandBuffer::isDirty() const {
    return !new_commands_.empty() || !save_point_.has_value() || current_command_ != *save_point_;
}

void CommandBuffer::setSavePoint() {
    save_point_ = current_command_;
    merge_open_ = false;
    seal_merge_after_execute_ = false;
}

void CommandBuffer::reset() {
    executed_commands_.clear();
    new_commands_.clear();
    current_command_ = 0;
    save_point_ = 0;
    merge_open_ = false;
    seal_merge_after_execute_ = false;
    ++revision_;
}

void CommandBuffer::breakMerge() {
    if (new_commands_.empty()) {
        merge_open_ = false;
        seal_merge_after_execute_ = false;
    } else {
        seal_merge_after_execute_ = true;
    }
}

uint64_t CommandBuffer::revision() const { return revision_; }

JointChangeParentCommand::JointChangeParentCommand(urdf::JointNodePtr node,
                                                   urdf::LinkNodePtr new_parent,
                                                   urdf::RobotPtr robot)
    : joint_(std::move(node)),
      new_parent_(std::move(new_parent)),
      old_parent_(joint_ ? joint_->parent.lock() : nullptr),
      robot_(std::move(robot)) {}

void JointChangeParentCommand::execute() {
    auto cur_parent = joint_ ? joint_->parent.lock() : nullptr;
    if (!joint_ || !new_parent_ || !cur_parent || createsCycle(joint_, new_parent_)) {
        applied_ = false;
        return;
    }
    auto it = std::find(cur_parent->children.begin(), cur_parent->children.end(), joint_);
    if (it == cur_parent->children.end()) {
        applied_ = false;
        return;
    }
    old_parent_ = cur_parent;
    old_position_ = static_cast<size_t>(std::distance(cur_parent->children.begin(), it));
    cur_parent->children.erase(it);
    new_parent_->children.push_back(joint_);

    joint_->parent = new_parent_;
    joint_->joint.parent = new_parent_->link.name;
    applied_ = true;
    if (robot_) robot_->forwardKinematics();
}

void JointChangeParentCommand::undo() {
    if (!applied_ || !joint_ || !old_parent_) return;
    auto cur_parent = joint_->parent.lock();
    if (!cur_parent) return;
    auto it = std::find(cur_parent->children.begin(), cur_parent->children.end(), joint_);
    if (it != cur_parent->children.end()) {
        cur_parent->children.erase(it);
    }
    const size_t insert_idx = std::min(old_position_, old_parent_->children.size());
    old_parent_->children.insert(
        old_parent_->children.begin() + static_cast<std::ptrdiff_t>(insert_idx), joint_);

    joint_->parent = old_parent_;
    joint_->joint.parent = old_parent_->link.name;
    applied_ = false;
    if (robot_) robot_->forwardKinematics();
}

// Returns base or a numbered "base_N" variant not present in existing.
static std::string makeUniqueName(const std::string& base, const std::set<std::string>& existing) {
    if (existing.count(base) == 0) return base;
    for (int i = 1;; ++i) {
        std::string candidate = fmt::format("{}_{}", base, i);
        if (existing.count(candidate) == 0) return candidate;
    }
}

CreateJointCommand::CreateJointCommand(const char* joint_name, urdf::LinkNodePtr parent,
                                       urdf::RobotPtr robot)
    : joint_name_(joint_name), parent_(std::move(parent)), robot_(std::move(robot)) {}

void CreateJointCommand::execute() {
    if (!parent_ || !robot_ || attached_) return;

    if (!new_joint_) {
        std::set<std::string> link_names;
        std::set<std::string> joint_names;
        robot_->forEveryLink([&](const urdf::LinkNodePtr& l) { link_names.insert(l->link.name); });
        robot_->forEveryJoint(
            [&](const urdf::JointNodePtr& j) { joint_names.insert(j->joint.name); });

        const std::string resolved_joint_name = makeUniqueName(joint_name_, joint_names);
        const std::string new_link_name = makeUniqueName("new_link", link_names);

        urdf::LinkNodePtr child =
            std::make_shared<urdf::LinkNode>(urdf::Link{new_link_name}, nullptr);

        // The joint and link form an inseparable parent-to-child tree edge.
        new_joint_ = std::make_shared<urdf::JointNode>(
            urdf::JointNode{urdf::Joint(resolved_joint_name.c_str(), parent_->link.name.c_str(),
                                        new_link_name.c_str(), "fixed"),
                            parent_, child});
        child->parent = new_joint_;
    }

    parent_->children.push_back(new_joint_);
    attached_ = true;
    robot_->forwardKinematics();
}

void CreateJointCommand::undo() {
    if (!attached_ || !parent_ || !new_joint_) return;
    auto it = std::find(parent_->children.begin(), parent_->children.end(), new_joint_);
    if (it != parent_->children.end()) {
        parent_->children.erase(it);
    }
    attached_ = false;
    if (robot_) robot_->forwardKinematics();
}

DeleteJointCommand::DeleteJointCommand(urdf::JointNodePtr joint, urdf::RobotPtr robot)
    : joint_(std::move(joint)),
      parent_(joint_ ? joint_->parent.lock() : nullptr),
      robot_(std::move(robot)),
      position_(0) {}

void DeleteJointCommand::execute() {
    if (!parent_ || !joint_) return;
    auto& children = parent_->children;
    auto it = std::find(children.begin(), children.end(), joint_);
    if (it == children.end()) return;
    position_ = static_cast<int>(std::distance(children.begin(), it));
    children.erase(it);
    deleted_ = true;

    if (robot_) robot_->forwardKinematics();
}

void DeleteJointCommand::undo() {
    if (!parent_ || !joint_ || !deleted_) return;
    auto& children = parent_->children;
    children.insert(children.begin() + position_, joint_);
    deleted_ = false;

    // Refresh shared material/texture bindings in case a URDF material changed while detached.
    if (robot_) {
        robot_->updateSubtreeMaterials(joint_->child);
        robot_->forwardKinematics();
    }
}

ChangeGeometryCommand::ChangeGeometryCommand(urdf::GeometryTypePtr old_geometry,
                                             urdf::GeometryTypePtr new_geometry, ModelTarget target,
                                             urdf::RobotPtr robot, Shader shader)
    : old_geometry_(std::move(old_geometry)),
      new_geometry_(std::move(new_geometry)),
      target_(std::move(target)),
      robot_(std::move(robot)),
      shader_(shader) {}

void ChangeGeometryCommand::applyGeometry(const urdf::GeometryTypePtr& geom) {
    urdf::Geometry* geom_target = target_.geometry();
    OwnedModel* slot = target_.model();
    if (!geom_target || !slot) return;

    // Generate replacement before releasing the old model so an exception leaves state intact.
    OwnedModel replacement = generateModelSafely(geom, target_.is_visual);
    if (target_.is_visual) {
        applyShaderToModel(replacement.raw(), shader_);
    }

    geom_target->type = geom;
    *slot = std::move(replacement);

    if (target_.is_visual && robot_) {
        robot_->updateMaterial(target_.link);
    }
    if (robot_) {
        robot_->forwardKinematics();
    }
}

void ChangeGeometryCommand::execute() { applyGeometry(new_geometry_); }

void ChangeGeometryCommand::undo() { applyGeometry(old_geometry_); }

CreateVisualCommand::CreateVisualCommand(urdf::LinkNodePtr link, urdf::RobotPtr robot,
                                         const Shader& shader)
    : link_(std::move(link)), robot_(std::move(robot)), shader_(shader) {}

void CreateVisualCommand::execute() {
    if (!link_) return;
    if (!saved_visual_) {
        saved_visual_ = urdf::Visual{std::nullopt, std::nullopt,
                                     urdf::Geometry{std::make_shared<urdf::Box>()}, std::nullopt};
    }
    link_->link.visual.push_back(*saved_visual_);
    OwnedModel model = generateModelSafely(saved_visual_->geometry.type);
    applyShaderToModel(model.raw(), shader_);
    link_->visual_models.push_back(std::move(model));
    if (robot_) {
        robot_->updateMaterial(link_);
        robot_->forwardKinematics();
    }
}

void CreateVisualCommand::undo() {
    if (!link_ || link_->link.visual.empty()) return;
    saved_visual_ = link_->link.visual.back();
    link_->deleteVisual(static_cast<int>(link_->link.visual.size()) - 1);
}

DeleteVisualCommand::DeleteVisualCommand(urdf::LinkNodePtr link, int i, urdf::RobotPtr robot,
                                         Shader shader)
    : link_(std::move(link)), i_(i), shader_(shader), robot_(std::move(robot)) {}

void DeleteVisualCommand::execute() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) >= link_->link.visual.size()) return;
    old_visual_ = link_->link.visual[i_];
    if (shader_.id == 0 && static_cast<size_t>(i_) < link_->visual_models.size() &&
        link_->visual_models[i_]->materialCount > 0 &&
        link_->visual_models[i_]->materials != nullptr) {
        shader_ = link_->visual_models[i_]->materials[0].shader;
    }
    link_->deleteVisual(i_);
}

void DeleteVisualCommand::undo() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) > link_->link.visual.size()) return;
    link_->link.visual.insert(link_->link.visual.begin() + i_, old_visual_);
    OwnedModel model = generateModelSafely(old_visual_.geometry.type);
    applyShaderToModel(model.raw(), shader_);
    link_->visual_models.insert(link_->visual_models.begin() + i_, std::move(model));
    if (robot_) {
        robot_->forwardKinematics();
        robot_->updateMaterial(link_);
    }
}

AddCollisionCommand::AddCollisionCommand(urdf::LinkNodePtr link,
                                         std::optional<urdf::Collision> initial_collision)
    : link_(std::move(link)), initial_collision_(std::move(initial_collision)) {}

void AddCollisionCommand::execute() {
    if (!link_) return;
    if (!saved_collision_) {
        if (initial_collision_) {
            urdf::Collision col = *initial_collision_;
            if (col.geometry.type) {
                col.geometry.type = urdf::cloneGeometry(col.geometry.type);
            }
            saved_collision_ = std::move(col);
        } else {
            saved_collision_ = urdf::Collision{std::nullopt, std::nullopt,
                                               urdf::Geometry{std::make_shared<urdf::Box>()}};
        }
    }
    link_->link.collision.push_back(*saved_collision_);
    link_->collision_models.push_back(
        generateModelSafely(saved_collision_->geometry.type, /*is_visual=*/false));
    urdf::Robot::forwardKinematics(link_);
}

void AddCollisionCommand::undo() {
    if (!link_ || link_->link.collision.empty()) return;
    saved_collision_ = link_->link.collision.back();
    link_->deleteCollision(static_cast<int>(link_->link.collision.size()) - 1);
}

DeleteCollisionCommand::DeleteCollisionCommand(urdf::LinkNodePtr link, int i)
    : link_(std::move(link)), i_(i) {}

void DeleteCollisionCommand::execute() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) >= link_->link.collision.size()) return;
    old_collision_ = link_->link.collision[i_];
    link_->deleteCollision(i_);
}

void DeleteCollisionCommand::undo() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) > link_->link.collision.size()) return;
    link_->link.collision.insert(link_->link.collision.begin() + i_, old_collision_);
    link_->collision_models.insert(
        link_->collision_models.begin() + i_,
        generateModelSafely(old_collision_.geometry.type, /*is_visual=*/false));
    urdf::Robot::forwardKinematics(link_);
}

AddMaterialCommand::AddMaterialCommand(urdf::RobotPtr robot, urdf::Material material)
    : robot_(std::move(robot)), material_(std::move(material)) {}

void AddMaterialCommand::execute() {
    if (robot_) robot_->getMutableMaterials()[material_.name] = material_;
}

void AddMaterialCommand::undo() {
    if (robot_) robot_->getMutableMaterials().erase(material_.name);
}

DeleteMaterialCommand::DeleteMaterialCommand(urdf::RobotPtr robot, const std::string& name)
    : robot_(std::move(robot)), name_(name) {}

void DeleteMaterialCommand::execute() {
    if (!robot_) {
        deleted_ = false;
        return;
    }
    auto& materials = robot_->getMutableMaterials();
    auto it = materials.find(name_);
    if (it == materials.end()) {
        deleted_ = false;
        return;
    }
    saved_material_ = it->second;
    materials.erase(it);
    robot_->unloadTexture(name_);
    deleted_ = true;
    // Refresh affected links so unresolved material references use the fallback.
    robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
        for (const auto& vis : link->link.visual) {
            if (vis.material_name && *vis.material_name == name_) {
                robot_->updateMaterial(link);
                break;
            }
        }
    });
}

void DeleteMaterialCommand::undo() {
    if (!deleted_ || !robot_) return;
    robot_->getMutableMaterials()[saved_material_.name] = saved_material_;
    robot_->reloadTexture(saved_material_.name);
    deleted_ = false;
    // Restore the material appearance on every visual that references it.
    robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
        for (const auto& vis : link->link.visual) {
            if (vis.material_name && *vis.material_name == name_) {
                robot_->updateMaterial(link);
                break;
            }
        }
    });
}

RenameLinkCommand::RenameLinkCommand(urdf::RobotPtr robot, urdf::LinkNodePtr link,
                                     const std::string& old_name, const std::string& new_name)
    : robot_(std::move(robot)), link_(std::move(link)), old_name_(old_name), new_name_(new_name) {}

void RenameLinkCommand::renameLink(const std::string& from, const std::string& to) {
    if (!robot_ || !link_) return;
    link_->link.name = to;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& joint) {
        if (joint->joint.parent == from) joint->joint.parent = to;
        if (joint->joint.child == from) joint->joint.child = to;
    });
}

void RenameLinkCommand::execute() { renameLink(old_name_, new_name_); }

void RenameLinkCommand::undo() { renameLink(new_name_, old_name_); }

RenameJointCommand::RenameJointCommand(urdf::RobotPtr robot, urdf::JointNodePtr joint,
                                       const std::string& old_name, const std::string& new_name)
    : robot_(std::move(robot)),
      joint_(std::move(joint)),
      old_name_(old_name),
      new_name_(new_name) {}

void RenameJointCommand::renameJoint(const std::string& from, const std::string& to) {
    if (!joint_ || !robot_) return;
    joint_->joint.name = to;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (j->joint.mimic && j->joint.mimic->joint == from) {
            j->joint.mimic->joint = to;
        }
    });
}

void RenameJointCommand::execute() { renameJoint(old_name_, new_name_); }

void RenameJointCommand::undo() { renameJoint(new_name_, old_name_); }

UpdateMaterialTextureCommand::UpdateMaterialTextureCommand(
    urdf::RobotPtr robot, std::string material_name, std::optional<std::string> old_file,
    std::optional<std::string> old_resolved, std::optional<std::string> new_file,
    std::optional<std::string> new_resolved, std::function<void()> post_action)
    : robot_(std::move(robot)),
      material_name_(std::move(material_name)),
      old_file_(std::move(old_file)),
      old_resolved_(std::move(old_resolved)),
      new_file_(std::move(new_file)),
      new_resolved_(std::move(new_resolved)),
      post_action_(std::move(post_action)) {}

void UpdateMaterialTextureCommand::apply(const std::optional<std::string>& file,
                                         const std::optional<std::string>& resolved) {
    if (!robot_) return;
    auto& mats = robot_->getMutableMaterials();
    auto it = mats.find(material_name_);
    if (it == mats.end()) return;
    it->second.texture_file = file;
    it->second.resolved_texture_file = resolved;
    robot_->reloadTexture(material_name_);
    if (post_action_) post_action_();
}

void UpdateMaterialTextureCommand::execute() { apply(new_file_, new_resolved_); }

void UpdateMaterialTextureCommand::undo() { apply(old_file_, old_resolved_); }

RenameMaterialCommand::RenameMaterialCommand(urdf::RobotPtr robot, const std::string& old_name,
                                             const std::string& new_name)
    : robot_(std::move(robot)), old_name_(old_name), new_name_(new_name) {}

void RenameMaterialCommand::renameMaterial(const std::string& from, const std::string& to) {
    if (!robot_) return;
    auto& materials = robot_->getMutableMaterials();
    auto it = materials.find(from);
    if (it == materials.end()) return;

    urdf::Material mat = it->second;
    mat.name = to;
    materials.erase(it);
    materials[to] = mat;
    robot_->renameTexture(from, to);

    robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
        for (auto& vis : link->link.visual) {
            if (vis.material_name && *vis.material_name == from) {
                vis.material_name = to;
            }
        }
        robot_->updateMaterial(link);
    });
}

void RenameMaterialCommand::execute() { renameMaterial(old_name_, new_name_); }

void RenameMaterialCommand::undo() { renameMaterial(new_name_, old_name_); }

AttachSubtreeCommand::AttachSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot,
                                           const Shader& shader)
    : source_(std::move(source)), robot_(std::move(robot)), shader_(shader) {}

void AttachSubtreeCommand::execute() {
    if (attached_ || !robot_) return;

    if (created_joint_) {
        // Redo reattaches the previously created subtree directly to its stored parent.
        if (!attach_parent_) return;
        attach_parent_->children.push_back(created_joint_);
        robot_->updateSubtreeMaterials(created_joint_->child);
    } else {
        if (!source_) return;
        auto p_joint = source_->parent.lock();
        if (!p_joint) return;
        attach_parent_ = p_joint->parent.lock();
        if (!attach_parent_) return;

        created_joint_ = buildSubtree(source_, attach_parent_, robot_);
        if (!created_joint_) return;
        attach_parent_->children.push_back(created_joint_);
        robot_->buildSubtreeGeometry(created_joint_->child, &shader_);
    }

    attached_ = true;
    robot_->forwardKinematics();
}

void AttachSubtreeCommand::undo() {
    if (!attached_ || !created_joint_ || !attach_parent_) return;
    auto& children = attach_parent_->children;
    auto it = std::find(children.begin(), children.end(), created_joint_);
    if (it != children.end()) {
        children.erase(it);
    }
    attached_ = false;
    if (robot_) {
        robot_->forwardKinematics();
    }
}

CloneSubtreeCommand::CloneSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot,
                                         const Shader& shader)
    : AttachSubtreeCommand(std::move(source), std::move(robot), shader) {}

urdf::JointNodePtr CloneSubtreeCommand::buildSubtree(const urdf::LinkNodePtr& source,
                                                     const urdf::LinkNodePtr& attach_parent,
                                                     const urdf::RobotPtr& robot) {
    return urdf::cloneSubtree(source, attach_parent, robot);
}

MirrorSubtreeCommand::MirrorSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot,
                                           const Shader& shader, urdf::MirrorOptions options)
    : AttachSubtreeCommand(std::move(source), std::move(robot), shader),
      options_(std::move(options)) {}

urdf::JointNodePtr MirrorSubtreeCommand::buildSubtree(const urdf::LinkNodePtr& source,
                                                      const urdf::LinkNodePtr& attach_parent,
                                                      const urdf::RobotPtr& robot) {
    return urdf::mirrorSubtree(source, attach_parent, robot, options_);
}

UpdateGeometryMeshCommand::UpdateGeometryMeshCommand(std::shared_ptr<urdf::Mesh> mesh,
                                                     const std::string& new_filename,
                                                     ModelTarget target, urdf::RobotPtr robot,
                                                     const Shader& shader, ModelLoader loader)
    : new_filename_(new_filename),
      old_filename_(mesh ? mesh->filename : ""),
      old_resolved_path_(mesh ? mesh->resolved_path : ""),
      mesh_(std::move(mesh)),
      target_(std::move(target)),
      robot_(std::move(robot)),
      shader_(shader),
      loader_(std::move(loader)) {}

bool UpdateGeometryMeshCommand::replaceMesh(const std::string& filename,
                                            const std::string& resolved_path) {
    OwnedModel* slot = target_.model();
    if (!slot || !mesh_) return false;

    std::error_code ec;
    if (resolved_path.empty() || !std::filesystem::is_regular_file(resolved_path, ec)) {
        LOG_F(WARNING, "Mesh file does not exist: '%s'", resolved_path.c_str());
        return false;
    }

    OwnedModel replacement;
    if (loader_) {
        replacement = loader_(resolved_path, mesh_->scale);
    } else {
        urdf::Mesh candidate(filename.c_str(), resolved_path, mesh_->scale);
        replacement = target_.is_visual ? candidate.generateGeometry()
                                        : candidate.generateCollisionGeometry();
    }

    bool has_geometry = false;
    if (replacement->meshes != nullptr) {
        for (int i = 0; i < replacement->meshCount; ++i) {
            if (replacement->meshes[i].vertexCount > 0) {
                has_geometry = true;
                break;
            }
        }
    }
    const bool has_material = replacement->materialCount > 0 && replacement->materials != nullptr &&
                              replacement->materials[0].maps != nullptr;
    if (!has_geometry || !has_material) {
        LOG_F(WARNING, "Mesh file could not be loaded: '%s'", resolved_path.c_str());
        return false;
    }

    const Matrix transform = (*slot)->transform;
    if (target_.is_visual) {
        applyShaderToModel(replacement.raw(), shader_);
    }
    replacement->transform = transform;

    *slot = std::move(replacement);
    mesh_->filename = filename;
    mesh_->resolved_path = resolved_path;

    if (target_.is_visual && robot_) {
        robot_->updateMaterial(target_.link);
    }
    if (robot_) {
        robot_->forwardKinematics();
    }
    return true;
}

void UpdateGeometryMeshCommand::restoreMetadataAndClearModel(const std::string& filename,
                                                             const std::string& resolved_path) {
    OwnedModel* slot = target_.model();
    if (!slot || !mesh_) return;
    slot->reset();
    mesh_->filename = filename;
    mesh_->resolved_path = resolved_path;
    if (robot_) robot_->forwardKinematics();
}

void UpdateGeometryMeshCommand::execute() {
    if (!ever_applied_) {
        std::string base_dir = robot_ ? robot_->getUrdfDir() : "";
        if (base_dir.empty() && !old_resolved_path_.empty()) {
            base_dir = std::filesystem::path(old_resolved_path_).parent_path().string();
        }
        new_resolved_path_ =
            new_filename_.empty() ? std::string{} : urdf::resolveFilePath(new_filename_, base_dir);
    }
    if (replaceMesh(new_filename_, new_resolved_path_)) {
        applied_ = true;
        ever_applied_ = true;
    } else if (ever_applied_) {
        // Redo after the replacement file disappeared externally: still restore target metadata
        // and clear the stale model so history and dirty-state tracking stay symmetric with undo.
        restoreMetadataAndClearModel(new_filename_, new_resolved_path_);
        applied_ = true;
    } else {
        applied_ = false;
    }
}

void UpdateGeometryMeshCommand::undo() {
    if (!applied_) return;
    if (old_filename_.empty() || !replaceMesh(old_filename_, old_resolved_path_)) {
        restoreMetadataAndClearModel(old_filename_, old_resolved_path_);
    }
    applied_ = false;
}
