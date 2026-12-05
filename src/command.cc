#include <command.h>
#include <fmt/format.h>
#include <robot.h>

#include <algorithm>
#include <deque>
#include <filesystem>
#include <loguru.hpp>
#include <set>
#include <utility>

static void unloadSubtreeModels(const urdf::LinkNodePtr& subtree_root) {
    if (!subtree_root) return;
    std::deque<urdf::LinkNodePtr> deq{subtree_root};
    while (!deq.empty()) {
        auto link = deq.front();
        deq.pop_front();
        for (Model& mod : link->visual_models) {
            UnloadModel(mod);
        }
        link->visual_models.clear();
        for (Model& mod : link->collision_models) {
            UnloadModel(mod);
        }
        link->collision_models.clear();
        for (const auto& j : link->children) {
            if (j && j->child) deq.push_back(j->child);
        }
    }
}

static bool canGenerateModel(const urdf::GeometryType* geom) {
    if (!geom) return false;
    if (const auto* mesh = dynamic_cast<const urdf::Mesh*>(geom)) {
        return !mesh->resolved_path.empty() &&
               std::filesystem::is_regular_file(mesh->resolved_path);
    }
    return true;
}

static Model generateModelSafely(const urdf::GeometryTypePtr& geom) {
    if (!canGenerateModel(geom.get())) return Model{};
    return geom->generateGeometry();
}

template <typename Fn>
static void rebuildPrimitiveModel(Model* mod, bool is_visual, const Shader& shader, Fn&& generate) {
    if (!mod) return;
    const bool has_mat_map =
        mod->materialCount > 0 && mod->materials != nullptr && mod->materials[0].maps != nullptr;
    MaterialMap mat_map{};
    if (has_mat_map) {
        mat_map = mod->materials[0].maps[MATERIAL_MAP_DIFFUSE];
    }
    const Matrix t = mod->transform;

    UnloadModel(*mod);
    *mod = Model{};
    *mod = generate();

    if (mod->materialCount > 0 && mod->materials != nullptr) {
        if (is_visual) {
            mod->materials[0].shader = shader;
            if (has_mat_map && mod->materials[0].maps != nullptr) {
                mod->materials[0].maps[MATERIAL_MAP_DIFFUSE] = mat_map;
            }
        }
    }
    mod->transform = t;
}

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

Model* ModelTarget::model() const {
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

    // A new edit after undo creates a new branch, so the abandoned redo branch
    // can no longer be reached.
    if (current_command_ < executed_commands_.size()) {
        executed_commands_.erase(executed_commands_.begin() + current_command_,
                                 executed_commands_.end());
        // A save point in the abandoned branch is unreachable; treat the branch
        // point as the best available saved state.
        if (save_point_ > current_command_) save_point_ = current_command_;
    }

    for (const auto& command : new_commands_) {
        command->execute();
        executed_commands_.push_back(command);
    }

    current_command_ = executed_commands_.size();
    new_commands_.clear();
}

void CommandBuffer::undo() {
    if (current_command_ == 0) return;

    executed_commands_[current_command_ - 1]->undo();
    current_command_--;
}

void CommandBuffer::redo() {
    if (current_command_ == executed_commands_.size()) return;

    executed_commands_[current_command_]->execute();
    current_command_++;
}

bool CommandBuffer::canUndo() const { return current_command_ > 0; }

bool CommandBuffer::canRedo() const { return current_command_ < executed_commands_.size(); }

bool CommandBuffer::isDirty() const { return current_command_ != save_point_; }

void CommandBuffer::setSavePoint() { save_point_ = current_command_; }

void CommandBuffer::reset() {
    executed_commands_.clear();
    new_commands_.clear();
    current_command_ = 0;
    save_point_ = 0;
}

CreateRobotCommand::CreateRobotCommand(std::shared_ptr<urdf::Robot>& robot, const Shader& shader)
    : robot_(robot), shader_(shader) {}

void CreateRobotCommand::setOnRobotChanged(std::function<void()> on_robot_changed) {
    on_robot_changed_ = std::move(on_robot_changed);
}

void CreateRobotCommand::execute() {
    old_robot_ = robot_;
    urdf::LinkNodePtr root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    robot_ = std::make_shared<urdf::Robot>(root);
    robot_->setShader(shader_);
    if (on_robot_changed_) on_robot_changed_();
}

void CreateRobotCommand::undo() {
    robot_ = old_robot_;
    if (on_robot_changed_) on_robot_changed_();
}

LoadRobotCommand::LoadRobotCommand(std::string filename, std::shared_ptr<urdf::Robot>& robot,
                                   Shader& shader)
    : filename_(std::move(filename)), robot_(robot), shader_(shader) {}

void LoadRobotCommand::setOnError(std::function<void(const std::string&)> on_error) {
    on_error_ = std::move(on_error);
}

const std::string& LoadRobotCommand::error() const { return error_; }

void LoadRobotCommand::setOnRobotChanged(std::function<void()> on_robot_changed) {
    on_robot_changed_ = std::move(on_robot_changed);
}

void LoadRobotCommand::execute() {
    error_.clear();
    if (future_robot_) {
        old_robot_ = robot_;
        robot_ = future_robot_;
        loaded_ = true;
        if (on_robot_changed_) on_robot_changed_();
    } else {
        auto res = urdf::buildRobot(filename_.c_str());
        if (!res) {
            error_ = res.error;
            LOG_F(ERROR, "Failed to load URDF '%s': %s", filename_.c_str(), error_.c_str());
            if (on_error_) on_error_(error_);
            return;
        }
        old_robot_ = robot_;
        robot_ = *res.value;
        robot_->buildGeometry();
        robot_->forwardKinematics();
        robot_->setShader(shader_);
        loaded_ = true;
        if (on_robot_changed_) on_robot_changed_();
    }
}

void LoadRobotCommand::undo() {
    if (!loaded_) return;
    future_robot_ = robot_;
    robot_ = old_robot_;
    loaded_ = false;
    if (on_robot_changed_) on_robot_changed_();
}

JointChangeParentCommand::JointChangeParentCommand(const urdf::JointNodePtr& node,
                                                   const urdf::LinkNodePtr& new_parent,
                                                   const urdf::RobotPtr& robot)
    : joint_(node),
      new_parent_(new_parent),
      old_parent_(node ? node->parent.lock() : nullptr),
      robot_(robot) {}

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

static std::string makeUniqueName(const std::string& base, const std::set<std::string>& existing) {
    if (existing.count(base) == 0) return base;
    for (int i = 1;; ++i) {
        std::string candidate = fmt::format("{}_{}", base, i);
        if (existing.count(candidate) == 0) return candidate;
    }
}

CreateJointCommand::CreateJointCommand(const char* joint_name, urdf::LinkNodePtr& parent,
                                       urdf::RobotPtr& robot)
    : joint_name_(joint_name), parent_(parent), robot_(robot) {}

CreateJointCommand::~CreateJointCommand() {
    if (new_joint_ && !attached_) {
        unloadSubtreeModels(new_joint_->child);
    }
}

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

DeleteJointCommand::DeleteJointCommand(urdf::JointNodePtr joint, urdf::RobotPtr& robot,
                                       urdf::TreeNodePtr& selected_node,
                                       urdf::OriginRawPtr& selected_origin)
    : joint_(std::move(joint)),
      parent_(joint_ ? joint_->parent.lock() : nullptr),
      robot_(robot),
      selected_node_(selected_node),
      selected_origin_(selected_origin),
      position_(0) {}

DeleteJointCommand::~DeleteJointCommand() {
    if (deleted_ && joint_) {
        unloadSubtreeModels(joint_->child);
    }
}

void DeleteJointCommand::execute() {
    if (!parent_ || !joint_) return;
    auto& children = parent_->children;
    auto it = std::find(children.begin(), children.end(), joint_);
    if (it == children.end()) return;
    position_ = static_cast<int>(std::distance(children.begin(), it));
    children.erase(it);
    deleted_ = true;

    selected_node_ = nullptr;
    selected_origin_ = nullptr;

    robot_->forwardKinematics();
}

void DeleteJointCommand::undo() {
    if (!parent_ || !joint_ || !deleted_) return;
    auto& children = parent_->children;
    children.insert(children.begin() + position_, joint_);
    deleted_ = false;

    selected_node_ = joint_;
    selected_origin_ = nullptr;

    robot_->forwardKinematics();
}

CreateNameCommand::CreateNameCommand(TargetResolver resolve_target)
    : resolve_target_(std::move(resolve_target)) {}

CreateNameCommand::CreateNameCommand(std::optional<std::string>& target)
    : CreateNameCommand([&target]() { return &target; }) {}

void CreateNameCommand::execute() {
    if (auto* target = resolve_target_ ? resolve_target_() : nullptr) {
        *target = std::string();
    }
}

void CreateNameCommand::undo() {
    if (auto* target = resolve_target_ ? resolve_target_() : nullptr) {
        *target = std::nullopt;
    }
}

CreateOriginCommand::CreateOriginCommand(TargetResolver resolve_target,
                                         urdf::OriginRawPtr& selected_origin)
    : resolve_target_(std::move(resolve_target)), selected_origin_(selected_origin) {}

CreateOriginCommand::CreateOriginCommand(std::optional<urdf::Origin>& target,
                                         urdf::OriginRawPtr& selected_origin)
    : CreateOriginCommand([&target]() { return &target; }, selected_origin) {}

void CreateOriginCommand::execute() {
    if (auto* target = resolve_target_ ? resolve_target_() : nullptr) {
        *target = urdf::Origin();
        selected_origin_ = &**target;
    }
}

void CreateOriginCommand::undo() {
    if (auto* target = resolve_target_ ? resolve_target_() : nullptr) {
        *target = std::nullopt;
    }
    selected_origin_ = nullptr;
}

CreateAxisCommand::CreateAxisCommand(std::optional<urdf::Axis>& target) : target_(target) {}

void CreateAxisCommand::execute() { target_ = urdf::Axis(); }

void CreateAxisCommand::undo() { target_ = std::nullopt; }

CreateDynamicsCommand::CreateDynamicsCommand(std::optional<urdf::Dynamics>& target)
    : target_(target) {}

void CreateDynamicsCommand::execute() { target_ = urdf::Dynamics(); }

void CreateDynamicsCommand::undo() { target_ = std::nullopt; }

CreateLimitCommand::CreateLimitCommand(std::optional<urdf::Limit>& target) : target_(target) {}

void CreateLimitCommand::execute() { target_ = urdf::Limit(0.0F, 1.0F, 1.0F, 1.0F); }

void CreateLimitCommand::undo() { target_ = std::nullopt; }

CreateMimicCommand::CreateMimicCommand(std::optional<urdf::Mimic>& target) : target_(target) {}

void CreateMimicCommand::execute() { target_ = urdf::Mimic(); }

void CreateMimicCommand::undo() { target_ = std::nullopt; }

CreateCalibrationCommand::CreateCalibrationCommand(std::optional<urdf::Calibration>& target)
    : target_(target) {}

void CreateCalibrationCommand::execute() { target_ = urdf::Calibration(); }

void CreateCalibrationCommand::undo() { target_ = std::nullopt; }

CreateSafetyControllerCommand::CreateSafetyControllerCommand(
    std::optional<urdf::SafetyController>& target)
    : target_(target) {}

void CreateSafetyControllerCommand::execute() { target_ = urdf::SafetyController(); }

void CreateSafetyControllerCommand::undo() { target_ = std::nullopt; }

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
    Model* mod = target_.model();
    if (!geom_target || !mod) return;

    geom_target->type = geom;

    UnloadModel(*mod);
    *mod = generateModelSafely(geom_target->type);

    if (target_.is_visual && mod->materialCount > 0 && mod->materials != nullptr) {
        mod->materials[0].shader = shader_;
    }
    if (target_.is_visual && robot_) {
        robot_->updateMaterial(target_.link);
    }
    if (robot_) {
        robot_->forwardKinematics();
    }
}

void ChangeGeometryCommand::execute() { applyGeometry(new_geometry_); }

void ChangeGeometryCommand::undo() { applyGeometry(old_geometry_); }

CreateInertialCommand::CreateInertialCommand(urdf::LinkNodePtr& link,
                                             urdf::OriginRawPtr& selected_origin)
    : link_(link), selected_origin_(selected_origin) {}

void CreateInertialCommand::execute() {
    link_->link.inertial = urdf::Inertial();
    selected_origin_ = &link_->link.inertial->origin;
}

void CreateInertialCommand::undo() {
    link_->link.inertial = std::nullopt;
    selected_origin_ = nullptr;
}

CreateVisualCommand::CreateVisualCommand(urdf::LinkNodePtr& link, const urdf::RobotPtr& robot,
                                         const Shader& shader, urdf::OriginRawPtr& selected_origin)
    : link_(link), robot_(robot), shader_(shader), selected_origin_(selected_origin) {}

void CreateVisualCommand::execute() {
    if (!link_) return;
    link_->link.visual.push_back(urdf::Visual{
        std::nullopt, std::nullopt, urdf::Geometry{std::make_shared<urdf::Box>()}, std::nullopt});
    Model model = link_->link.visual.back().geometry.type->generateGeometry();
    if (model.materialCount > 0 && model.materials != nullptr) {
        model.materials[0].shader = shader_;
    }
    link_->visual_models.push_back(model);
    selected_origin_ = nullptr;
    if (robot_) {
        robot_->updateMaterial(link_);
        robot_->forwardKinematics();
    }
}

void CreateVisualCommand::undo() {
    if (!link_ || link_->link.visual.empty()) return;
    link_->deleteVisual(static_cast<int>(link_->link.visual.size()) - 1);
    selected_origin_ = nullptr;
}

DeleteVisualCommand::DeleteVisualCommand(urdf::LinkNodePtr& link, int i, urdf::RobotPtr& robot,
                                         urdf::OriginRawPtr& selected_origin)
    : link_(link), i_(i), robot_(robot), selected_origin_(selected_origin) {}

void DeleteVisualCommand::execute() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) >= link_->link.visual.size()) return;
    old_visual_ = link_->link.visual[i_];
    if (static_cast<size_t>(i_) < link_->visual_models.size() &&
        link_->visual_models[i_].materialCount > 0 &&
        link_->visual_models[i_].materials != nullptr) {
        shader_ = link_->visual_models[i_].materials[0].shader;
    } else {
        shader_ = Shader{};
    }
    link_->deleteVisual(i_);
    selected_origin_ = nullptr;
}

void DeleteVisualCommand::undo() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) > link_->link.visual.size()) return;
    link_->link.visual.insert(link_->link.visual.begin() + i_, old_visual_);
    Model model = generateModelSafely(old_visual_.geometry.type);
    if (model.materialCount > 0 && model.materials != nullptr) {
        model.materials[0].shader = shader_;
    }
    link_->visual_models.insert(link_->visual_models.begin() + i_, model);
    selected_origin_ = nullptr;
    if (robot_) {
        robot_->forwardKinematics();
        robot_->updateMaterial(link_);
    }
}

AddCollisionCommand::AddCollisionCommand(urdf::LinkNodePtr& link,
                                         urdf::OriginRawPtr& selected_origin)
    : link_(link), selected_origin_(selected_origin) {}

void AddCollisionCommand::execute() {
    if (!link_) return;
    link_->addCollision();
    selected_origin_ = nullptr;
    urdf::Robot::forwardKinematics(link_);
}

void AddCollisionCommand::undo() {
    if (!link_ || link_->link.collision.empty()) return;
    link_->deleteCollision(static_cast<int>(link_->link.collision.size()) - 1);
    selected_origin_ = nullptr;
}

DeleteCollisionCommand::DeleteCollisionCommand(urdf::LinkNodePtr& link, int i,
                                               urdf::OriginRawPtr& selected_origin)
    : link_(link), i_(i), selected_origin_(selected_origin) {}

void DeleteCollisionCommand::execute() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) >= link_->link.collision.size()) return;
    old_collision_ = link_->link.collision[i_];
    link_->deleteCollision(i_);
    selected_origin_ = nullptr;
}

void DeleteCollisionCommand::undo() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) > link_->link.collision.size()) return;
    link_->link.collision.insert(link_->link.collision.begin() + i_, old_collision_);
    link_->collision_models.insert(link_->collision_models.begin() + i_,
                                   generateModelSafely(old_collision_.geometry.type));
    selected_origin_ = nullptr;
    urdf::Robot::forwardKinematics(link_);
}

AddMaterialCommand::AddMaterialCommand(urdf::RobotPtr& robot, urdf::Material material)
    : robot_(robot), material_(std::move(material)) {}

void AddMaterialCommand::execute() { robot_->getMutableMaterials()[material_.name] = material_; }

void AddMaterialCommand::undo() { robot_->getMutableMaterials().erase(material_.name); }

DeleteMaterialCommand::DeleteMaterialCommand(urdf::RobotPtr& robot, const std::string& name)
    : robot_(robot), name_(name) {}

void DeleteMaterialCommand::execute() {
    auto& materials = robot_->getMutableMaterials();
    auto it = materials.find(name_);
    if (it == materials.end()) {
        deleted_ = false;
        return;
    }
    saved_material_ = it->second;
    materials.erase(it);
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
    if (!deleted_) return;
    robot_->getMutableMaterials()[saved_material_.name] = saved_material_;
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

RenameLinkCommand::RenameLinkCommand(urdf::RobotPtr& robot, urdf::LinkNodePtr link,
                                     const std::string& old_name, const std::string& new_name)
    : robot_(robot), link_(std::move(link)), old_name_(old_name), new_name_(new_name) {}

void RenameLinkCommand::renameLink(const std::string& from, const std::string& to) {
    link_->link.name = to;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& joint) {
        if (joint->joint.parent == from) joint->joint.parent = to;
        if (joint->joint.child == from) joint->joint.child = to;
    });
}

void RenameLinkCommand::execute() { renameLink(old_name_, new_name_); }

void RenameLinkCommand::undo() { renameLink(new_name_, old_name_); }

RenameJointCommand::RenameJointCommand(urdf::RobotPtr& robot, urdf::JointNodePtr joint,
                                       const std::string& old_name, const std::string& new_name)
    : robot_(robot), joint_(std::move(joint)), old_name_(old_name), new_name_(new_name) {}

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

RenameMaterialCommand::RenameMaterialCommand(urdf::RobotPtr& robot, const std::string& old_name,
                                             const std::string& new_name)
    : robot_(robot), old_name_(old_name), new_name_(new_name) {}

void RenameMaterialCommand::renameMaterial(const std::string& from, const std::string& to) {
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

CloneSubtreeCommand::CloneSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr& robot,
                                         const Shader& shader)
    : source_(std::move(source)), robot_(robot), shader_(shader) {}

CloneSubtreeCommand::~CloneSubtreeCommand() {
    if (cloned_joint_ && !attached_) {
        unloadSubtreeModels(cloned_joint_->child);
    }
}

void CloneSubtreeCommand::execute() {
    auto p_joint = source_->parent.lock();
    if (!p_joint) return;
    attach_parent_ = p_joint->parent.lock();
    if (!attach_parent_) return;

    if (cloned_joint_) {
        // Redo reuses the already generated subtree and its GPU resources.
        attach_parent_->children.push_back(cloned_joint_);
    } else {
        cloned_joint_ = urdf::cloneSubtree(source_, attach_parent_, robot_);
        if (!cloned_joint_) return;
        attach_parent_->children.push_back(cloned_joint_);

        // First execution creates models for every cloned node exactly once.
        std::deque<urdf::LinkNodePtr> deq{cloned_joint_->child};
        while (!deq.empty()) {
            auto link = deq.front();
            deq.pop_front();

            for (const auto& vis : link->link.visual) {
                Model model = generateModelSafely(vis.geometry.type);
                if (model.materialCount > 0 && model.materials != nullptr) {
                    model.materials[0].shader = shader_;
                }
                link->visual_models.push_back(model);
            }
            robot_->updateMaterial(link);
            for (const auto& col : link->link.collision) {
                link->collision_models.push_back(generateModelSafely(col.geometry.type));
            }
            for (const auto& j : link->children) {
                deq.push_back(j->child);
            }
        }
    }

    attached_ = true;
    robot_->forwardKinematics();
}

void CloneSubtreeCommand::undo() {
    if (!attached_ || !cloned_joint_ || !attach_parent_) return;
    auto& children = attach_parent_->children;
    auto it = std::find(children.begin(), children.end(), cloned_joint_);
    if (it != children.end()) {
        children.erase(it);
    }
    attached_ = false;
    robot_->forwardKinematics();
}

UpdateGeometryBoxCommand::UpdateGeometryBoxCommand(std::shared_ptr<urdf::Box>& box,
                                                   const Vector3& old_size, ModelTarget target,
                                                   const Shader& shader)
    : new_size_(box->size),
      old_size_(old_size),
      box_(box),
      target_(std::move(target)),
      shader_(shader) {}

void UpdateGeometryBoxCommand::execute() {
    if (!box_) return;
    box_->size = new_size_;
    rebuildPrimitiveModel(target_.model(), target_.is_visual, shader_,
                          [&]() { return box_->generateGeometry(); });
}

void UpdateGeometryBoxCommand::undo() {
    if (!box_) return;
    box_->size = old_size_;
    rebuildPrimitiveModel(target_.model(), target_.is_visual, shader_,
                          [&]() { return box_->generateGeometry(); });
}

UpdateGeometryCylinderCommand::UpdateGeometryCylinderCommand(
    std::shared_ptr<urdf::Cylinder>& cylinder, const float old_radius, const float old_height,
    ModelTarget target, const Shader& shader)
    : new_radius_(cylinder->radius),
      new_length_(cylinder->length),
      old_radius_(old_radius),
      old_length_(old_height),
      cylinder_(cylinder),
      target_(std::move(target)),
      shader_(shader) {}

void UpdateGeometryCylinderCommand::execute() {
    if (!cylinder_) return;
    cylinder_->radius = new_radius_;
    cylinder_->length = new_length_;
    rebuildPrimitiveModel(target_.model(), target_.is_visual, shader_,
                          [&]() { return cylinder_->generateGeometry(); });
}

void UpdateGeometryCylinderCommand::undo() {
    if (!cylinder_) return;
    cylinder_->radius = old_radius_;
    cylinder_->length = old_length_;
    rebuildPrimitiveModel(target_.model(), target_.is_visual, shader_,
                          [&]() { return cylinder_->generateGeometry(); });
}

UpdateGeometrySphereCommand::UpdateGeometrySphereCommand(std::shared_ptr<urdf::Sphere>& sphere,
                                                         const float old_radius, ModelTarget target,
                                                         const Shader& shader)
    : new_radius_(sphere->radius),
      old_radius_(old_radius),
      sphere_(sphere),
      target_(std::move(target)),
      shader_(shader) {}

void UpdateGeometrySphereCommand::execute() {
    if (!sphere_) return;
    sphere_->radius = new_radius_;
    rebuildPrimitiveModel(target_.model(), target_.is_visual, shader_,
                          [&]() { return sphere_->generateGeometry(); });
}

void UpdateGeometrySphereCommand::undo() {
    if (!sphere_) return;
    sphere_->radius = old_radius_;
    rebuildPrimitiveModel(target_.model(), target_.is_visual, shader_,
                          [&]() { return sphere_->generateGeometry(); });
}

UpdateGeometryMeshCommand::UpdateGeometryMeshCommand(std::shared_ptr<urdf::Mesh>& mesh,
                                                     const std::string& new_filename,
                                                     ModelTarget target, urdf::RobotPtr robot,
                                                     const Shader& shader)
    : new_filename_(new_filename),
      old_filename_(mesh->filename),
      old_resolved_path_(mesh->resolved_path),
      mesh_(mesh),
      target_(std::move(target)),
      robot_(std::move(robot)),
      shader_(shader) {}

void UpdateGeometryMeshCommand::applyMesh(const std::string& filename,
                                          const std::string& resolved_path) {
    Model* mod = target_.model();
    if (!mod || !mesh_) return;

    const bool has_mat_map =
        mod->materialCount > 0 && mod->materials != nullptr && mod->materials[0].maps != nullptr;
    MaterialMap mat_map{};
    if (has_mat_map) {
        mat_map = mod->materials[0].maps[MATERIAL_MAP_DIFFUSE];
    }

    mesh_->filename = filename;
    mesh_->resolved_path = resolved_path;

    UnloadModel(*mod);
    *mod = generateModelSafely(mesh_);

    if (target_.is_visual && mod->materialCount > 0 && mod->materials != nullptr) {
        mod->materials[0].shader = shader_;
        if (has_mat_map && mod->materials[0].maps != nullptr) {
            mod->materials[0].maps[MATERIAL_MAP_DIFFUSE] = mat_map;
        }
    }
    if (target_.is_visual && robot_) {
        robot_->updateMaterial(target_.link);
    }
    if (robot_) {
        robot_->forwardKinematics();
    }
}

void UpdateGeometryMeshCommand::execute() {
    const std::string resolved =
        new_filename_.empty()
            ? std::string{}
            : urdf::resolveFilePath(new_filename_, robot_ ? robot_->getUrdfDir() : "");
    applyMesh(new_filename_, resolved);
}

void UpdateGeometryMeshCommand::undo() { applyMesh(old_filename_, old_resolved_path_); }
