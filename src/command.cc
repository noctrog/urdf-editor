#include <command.h>
#include <editor_utils.h>
#include <fmt/format.h>
#include <import_mesh.h>
#include <robot.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <loguru.hpp>
#include <map>
#include <set>
#include <utility>

namespace {

// Assigns shader to every material slot on model when shader is valid (id != 0).
void applyShaderToModel(Model& model, const Shader& shader) {
    if (model.materials == nullptr || shader.id == 0) return;
    for (int m = 0; m < model.materialCount; ++m) {
        model.materials[m].shader = shader;
    }
}

// Returns true when visual edits on link should maintain GPU/mock visual_models slots.
bool shouldSyncVisualGpu(const urdf::RobotPtr& robot, const urdf::LinkNodePtr& link) {
    if (robot && robot->shouldSyncGpu()) return true;
    if (link && !link->visual_models.empty()) return true;
    return !robot && urdf::hasGeometryModelFactory();
}

// Returns true when collision edits on link should maintain GPU/mock collision_models slots.
bool shouldSyncCollisionGpu(const urdf::RobotPtr& robot, const urdf::LinkNodePtr& link) {
    if (robot && robot->shouldSyncGpu()) return true;
    if (link && !link->collision_models.empty()) return true;
    return !robot && urdf::hasGeometryModelFactory();
}

// Returns true when subtree attachment should build GPU/mock models.
bool shouldSyncSubtreeGpu(const urdf::RobotPtr& robot) {
    return robot ? robot->shouldSyncGpu() : urdf::hasGeometryModelFactory();
}

// Returns true if a generated OwnedModel contains at least one non-empty mesh and valid material.
bool hasRenderableGeometry(const OwnedModel& model) {
    bool has_geometry = false;
    if (model->meshes != nullptr) {
        for (int i = 0; i < model->meshCount; ++i) {
            if (model->meshes[i].vertexCount > 0) {
                has_geometry = true;
                break;
            }
        }
    }
    const bool has_material = model->materialCount > 0 && model->materials != nullptr &&
                              model->materials[0].maps != nullptr;
    return has_geometry && has_material;
}

// Returns true if reparenting joint beneath new_parent would introduce a cycle in the tree.
bool createsCycle(const urdf::JointNodePtr& joint, const urdf::LinkNodePtr& new_parent) {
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

// List of (mimic_joint, pre_edit_q) pairs captured before tree or name mutations.
using MimicQSnapshot = std::vector<std::pair<urdf::JointNodePtr, float>>;

// Captures current positions of all mimic joints so undo restores previously dangling followers.
MimicQSnapshot snapshotMimicPositions(const urdf::Robot& robot) {
    MimicQSnapshot saved;
    robot.forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (j->joint.isMimic()) {
            saved.emplace_back(j, j->q);
        }
    });
    return saved;
}

// Restores snapshotted mimic joint positions prior to re-running forward kinematics.
void restoreMimicPositions(MimicQSnapshot& saved) {
    for (const auto& [j, old_q] : saved) {
        if (j) j->q = old_q;
    }
    saved.clear();
}

// Validates that a candidate mimic dependency graph has neither cycles nor finite-float overflow.
std::optional<CommandResult> validateMimicGraph(const std::map<std::string, float>& base_q,
                                                const std::map<std::string, urdf::Mimic>& mimics,
                                                const std::string& cycle_message) {
    enum class EvalState { kOk, kCycle, kOverflow };
    std::function<std::pair<double, EvalState>(const std::string&, std::set<std::string>&)> eval =
        [&](const std::string& name,
            std::set<std::string>& visiting) -> std::pair<double, EvalState> {
        auto mit = mimics.find(name);
        if (mit == mimics.end() || mit->second.joint.empty()) {
            auto qit = base_q.find(name);
            return {qit != base_q.end() ? static_cast<double>(qit->second) : 0.0, EvalState::kOk};
        }
        if (!visiting.insert(name).second) {
            return {0.0, EvalState::kCycle};
        }
        const std::string& target = mit->second.joint;
        if (base_q.count(target) == 0) {
            visiting.erase(name);
            auto qit = base_q.find(name);
            return {qit != base_q.end() ? static_cast<double>(qit->second) : 0.0, EvalState::kOk};
        }
        const auto [target_q, st] = eval(target, visiting);
        visiting.erase(name);
        if (st != EvalState::kOk) {
            return {0.0, st};
        }
        const double eff = static_cast<double>(mit->second.multiplier) * target_q +
                           static_cast<double>(mit->second.offset);
        if (!std::isfinite(eff) || std::abs(eff) > static_cast<double>(FLT_MAX)) {
            return {eff, EvalState::kOverflow};
        }
        return {eff, EvalState::kOk};
    };

    for (const auto& [name, m] : mimics) {
        if (m.joint.empty()) continue;
        std::set<std::string> visiting;
        const auto [eff, st] = eval(name, visiting);
        (void)eff;
        if (st == EvalState::kCycle) {
            return CommandResult::Rejected("cycle", cycle_message);
        }
        if (st == EvalState::kOverflow) {
            return CommandResult::Rejected(
                "invalid_argument",
                fmt::format("Effective mimic position for joint '{}' overflows finite float range.",
                            name));
        }
    }
    return std::nullopt;
}

// Collects joint positions and mimic definitions for every joint inside root_joint's subtree.
void collectSubtreeMimicState(const urdf::JointNodePtr& root_joint,
                              std::map<std::string, float>& base_q,
                              std::map<std::string, urdf::Mimic>& mimics) {
    if (!root_joint) return;
    base_q[root_joint->joint.name] = root_joint->q;
    if (const auto& mimic = root_joint->joint.mimic; mimic && !mimic->joint.empty()) {
        mimics[root_joint->joint.name] = *mimic;
    }
    if (!root_joint->child) return;
    for (const auto& child_j : root_joint->child->children) {
        collectSubtreeMimicState(child_j, base_q, mimics);
    }
}

// Validates that attaching candidate_joint (and its descendants) introduces neither mimic cycles
// nor finite-float overflow on any existing or newly attached mimic follower.
std::optional<CommandResult> validateAttachingSubtreeMimics(
    const urdf::Robot& robot, const urdf::JointNodePtr& candidate_joint,
    const std::string& cycle_message) {
    std::map<std::string, float> base_q;
    std::map<std::string, urdf::Mimic> mimics;
    robot.forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (base_q.count(j->joint.name) == 0) {
            base_q[j->joint.name] = j->q;
            if (const auto& mimic = j->joint.mimic; mimic && !mimic->joint.empty()) {
                mimics[j->joint.name] = *mimic;
            }
        }
    });
    collectSubtreeMimicState(candidate_joint, base_q, mimics);
    return validateMimicGraph(base_q, mimics, cycle_message);
}

// Validates every persisted identifier in a detached subtree before GPU setup or attachment.
std::optional<CommandResult> validateSubtreePersistedNames(const urdf::JointNodePtr& root_joint) {
    if (!root_joint) return std::nullopt;
    std::function<std::optional<CommandResult>(const urdf::JointNodePtr&)> check =
        [&](const urdf::JointNodePtr& jn) -> std::optional<CommandResult> {
        if (!jn) return std::nullopt;
        if (auto msg = editor::validatePersistedNameError(jn->joint.name, "Generated joint name")) {
            return CommandResult::Rejected("invalid_argument", *msg);
        }
        if (jn->child) {
            if (auto msg = editor::validatePersistedNameError(jn->child->link.name,
                                                              "Generated link name")) {
                return CommandResult::Rejected("invalid_argument", *msg);
            }
            for (const auto& vis : jn->child->link.visual) {
                if (vis.name) {
                    if (auto msg = editor::validatePersistedNameError(
                            *vis.name, "Generated visual name", /*allow_empty=*/true)) {
                        return CommandResult::Rejected("invalid_argument", *msg);
                    }
                }
                if (vis.material_name) {
                    if (auto msg = editor::validatePersistedNameError(
                            *vis.material_name, "Generated visual material name")) {
                        return CommandResult::Rejected("invalid_argument", *msg);
                    }
                }
            }
            for (const auto& col : jn->child->link.collision) {
                if (col.name) {
                    if (auto msg = editor::validatePersistedNameError(
                            *col.name, "Generated collision name", /*allow_empty=*/true)) {
                        return CommandResult::Rejected("invalid_argument", *msg);
                    }
                }
            }
            for (const auto& child_j : jn->child->children) {
                if (auto err = check(child_j)) return err;
            }
        }
        return std::nullopt;
    };
    return check(root_joint);
}

// Returns base or a numbered "base_N" variant not present in existing.
std::string makeUniqueName(const std::string& base, const std::set<std::string>& existing) {
    if (existing.count(base) == 0) return base;
    for (int i = 1;; ++i) {
        std::string candidate = fmt::format("{}_{}", base, i);
        if (existing.count(candidate) == 0) return candidate;
    }
}

}  // namespace

void rebuildPrimitiveModel(const ModelTarget& target, const Shader& shader, urdf::Robot* robot) {
    urdf::Geometry* geom = target.geometry();
    OwnedModel* slot = target.model();
    if (!slot || !geom) return;
    // Preserve diffuse color only when no owning Robot is provided (never copy a freed texture ID).
    const bool preserve_color = !robot && (*slot)->materialCount > 0 &&
                                (*slot)->materials != nullptr &&
                                (*slot)->materials[0].maps != nullptr;
    const Color saved_color =
        preserve_color ? (*slot)->materials[0].maps[MATERIAL_MAP_DIFFUSE].color : WHITE;
    const Matrix t = (*slot)->transform;

    OwnedModel replacement = urdf::generateGeometryModel(*geom, target.is_visual);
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

CompoundCommand::CompoundCommand(std::vector<CommandPtr> commands,
                                 std::function<void()> post_action)
    : commands_(std::move(commands)), post_action_(std::move(post_action)) {}

CommandResult CompoundCommand::execute() {
    applied_indices_.clear();
    applied_indices_.reserve(commands_.size());
    auto rollback = [&]() {
        const bool had_applied = !applied_indices_.empty();
        for (auto it = applied_indices_.rbegin(); it != applied_indices_.rend(); ++it) {
            commands_[*it]->undo();
        }
        applied_indices_.clear();
        if (had_applied && post_action_) {
            post_action_();
        }
    };
    try {
        for (size_t i = 0; i < commands_.size(); ++i) {
            if (!commands_[i]) continue;
            CommandResult res = commands_[i]->execute();
            if (res.status == CommandStatus::kRejected) {
                rollback();
                return res;
            }
            if (res.status == CommandStatus::kApplied) {
                applied_indices_.push_back(i);
            }
        }
        if (applied_indices_.empty()) {
            return CommandResult::Unchanged();
        }
        if (post_action_) {
            post_action_();
        }
    } catch (...) {
        rollback();
        throw;
    }
    return CommandResult::Applied();
}

void CompoundCommand::undo() {
    if (applied_indices_.empty()) return;
    for (auto it = applied_indices_.rbegin(); it != applied_indices_.rend(); ++it) {
        commands_[*it]->undo();
    }
    applied_indices_.clear();
    if (post_action_) {
        post_action_();
    }
}

CommandGroup::CommandGroup(std::vector<CommandPtr> applied_commands)
    : commands_(std::move(applied_commands)) {
    applied_indices_.reserve(commands_.size());
    for (size_t i = 0; i < commands_.size(); ++i) {
        if (commands_[i]) applied_indices_.push_back(i);
    }
    applied_ = !applied_indices_.empty();
}

CommandResult CommandGroup::execute() {
    if (applied_) return CommandResult::Unchanged();
    std::vector<size_t> applied_now;
    applied_now.reserve(commands_.size());
    auto rollback = [&]() {
        for (auto it = applied_now.rbegin(); it != applied_now.rend(); ++it) {
            commands_[*it]->undo();
        }
        applied_now.clear();
    };
    try {
        for (size_t i = 0; i < commands_.size(); ++i) {
            if (!commands_[i]) continue;
            CommandResult res = commands_[i]->execute();
            if (res.status == CommandStatus::kRejected) {
                rollback();
                return res;
            }
            if (res.status == CommandStatus::kApplied) {
                applied_now.push_back(i);
            }
        }
    } catch (...) {
        rollback();
        throw;
    }
    applied_indices_ = std::move(applied_now);
    applied_ = !applied_indices_.empty();
    return applied_ ? CommandResult::Applied() : CommandResult::Unchanged();
}

void CommandGroup::undo() {
    if (!applied_) return;
    for (auto it = applied_indices_.rbegin(); it != applied_indices_.rend(); ++it) {
        if (commands_[*it]) commands_[*it]->undo();
    }
    applied_indices_.clear();
    applied_ = false;
}

SetJointMimicCommand::SetJointMimicCommand(urdf::JointNodePtr joint,
                                           std::optional<urdf::Mimic> old_mimic,
                                           std::optional<urdf::Mimic> new_mimic,
                                           urdf::RobotPtr robot, bool run_fk)
    : joint_(std::move(joint)),
      old_mimic_(std::move(old_mimic)),
      new_mimic_(std::move(new_mimic)),
      robot_(std::move(robot)),
      run_fk_(run_fk) {}

CommandResult SetJointMimicCommand::execute() {
    if (!joint_) {
        return CommandResult::Rejected("not_found", "Target joint is missing.");
    }
    if (propertyValuesEqual(old_mimic_, new_mimic_) &&
        propertyValuesEqual(joint_->joint.mimic, new_mimic_)) {
        return CommandResult::Unchanged();
    }
    if (robot_ && new_mimic_ && !new_mimic_->joint.empty() &&
        urdf::hasMimicCycle(*robot_, joint_->joint.name, new_mimic_->joint)) {
        return CommandResult::Rejected(
            "cycle", fmt::format("Setting mimic on '{}' -> '{}' creates a mimic cycle.",
                                 joint_->joint.name, new_mimic_->joint));
    }
    saved_q_ = joint_->q;
    joint_->joint.mimic = new_mimic_;
    applied_ = true;
    if (run_fk_ && robot_) {
        robot_->forwardKinematics();
    }
    return CommandResult::Applied();
}

void SetJointMimicCommand::undo() {
    if (!applied_ || !joint_) return;
    joint_->joint.mimic = old_mimic_;
    joint_->q = saved_q_;
    applied_ = false;
    if (run_fk_ && robot_) {
        robot_->forwardKinematics();
    }
}

CommandBuffer::CommandBuffer() : current_command_(0) {}

void CommandBuffer::add(CommandPtr command) {
    if (command) {
        new_commands_.emplace_back(std::move(command));
    }
}

void CommandBuffer::recordApplied(CommandPtr command) {
    // A new applied edit after undo creates a new branch, discarding the abandoned redo branch.
    if (current_command_ < executed_commands_.size()) {
        executed_commands_.erase(
            executed_commands_.begin() + static_cast<std::ptrdiff_t>(current_command_),
            executed_commands_.end());
        if (save_point_ && *save_point_ > current_command_) {
            save_point_.reset();
        }
        merge_open_ = false;
    }

    // Coalesce consecutive edits from the same active widget session unless merging would
    // cross the saved state boundary.
    const bool at_save_point = save_point_.has_value() && *save_point_ == executed_commands_.size();
    if (merge_open_ && !executed_commands_.empty() && !at_save_point &&
        executed_commands_.back()->mergeWith(*command)) {
        if (executed_commands_.back()->isNoOp()) {
            executed_commands_.pop_back();
            merge_open_ = false;
        }
    } else {
        executed_commands_.push_back(std::move(command));
        merge_open_ = true;
    }

    current_command_ = executed_commands_.size();
    ++revision_;
}

CommandResult CommandBuffer::executeNow(CommandPtr command) {
    if (!command) {
        return CommandResult::Rejected("invalid_argument", "Null command.");
    }
    CommandResult res = command->execute();
    if (res.status == CommandStatus::kApplied) {
        recordApplied(std::move(command));
    }
    return res;
}

void CommandBuffer::execute() {
    if (new_commands_.empty()) return;

    // Move queued commands out before executing so re-entrant calls cannot replay them.
    auto pending = std::move(new_commands_);
    new_commands_.clear();

    for (auto& command : pending) {
        CommandResult res = command->execute();
        if (res.status == CommandStatus::kApplied) {
            recordApplied(std::move(command));
        } else if (res.status == CommandStatus::kRejected) {
            LOG_F(WARNING, "Command rejected (%s): %s", res.code.c_str(), res.message.c_str());
        }
    }

    if (seal_merge_after_execute_) {
        merge_open_ = false;
        seal_merge_after_execute_ = false;
    }
}

void CommandBuffer::undo() {
    if (current_command_ == 0) return;

    executed_commands_[current_command_ - 1]->undo();
    current_command_--;
    merge_open_ = false;
    seal_merge_after_execute_ = false;
    ++revision_;
}

CommandResult CommandBuffer::redo() {
    if (current_command_ == executed_commands_.size()) {
        return CommandResult::Unchanged();
    }

    CommandResult res = executed_commands_[current_command_]->execute();
    if (res.status == CommandStatus::kRejected) {
        LOG_F(WARNING, "Redo rejected (%s): %s", res.code.c_str(), res.message.c_str());
        return res;
    }
    current_command_++;
    merge_open_ = false;
    seal_merge_after_execute_ = false;
    ++revision_;
    return CommandResult::Applied();
}

bool CommandBuffer::canUndo() const { return current_command_ > 0; }

bool CommandBuffer::canRedo() const { return current_command_ < executed_commands_.size(); }

size_t CommandBuffer::undoCount() const { return current_command_; }

size_t CommandBuffer::redoCount() const { return executed_commands_.size() - current_command_; }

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

void CommandBuffer::collapseTail(size_t start_index) {
    merge_open_ = false;
    seal_merge_after_execute_ = false;
    if (start_index >= current_command_ || current_command_ - start_index < 2 ||
        current_command_ != executed_commands_.size()) {
        return;
    }
    const size_t old_size = executed_commands_.size();
    // Allocate the replacement CommandGroup before mutating history so any std::bad_alloc leaves
    // executed_commands_ and current_command_ completely intact.
    std::vector<CommandPtr> grouped;
    grouped.reserve(old_size - start_index);
    for (size_t i = start_index; i < old_size; ++i) {
        grouped.push_back(executed_commands_[i]);
    }
    CommandPtr group = std::make_shared<CommandGroup>(std::move(grouped));
    executed_commands_[start_index] = std::move(group);
    executed_commands_.resize(start_index + 1);
    current_command_ = executed_commands_.size();
    if (save_point_) {
        if (*save_point_ == old_size) {
            save_point_ = current_command_;
        } else if (*save_point_ > start_index) {
            save_point_.reset();
        }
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

CommandResult JointChangeParentCommand::execute() {
    auto cur_parent = joint_ ? joint_->parent.lock() : nullptr;
    if (!joint_ || !new_parent_ || !cur_parent) {
        applied_ = false;
        return CommandResult::Rejected("not_found", "Joint or parent link is missing.");
    }
    if (cur_parent == new_parent_) {
        applied_ = false;
        return CommandResult::Unchanged();
    }
    if (createsCycle(joint_, new_parent_)) {
        applied_ = false;
        return CommandResult::Rejected(
            "cycle", fmt::format("Reparenting joint '{}' under '{}' would create a cycle.",
                                 joint_->joint.name, new_parent_->link.name));
    }
    auto it = std::find(cur_parent->children.begin(), cur_parent->children.end(), joint_);
    if (it == cur_parent->children.end()) {
        applied_ = false;
        return CommandResult::Rejected(
            "not_found",
            fmt::format("Joint '{}' is not attached to its parent link.", joint_->joint.name));
    }
    old_parent_ = cur_parent;
    old_position_ = static_cast<size_t>(std::distance(cur_parent->children.begin(), it));
    cur_parent->children.erase(it);
    new_parent_->children.push_back(joint_);

    joint_->parent = new_parent_;
    joint_->joint.parent = new_parent_->link.name;
    applied_ = true;
    if (robot_) robot_->forwardKinematics();
    return CommandResult::Applied();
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

CreateJointCommand::CreateJointCommand(const char* joint_name, urdf::LinkNodePtr parent,
                                       urdf::RobotPtr robot)
    : joint_name_(joint_name ? joint_name : "new_joint"),
      parent_(std::move(parent)),
      robot_(std::move(robot)) {}

CreateJointCommand::CreateJointCommand(urdf::JointNodePtr prebuilt_joint, urdf::LinkNodePtr parent,
                                       urdf::RobotPtr robot, Shader shader)
    : parent_(std::move(parent)),
      new_joint_(std::move(prebuilt_joint)),
      robot_(std::move(robot)),
      shader_(shader) {}

CommandResult CreateJointCommand::execute() {
    if (!parent_ || !robot_) {
        return CommandResult::Rejected("not_found", "Parent link or robot is missing.");
    }
    if (attached_) {
        return CommandResult::Unchanged();
    }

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
        urdf::JointNodePtr candidate = std::make_shared<urdf::JointNode>(
            urdf::JointNode{urdf::Joint(resolved_joint_name.c_str(), parent_->link.name.c_str(),
                                        new_link_name.c_str(), "fixed"),
                            parent_, child});
        child->parent = candidate;
        if (auto err = validateAttachingSubtreeMimics(
                *robot_, candidate,
                fmt::format("Attaching joint '{}' would create a mimic cycle.",
                            candidate->joint.name))) {
            return *err;
        }
        new_joint_ = std::move(candidate);
    } else {
        if (!new_joint_->child) {
            return CommandResult::Rejected("invalid_argument",
                                           "Pre-built joint has no child link.");
        }
        if (auto err = validateAttachingSubtreeMimics(
                *robot_, new_joint_,
                fmt::format("Attaching joint '{}' would create a mimic cycle.",
                            new_joint_->joint.name))) {
            return *err;
        }
        new_joint_->parent = parent_;
        new_joint_->joint.parent = parent_->link.name;
        new_joint_->joint.child = new_joint_->child->link.name;
        new_joint_->child->parent = new_joint_;

        // Prepare GPU models on the detached child before publishing into the robot tree.
        if (shouldSyncSubtreeGpu(robot_)) {
            if (!gpu_built_) {
                robot_->buildSubtreeGeometry(new_joint_->child,
                                             shader_.id != 0 ? &shader_ : nullptr);
                gpu_built_ = true;
            } else {
                robot_->updateSubtreeMaterials(new_joint_->child);
            }
        }
    }

    saved_mimic_q_ = snapshotMimicPositions(*robot_);
    parent_->children.push_back(new_joint_);
    attached_ = true;
    robot_->forwardKinematics();
    return CommandResult::Applied();
}

void CreateJointCommand::undo() {
    if (!attached_ || !parent_ || !new_joint_) return;
    auto it = std::find(parent_->children.begin(), parent_->children.end(), new_joint_);
    if (it != parent_->children.end()) {
        parent_->children.erase(it);
    }
    attached_ = false;
    restoreMimicPositions(saved_mimic_q_);
    if (robot_) robot_->forwardKinematics();
}

DeleteJointCommand::DeleteJointCommand(urdf::JointNodePtr joint, urdf::RobotPtr robot)
    : joint_(std::move(joint)),
      parent_(joint_ ? joint_->parent.lock() : nullptr),
      robot_(std::move(robot)),
      position_(0) {}

CommandResult DeleteJointCommand::execute() {
    if (!parent_ || !joint_) {
        return CommandResult::Rejected("not_found", "Joint or its parent link is missing.");
    }
    auto& children = parent_->children;
    auto it = std::find(children.begin(), children.end(), joint_);
    if (it == children.end()) {
        return CommandResult::Rejected(
            "not_found",
            fmt::format("Joint '{}' is not attached to the robot.", joint_->joint.name));
    }
    position_ = static_cast<int>(std::distance(children.begin(), it));
    children.erase(it);
    deleted_ = true;

    if (robot_) robot_->forwardKinematics();
    return CommandResult::Applied();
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

ChangeGeometryCommand::ChangeGeometryCommand(urdf::Geometry old_geometry,
                                             urdf::Geometry new_geometry, ModelTarget target,
                                             urdf::RobotPtr robot, Shader shader,
                                             bool skip_initial_cpu_mesh_validation)
    : old_geometry_(std::move(old_geometry)),
      new_geometry_(std::move(new_geometry)),
      target_(std::move(target)),
      robot_(std::move(robot)),
      shader_(shader),
      skip_initial_cpu_mesh_validation_(skip_initial_cpu_mesh_validation) {}

CommandResult ChangeGeometryCommand::applyGeometry(const urdf::Geometry& geom, bool validate_mesh,
                                                   bool skip_cpu_mesh_validation) {
    urdf::Geometry* geom_target = target_.geometry();
    if (!geom_target) {
        return CommandResult::Rejected("not_found", "Geometry target index is out of bounds.");
    }

    const auto* mesh = geom.as<urdf::Mesh>();
    const bool must_validate_mesh = validate_mesh && mesh != nullptr && !mesh->filename.empty();

    const bool sync_gpu = target_.is_visual ? shouldSyncVisualGpu(robot_, target_.link)
                                            : shouldSyncCollisionGpu(robot_, target_.link);
    if (sync_gpu) {
        OwnedModel* slot = target_.model();
        if (!slot) {
            return CommandResult::Rejected("not_found", "Render model slot is out of bounds.");
        }
        // Generate replacement before releasing the old model so failures leave state intact.
        OwnedModel replacement = urdf::generateGeometryModel(geom, target_.is_visual);
        if (must_validate_mesh && !hasRenderableGeometry(replacement)) {
            return CommandResult::Rejected("load_failed",
                                           fmt::format("Mesh file '{}' could not be loaded ('{}').",
                                                       mesh->filename, mesh->resolved_path));
        }
        if (target_.is_visual) {
            applyShaderToModel(replacement.raw(), shader_);
        }
        *geom_target = geom;
        *slot = std::move(replacement);
        if (target_.is_visual && robot_) {
            robot_->updateMaterial(target_.link);
        }
    } else {
        if (must_validate_mesh && !skip_cpu_mesh_validation &&
            !urdf::validateCpuMeshFile(mesh->resolved_path)) {
            return CommandResult::Rejected("load_failed",
                                           fmt::format("Mesh file '{}' could not be loaded ('{}').",
                                                       mesh->filename, mesh->resolved_path));
        }
        *geom_target = geom;
    }

    if (robot_) {
        robot_->forwardKinematics();
    }
    return CommandResult::Applied();
}

CommandResult ChangeGeometryCommand::execute() {
    if (const urdf::Geometry* cur = target_.geometry();
        cur && *cur == new_geometry_ && old_geometry_ == new_geometry_) {
        return CommandResult::Unchanged();
    }
    const bool skip_cpu = skip_initial_cpu_mesh_validation_;
    skip_initial_cpu_mesh_validation_ = false;
    return applyGeometry(new_geometry_, /*validate_mesh=*/true, skip_cpu);
}

void ChangeGeometryCommand::undo() { (void)applyGeometry(old_geometry_, /*validate_mesh=*/false); }

CreateVisualCommand::CreateVisualCommand(urdf::LinkNodePtr link, urdf::RobotPtr robot,
                                         const Shader& shader,
                                         std::optional<urdf::Visual> initial_visual,
                                         bool defer_refresh)
    : link_(std::move(link)),
      robot_(std::move(robot)),
      shader_(shader),
      initial_visual_(std::move(initial_visual)),
      defer_refresh_(defer_refresh) {}

CommandResult CreateVisualCommand::execute() {
    if (!link_) {
        return CommandResult::Rejected("not_found", "Target link is missing.");
    }
    if (!saved_visual_) {
        if (initial_visual_) {
            saved_visual_ = *initial_visual_;
        } else {
            saved_visual_ =
                urdf::Visual{std::nullopt, std::nullopt, urdf::Geometry{urdf::Box{}}, std::nullopt};
        }
    }
    if (shouldSyncVisualGpu(robot_, link_)) {
        OwnedModel model = urdf::generateGeometryModel(saved_visual_->geometry, /*is_visual=*/true);
        applyShaderToModel(model.raw(), shader_);
        link_->appendVisual(*saved_visual_, std::move(model));
        if (!defer_refresh_ && robot_) {
            robot_->updateMaterial(link_);
        }
    } else {
        link_->appendVisualData(*saved_visual_);
    }
    if (!defer_refresh_ && robot_) {
        robot_->forwardKinematics();
    }
    return CommandResult::Applied();
}

void CreateVisualCommand::undo() {
    if (!link_ || link_->link.visual.empty()) return;
    saved_visual_ = link_->link.visual.back();
    link_->deleteVisual(static_cast<int>(link_->link.visual.size()) - 1);
    if (!defer_refresh_ && robot_) robot_->forwardKinematics();
}

DeleteVisualCommand::DeleteVisualCommand(urdf::LinkNodePtr link, int i, urdf::RobotPtr robot,
                                         Shader shader)
    : link_(std::move(link)), i_(i), shader_(shader), robot_(std::move(robot)) {}

CommandResult DeleteVisualCommand::execute() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) >= link_->link.visual.size()) {
        deleted_ = false;
        return CommandResult::Rejected("out_of_range",
                                       fmt::format("Visual index {} is out of range.", i_));
    }
    old_visual_ = link_->link.visual[static_cast<size_t>(i_)];
    had_model_ = static_cast<size_t>(i_) < link_->visual_models.size();
    if (shader_.id == 0) {
        if (const Model* existing = link_->visualModel(static_cast<size_t>(i_));
            existing && existing->materialCount > 0 && existing->materials != nullptr) {
            shader_ = existing->materials[0].shader;
        }
    }
    link_->deleteVisual(i_);
    deleted_ = true;
    if (robot_) robot_->forwardKinematics();
    return CommandResult::Applied();
}

void DeleteVisualCommand::undo() {
    if (!deleted_ || !link_ || i_ < 0 || static_cast<size_t>(i_) > link_->link.visual.size()) {
        return;
    }
    if (had_model_ || shouldSyncVisualGpu(robot_, link_)) {
        OwnedModel model = urdf::generateGeometryModel(old_visual_.geometry, /*is_visual=*/true);
        applyShaderToModel(model.raw(), shader_);
        link_->insertVisual(static_cast<size_t>(i_), old_visual_, std::move(model));
    } else {
        link_->insertVisualData(static_cast<size_t>(i_), old_visual_);
    }
    deleted_ = false;
    if (robot_) {
        robot_->forwardKinematics();
        robot_->updateMaterial(link_);
    }
}

AddCollisionCommand::AddCollisionCommand(urdf::LinkNodePtr link, urdf::RobotPtr robot,
                                         std::optional<urdf::Collision> initial_collision,
                                         bool defer_refresh)
    : link_(std::move(link)),
      robot_(std::move(robot)),
      initial_collision_(std::move(initial_collision)),
      defer_refresh_(defer_refresh) {}

CommandResult AddCollisionCommand::execute() {
    if (!link_) {
        return CommandResult::Rejected("not_found", "Target link is missing.");
    }
    if (!saved_collision_) {
        if (initial_collision_) {
            saved_collision_ = *initial_collision_;
        } else {
            saved_collision_ =
                urdf::Collision{std::nullopt, std::nullopt, urdf::Geometry{urdf::Box{}}};
        }
    }
    if (shouldSyncCollisionGpu(robot_, link_)) {
        link_->appendCollision(*saved_collision_,
                               urdf::generateGeometryModel(saved_collision_->geometry,
                                                           /*is_visual=*/false));
    } else {
        link_->appendCollisionData(*saved_collision_);
    }
    if (!defer_refresh_ && robot_) robot_->forwardKinematics();
    return CommandResult::Applied();
}

void AddCollisionCommand::undo() {
    if (!link_ || link_->link.collision.empty()) return;
    saved_collision_ = link_->link.collision.back();
    link_->deleteCollision(static_cast<int>(link_->link.collision.size()) - 1);
    if (!defer_refresh_ && robot_) robot_->forwardKinematics();
}

DeleteCollisionCommand::DeleteCollisionCommand(urdf::LinkNodePtr link, int i, urdf::RobotPtr robot)
    : link_(std::move(link)), i_(i), robot_(std::move(robot)) {}

CommandResult DeleteCollisionCommand::execute() {
    if (!link_ || i_ < 0 || static_cast<size_t>(i_) >= link_->link.collision.size()) {
        deleted_ = false;
        return CommandResult::Rejected("out_of_range",
                                       fmt::format("Collision index {} is out of range.", i_));
    }
    old_collision_ = link_->link.collision[static_cast<size_t>(i_)];
    had_model_ = static_cast<size_t>(i_) < link_->collision_models.size();
    link_->deleteCollision(i_);
    deleted_ = true;
    if (robot_) robot_->forwardKinematics();
    return CommandResult::Applied();
}

void DeleteCollisionCommand::undo() {
    if (!deleted_ || !link_ || i_ < 0 || static_cast<size_t>(i_) > link_->link.collision.size()) {
        return;
    }
    if (had_model_ || shouldSyncCollisionGpu(robot_, link_)) {
        link_->insertCollision(
            static_cast<size_t>(i_), old_collision_,
            urdf::generateGeometryModel(old_collision_.geometry, /*is_visual=*/false));
    } else {
        link_->insertCollisionData(static_cast<size_t>(i_), old_collision_);
    }
    deleted_ = false;
    if (robot_) robot_->forwardKinematics();
}

AddMaterialCommand::AddMaterialCommand(urdf::RobotPtr robot, urdf::Material material)
    : robot_(std::move(robot)), material_(std::move(material)) {}

CommandResult AddMaterialCommand::execute() {
    if (!robot_) {
        added_ = false;
        return CommandResult::Rejected("not_found", "Robot is missing.");
    }
    if (material_.name.empty()) {
        added_ = false;
        return CommandResult::Rejected("invalid_argument", "Material name cannot be empty.");
    }
    auto& mats = robot_->getMutableMaterials();
    if (mats.count(material_.name) > 0) {
        added_ = false;
        return CommandResult::Rejected(
            "duplicate_name", fmt::format("Material '{}' already exists.", material_.name));
    }
    mats[material_.name] = material_;
    if (material_.texture_file && !material_.texture_file->empty()) {
        robot_->reloadTexture(material_.name);
    }
    robot_->refreshMaterialUsers(material_.name);
    added_ = true;
    return CommandResult::Applied();
}

void AddMaterialCommand::undo() {
    if (!added_ || !robot_) return;
    robot_->unloadTexture(material_.name);
    robot_->getMutableMaterials().erase(material_.name);
    robot_->refreshMaterialUsers(material_.name);
    added_ = false;
}

DeleteMaterialCommand::DeleteMaterialCommand(urdf::RobotPtr robot, const std::string& name)
    : robot_(std::move(robot)), name_(name) {}

CommandResult DeleteMaterialCommand::execute() {
    if (!robot_) {
        deleted_ = false;
        return CommandResult::Rejected("not_found", "Robot is missing.");
    }
    auto& materials = robot_->getMutableMaterials();
    auto it = materials.find(name_);
    if (it == materials.end()) {
        deleted_ = false;
        return CommandResult::Rejected("not_found",
                                       fmt::format("Material '{}' does not exist.", name_));
    }
    saved_material_ = it->second;
    materials.erase(it);
    robot_->unloadTexture(name_);
    deleted_ = true;
    robot_->refreshMaterialUsers(name_);
    return CommandResult::Applied();
}

void DeleteMaterialCommand::undo() {
    if (!deleted_ || !robot_) return;
    robot_->getMutableMaterials()[saved_material_.name] = saved_material_;
    robot_->reloadTexture(saved_material_.name);
    deleted_ = false;
    robot_->refreshMaterialUsers(name_);
}

RenameLinkCommand::RenameLinkCommand(urdf::RobotPtr robot, urdf::LinkNodePtr link,
                                     const std::string& old_name, const std::string& new_name)
    : robot_(std::move(robot)), link_(std::move(link)), old_name_(old_name), new_name_(new_name) {}

CommandResult RenameLinkCommand::execute() {
    if (!robot_ || !link_) {
        applied_ = false;
        return CommandResult::Rejected("not_found", "Link or robot is missing.");
    }
    if (new_name_.empty()) {
        applied_ = false;
        return CommandResult::Rejected("invalid_argument", "Link name cannot be empty.");
    }
    if (old_name_ == new_name_) {
        applied_ = false;
        return CommandResult::Unchanged();
    }
    bool duplicate = false;
    robot_->forEveryLink([&](const urdf::LinkNodePtr& l) {
        if (l != link_ && l->link.name == new_name_) duplicate = true;
    });
    if (duplicate) {
        applied_ = false;
        return CommandResult::Rejected("duplicate_name",
                                       fmt::format("Link '{}' already exists.", new_name_));
    }
    modified_joints_.clear();
    link_->link.name = new_name_;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& joint) {
        ModifiedJointRef ref{joint, false, false};
        if (joint->joint.parent == old_name_) {
            joint->joint.parent = new_name_;
            ref.parent_changed = true;
        }
        if (joint->joint.child == old_name_) {
            joint->joint.child = new_name_;
            ref.child_changed = true;
        }
        if (ref.parent_changed || ref.child_changed) {
            modified_joints_.push_back(std::move(ref));
        }
    });
    applied_ = true;
    return CommandResult::Applied();
}

void RenameLinkCommand::undo() {
    if (!applied_ || !link_) return;
    link_->link.name = old_name_;
    for (const ModifiedJointRef& ref : modified_joints_) {
        if (!ref.joint) continue;
        if (ref.parent_changed) ref.joint->joint.parent = old_name_;
        if (ref.child_changed) ref.joint->joint.child = old_name_;
    }
    modified_joints_.clear();
    applied_ = false;
}

RenameJointCommand::RenameJointCommand(urdf::RobotPtr robot, urdf::JointNodePtr joint,
                                       const std::string& old_name, const std::string& new_name)
    : robot_(std::move(robot)),
      joint_(std::move(joint)),
      old_name_(old_name),
      new_name_(new_name) {}

CommandResult RenameJointCommand::execute() {
    if (!joint_ || !robot_) {
        applied_ = false;
        return CommandResult::Rejected("not_found", "Joint or robot is missing.");
    }
    if (new_name_.empty()) {
        applied_ = false;
        return CommandResult::Rejected("invalid_argument", "Joint name cannot be empty.");
    }
    if (old_name_ == new_name_) {
        applied_ = false;
        return CommandResult::Unchanged();
    }
    bool duplicate = false;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (j != joint_ && j->joint.name == new_name_) duplicate = true;
    });
    if (duplicate) {
        applied_ = false;
        return CommandResult::Rejected("duplicate_name",
                                       fmt::format("Joint '{}' already exists.", new_name_));
    }

    // Validate that renaming introduces neither a mimic cycle nor finite-float overflow (e.g., via
    // a previously dangling mimic referencing new_name_).
    std::map<std::string, float> post_q;
    std::map<std::string, urdf::Mimic> post_mimics;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
        const std::string src = (j == joint_) ? new_name_ : j->joint.name;
        if (post_q.count(src) == 0) {
            post_q[src] = j->q;
            if (const auto& mimic = j->joint.mimic; mimic && !mimic->joint.empty()) {
                urdf::Mimic updated = *mimic;
                if (updated.joint == old_name_) updated.joint = new_name_;
                post_mimics[src] = std::move(updated);
            }
        }
    });
    if (auto err = validateMimicGraph(
            post_q, post_mimics,
            fmt::format("Renaming joint '{}' to '{}' would create a mimic cycle.", old_name_,
                        new_name_))) {
        applied_ = false;
        return *err;
    }

    modified_mimics_.clear();
    saved_mimic_q_ = snapshotMimicPositions(*robot_);
    joint_->joint.name = new_name_;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (j->joint.mimic && j->joint.mimic->joint == old_name_) {
            j->joint.mimic->joint = new_name_;
            modified_mimics_.push_back(j);
        }
    });
    applied_ = true;
    robot_->forwardKinematics();
    return CommandResult::Applied();
}

void RenameJointCommand::undo() {
    if (!applied_ || !joint_) return;
    joint_->joint.name = old_name_;
    for (const urdf::JointNodePtr& j : modified_mimics_) {
        if (!j) continue;
        if (auto& mimic = j->joint.mimic) {
            mimic->joint = old_name_;
        }
    }
    modified_mimics_.clear();
    restoreMimicPositions(saved_mimic_q_);
    applied_ = false;
    if (robot_) robot_->forwardKinematics();
}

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

CommandResult UpdateMaterialTextureCommand::apply(const std::optional<std::string>& file,
                                                  const std::optional<std::string>& resolved) {
    if (!robot_) {
        return CommandResult::Rejected("not_found", "Robot is missing.");
    }
    auto& mats = robot_->getMutableMaterials();
    auto it = mats.find(material_name_);
    if (it == mats.end()) {
        return CommandResult::Rejected(
            "not_found", fmt::format("Material '{}' does not exist.", material_name_));
    }
    const std::optional<std::string> prev_file = it->second.texture_file;
    const std::optional<std::string> prev_resolved = it->second.resolved_texture_file;
    it->second.texture_file = file;
    it->second.resolved_texture_file = resolved;
    try {
        robot_->reloadTexture(material_name_);
        if (post_action_) post_action_();
    } catch (...) {
        it->second.texture_file = prev_file;
        it->second.resolved_texture_file = prev_resolved;
        robot_->reloadTexture(material_name_);
        throw;
    }
    return CommandResult::Applied();
}

CommandResult UpdateMaterialTextureCommand::execute() {
    if (robot_) {
        const auto& mats = robot_->getMaterials();
        if (auto it = mats.find(material_name_);
            it != mats.end() && old_file_ == new_file_ && old_resolved_ == new_resolved_ &&
            it->second.texture_file == new_file_ &&
            it->second.resolved_texture_file == new_resolved_) {
            return CommandResult::Unchanged();
        }
    }
    return apply(new_file_, new_resolved_);
}

void UpdateMaterialTextureCommand::undo() { (void)apply(old_file_, old_resolved_); }

RenameMaterialCommand::RenameMaterialCommand(urdf::RobotPtr robot, const std::string& old_name,
                                             const std::string& new_name)
    : robot_(std::move(robot)), old_name_(old_name), new_name_(new_name) {}

CommandResult RenameMaterialCommand::execute() {
    if (!robot_) {
        applied_ = false;
        return CommandResult::Rejected("not_found", "Robot is missing.");
    }
    if (new_name_.empty()) {
        applied_ = false;
        return CommandResult::Rejected("invalid_argument", "Material name cannot be empty.");
    }
    auto& materials = robot_->getMutableMaterials();
    auto it = materials.find(old_name_);
    if (it == materials.end()) {
        applied_ = false;
        return CommandResult::Rejected("not_found",
                                       fmt::format("Material '{}' does not exist.", old_name_));
    }
    if (old_name_ == new_name_) {
        applied_ = false;
        return CommandResult::Unchanged();
    }
    if (materials.count(new_name_) > 0) {
        applied_ = false;
        return CommandResult::Rejected("duplicate_name",
                                       fmt::format("Material '{}' already exists.", new_name_));
    }
    urdf::Material mat = it->second;
    mat.name = new_name_;
    materials.erase(it);
    materials[new_name_] = mat;
    robot_->renameTexture(old_name_, new_name_);

    modified_visuals_.clear();
    robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
        bool touched = false;
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            auto& vis = link->link.visual[i];
            if (vis.material_name && *vis.material_name == old_name_) {
                vis.material_name = new_name_;
                modified_visuals_.emplace_back(link, i);
                touched = true;
            } else if (vis.material_name && *vis.material_name == new_name_) {
                touched = true;
            }
        }
        if (touched) {
            robot_->updateMaterial(link);
        }
    });
    applied_ = true;
    return CommandResult::Applied();
}

void RenameMaterialCommand::undo() {
    if (!applied_ || !robot_) return;
    auto& materials = robot_->getMutableMaterials();
    auto it = materials.find(new_name_);
    if (it != materials.end()) {
        urdf::Material mat = it->second;
        mat.name = old_name_;
        materials.erase(it);
        materials[old_name_] = mat;
        robot_->renameTexture(new_name_, old_name_);
    }
    for (const auto& [link, idx] : modified_visuals_) {
        if (link && idx < link->link.visual.size()) {
            link->link.visual[idx].material_name = old_name_;
        }
    }
    modified_visuals_.clear();
    robot_->refreshMaterialUsers(old_name_);
    robot_->refreshMaterialUsers(new_name_);
    applied_ = false;
}

namespace {

// Returns true when all 16 entries of a 4x4 transform matrix are finite.
bool isFiniteTransform(const Matrix& m) {
    const float v[16] = {m.m0, m.m1, m.m2,  m.m3,  m.m4,  m.m5,  m.m6,  m.m7,
                         m.m8, m.m9, m.m10, m.m11, m.m12, m.m13, m.m14, m.m15};
    for (float f : v) {
        if (!std::isfinite(f)) return false;
    }
    return true;
}

// Validates that attaching subtree_root beneath attach_parent produces finite composed world
// transforms, mimic evaluations, and geometry world bounds across the entire robot tree (including
// any existing branches affected by reactivated dangling mimics, on both initial attach and redo).
std::optional<CommandResult> validateAttachingSubtreeKinematics(
    const urdf::Robot& robot, const urdf::LinkNodePtr& attach_parent,
    const urdf::JointNodePtr& subtree_root) {
    const urdf::LinkNodePtr root = robot.getRoot();
    if (!root || !attach_parent || !subtree_root) return std::nullopt;

    // Index current robot joints plus all joints inside the attaching subtree to resolve mimics.
    std::map<std::string, const urdf::JointNode*> joints_by_name;
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
        if (jn && joints_by_name.count(jn->joint.name) == 0) {
            joints_by_name[jn->joint.name] = jn.get();
        }
    });
    std::function<void(const urdf::JointNodePtr&)> indexSubtree =
        [&](const urdf::JointNodePtr& jn) {
            if (!jn) return;
            joints_by_name[jn->joint.name] = jn.get();
            if (jn->child) {
                for (const auto& cj : jn->child->children) {
                    indexSubtree(cj);
                }
            }
        };
    indexSubtree(subtree_root);

    std::map<std::string, float> resolved_q;
    std::set<std::string> visiting;
    std::optional<CommandResult> err;

    std::function<float(const urdf::JointNode*)> evalQ = [&](const urdf::JointNode* jn) -> float {
        if (!jn) return 0.0F;
        if (auto it = resolved_q.find(jn->joint.name); it != resolved_q.end()) {
            return it->second;
        }
        float q = jn->q;
        if (jn->joint.mimic && !jn->joint.mimic->joint.empty()) {
            if (visiting.insert(jn->joint.name).second) {
                if (auto target = joints_by_name.find(jn->joint.mimic->joint);
                    target != joints_by_name.end()) {
                    const float leader_q = evalQ(target->second);
                    const double derived = static_cast<double>(leader_q) *
                                               static_cast<double>(jn->joint.mimic->multiplier) +
                                           static_cast<double>(jn->joint.mimic->offset);
                    if (!std::isfinite(derived) ||
                        std::abs(derived) >
                            static_cast<double>(std::numeric_limits<float>::max())) {
                        err = CommandResult::Rejected(
                            "invalid_argument",
                            fmt::format("Mimic evaluation for joint '{}' overflows finite float "
                                        "range.",
                                        jn->joint.name));
                        visiting.erase(jn->joint.name);
                        return 0.0F;
                    }
                    q = static_cast<float>(derived);
                }
                visiting.erase(jn->joint.name);
            }
        }
        resolved_q[jn->joint.name] = q;
        return q;
    };

    auto checkGeom = [&](const urdf::Geometry& geom, const std::optional<urdf::Origin>& origin,
                         const Model* loaded, const Matrix& w_t_l) -> bool {
        const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
        const Matrix world_mat = MatrixMultiply(local_mat, w_t_l);
        if (!isFiniteTransform(world_mat)) return false;
        if (urdf::computeGeometryWorldBounds(geom, world_mat, loaded).valid) return true;
        return !urdf::computeGeometryLocalBounds(geom, loaded).valid;
    };

    std::function<bool(const urdf::LinkNode*, const Matrix&)> walkLink;
    auto walkJoint = [&](const urdf::JointNode* jn, const Matrix& w_t_p) -> bool {
        if (!jn || !jn->child) return true;
        const Matrix p_t_j = jn->joint.origin ? jn->joint.origin->toMatrix() : MatrixIdentity();
        Matrix j_t_c = MatrixIdentity();
        if (jn->joint.isArticulated()) {
            const float q_eff = evalQ(jn);
            if (err) return false;
            const Vector3 ax = jn->joint.axis ? jn->joint.axis->xyz : Vector3{1.0F, 0.0F, 0.0F};
            const float ax_len = Vector3Length(ax);
            if (ax_len > 1e-6F) {
                const Vector3 unit_ax = Vector3Scale(ax, 1.0F / ax_len);
                if (jn->joint.type == urdf::Joint::kPrismatic) {
                    const Vector3 d = Vector3Scale(unit_ax, q_eff);
                    j_t_c = MatrixTranslate(d.x, d.y, d.z);
                } else {
                    j_t_c = MatrixRotate(unit_ax, q_eff);
                }
            }
        }
        // MatrixMultiply(right, left) applies left * right in standard mathematical order.
        const Matrix w_t_c = MatrixMultiply(MatrixMultiply(j_t_c, p_t_j), w_t_p);
        return walkLink(jn->child.get(), w_t_c);
    };

    walkLink = [&](const urdf::LinkNode* link, const Matrix& w_t_l) -> bool {
        if (!link) return true;
        if (!isFiniteTransform(w_t_l)) {
            err = CommandResult::Rejected(
                "invalid_argument",
                fmt::format("World transform for link '{}' overflows finite float range.",
                            link->link.name));
            return false;
        }
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            if (!checkGeom(link->link.visual[i].geometry, link->link.visual[i].origin,
                           link->visualModel(i), w_t_l)) {
                err = CommandResult::Rejected(
                    "invalid_argument",
                    fmt::format("Visual {} on link '{}' overflows finite float bounds.", i,
                                link->link.name));
                return false;
            }
        }
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            if (!checkGeom(link->link.collision[i].geometry, link->link.collision[i].origin,
                           link->collisionModel(i), w_t_l)) {
                err = CommandResult::Rejected(
                    "invalid_argument",
                    fmt::format("Collision {} on link '{}' overflows finite float bounds.", i,
                                link->link.name));
                return false;
            }
        }
        for (const auto& cj : link->children) {
            if (!walkJoint(cj.get(), w_t_l)) return false;
        }
        if (link == attach_parent.get()) {
            if (!walkJoint(subtree_root.get(), w_t_l)) return false;
        }
        return true;
    };

    if (!walkLink(root.get(), root->w_T_l) && err) {
        return err;
    }
    return std::nullopt;
}

}  // namespace

AttachSubtreeCommand::AttachSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot,
                                           const Shader& shader)
    : source_(std::move(source)), robot_(std::move(robot)), shader_(shader) {}

CommandResult AttachSubtreeCommand::execute() {
    if (attached_) {
        return CommandResult::Unchanged();
    }
    if (!robot_) {
        return CommandResult::Rejected("not_found", "Robot is missing.");
    }

    if (created_joint_) {
        // Redo reattaches the previously created subtree directly to its stored parent.
        if (!attach_parent_) {
            return CommandResult::Rejected("not_found", "Attach parent link is missing.");
        }
        if (auto err = validateAttachingSubtreeMimics(
                *robot_, created_joint_,
                "Reattaching cloned/mirrored subtree would create a mimic cycle.")) {
            return *err;
        }
        if (auto err =
                validateAttachingSubtreeKinematics(*robot_, attach_parent_, created_joint_)) {
            return *err;
        }
        saved_mimic_q_ = snapshotMimicPositions(*robot_);
        attach_parent_->children.push_back(created_joint_);
        robot_->updateSubtreeMaterials(created_joint_->child);
    } else {
        if (!source_) {
            return CommandResult::Rejected("not_found", "Source link is missing.");
        }
        auto p_joint = source_->parent.lock();
        if (!p_joint) {
            return CommandResult::Rejected("invalid_argument",
                                           "Cannot clone or mirror the root link.");
        }
        attach_parent_ = p_joint->parent.lock();
        if (!attach_parent_) {
            return CommandResult::Rejected("not_found", "Source link parent is missing.");
        }

        urdf::SubtreeCloneResult built = buildSubtree(source_, attach_parent_, robot_);
        if (!built.joint) {
            return CommandResult::Rejected("invalid_argument", "Failed to build cloned subtree.");
        }
        if (auto err = validateSubtreePersistedNames(built.joint)) {
            return *err;
        }
        if (auto err = validateAttachingSubtreeMimics(
                *robot_, built.joint,
                "Cloning or mirroring this subtree would create a mimic cycle via an "
                "existing mimic reference.")) {
            return *err;
        }
        if (auto err = validateAttachingSubtreeKinematics(*robot_, attach_parent_, built.joint)) {
            return *err;
        }
        // Build GPU models before attaching so exceptions cannot leave a partial tree.
        if (shouldSyncSubtreeGpu(robot_)) {
            robot_->buildSubtreeGeometry(built.joint->child, &shader_);
        }
        saved_mimic_q_ = snapshotMimicPositions(*robot_);
        clone_result_ = std::move(built);
        created_joint_ = clone_result_.joint;
        attach_parent_->children.push_back(created_joint_);
    }

    attached_ = true;
    robot_->forwardKinematics();
    return CommandResult::Applied();
}

void AttachSubtreeCommand::undo() {
    if (!attached_ || !created_joint_ || !attach_parent_) return;
    auto& children = attach_parent_->children;
    auto it = std::find(children.begin(), children.end(), created_joint_);
    if (it != children.end()) {
        children.erase(it);
    }
    attached_ = false;
    restoreMimicPositions(saved_mimic_q_);
    if (robot_) {
        robot_->forwardKinematics();
    }
}

CloneSubtreeCommand::CloneSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot,
                                         const Shader& shader, urdf::CloneOptions options)
    : AttachSubtreeCommand(std::move(source), std::move(robot), shader),
      options_(std::move(options)) {}

urdf::SubtreeCloneResult CloneSubtreeCommand::buildSubtree(const urdf::LinkNodePtr& source,
                                                           const urdf::LinkNodePtr& attach_parent,
                                                           const urdf::RobotPtr& robot) {
    return urdf::cloneSubtreeDetailed(source, attach_parent, robot, options_);
}

MirrorSubtreeCommand::MirrorSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot,
                                           const Shader& shader, urdf::MirrorOptions options)
    : AttachSubtreeCommand(std::move(source), std::move(robot), shader),
      options_(std::move(options)) {}

urdf::SubtreeCloneResult MirrorSubtreeCommand::buildSubtree(const urdf::LinkNodePtr& source,
                                                            const urdf::LinkNodePtr& attach_parent,
                                                            const urdf::RobotPtr& robot) {
    return urdf::mirrorSubtreeDetailed(source, attach_parent, robot, options_);
}

UpdateGeometryMeshCommand::UpdateGeometryMeshCommand(const std::string& new_filename,
                                                     ModelTarget target, urdf::RobotPtr robot,
                                                     const Shader& shader, ModelLoader loader)
    : new_filename_(new_filename),
      target_(std::move(target)),
      robot_(std::move(robot)),
      shader_(shader),
      loader_(std::move(loader)) {
    if (const urdf::Geometry* geom = target_.geometry()) {
        if (const auto* mesh = geom->as<urdf::Mesh>()) {
            old_filename_ = mesh->filename;
            old_resolved_path_ = mesh->resolved_path;
        }
    }
}

bool UpdateGeometryMeshCommand::replaceMesh(const std::string& filename,
                                            const std::string& resolved_path) {
    urdf::Geometry* geom = target_.geometry();
    urdf::Mesh* mesh = geom ? geom->as<urdf::Mesh>() : nullptr;
    if (!mesh) return false;

    const bool sync_gpu =
        loader_ || (target_.is_visual ? shouldSyncVisualGpu(robot_, target_.link)
                                      : shouldSyncCollisionGpu(robot_, target_.link));

    if (!sync_gpu) {
        if (!urdf::validateCpuMeshFile(resolved_path)) {
            LOG_F(WARNING, "Mesh file could not be loaded: '%s'", resolved_path.c_str());
            return false;
        }
        mesh->filename = filename;
        mesh->resolved_path = resolved_path;
        if (robot_) robot_->forwardKinematics();
        return true;
    }

    OwnedModel* slot = target_.model();
    if (!slot) return false;

    std::error_code ec;
    if (resolved_path.empty() || !std::filesystem::is_regular_file(resolved_path, ec)) {
        LOG_F(WARNING, "Mesh file does not exist: '%s'", resolved_path.c_str());
        return false;
    }

    OwnedModel replacement;
    if (loader_) {
        replacement = loader_(resolved_path, mesh->scale);
    } else {
        urdf::Geometry candidate(urdf::Mesh(filename.c_str(), resolved_path, mesh->scale));
        replacement = urdf::generateGeometryModel(candidate, target_.is_visual);
    }

    if (!hasRenderableGeometry(replacement)) {
        LOG_F(WARNING, "Mesh file could not be loaded: '%s'", resolved_path.c_str());
        return false;
    }

    const Matrix transform = (*slot)->transform;
    if (target_.is_visual) {
        applyShaderToModel(replacement.raw(), shader_);
    }
    replacement->transform = transform;

    *slot = std::move(replacement);
    mesh->filename = filename;
    mesh->resolved_path = resolved_path;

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
    urdf::Geometry* geom = target_.geometry();
    urdf::Mesh* mesh = geom ? geom->as<urdf::Mesh>() : nullptr;
    if (!mesh) return;
    if (OwnedModel* slot = target_.model()) {
        slot->reset();
    }
    mesh->filename = filename;
    mesh->resolved_path = resolved_path;
    if (robot_) robot_->forwardKinematics();
}

CommandResult UpdateGeometryMeshCommand::execute() {
    if (!ever_applied_) {
        std::string base_dir = robot_ ? robot_->getUrdfDir() : "";
        if (base_dir.empty() && !old_resolved_path_.empty()) {
            base_dir = std::filesystem::path(old_resolved_path_).parent_path().string();
        }
        new_resolved_path_ =
            new_filename_.empty() ? std::string{} : urdf::resolveFilePath(new_filename_, base_dir);
        if (new_filename_ == old_filename_ && new_resolved_path_ == old_resolved_path_) {
            applied_ = false;
            return CommandResult::Unchanged();
        }
    }
    if (replaceMesh(new_filename_, new_resolved_path_)) {
        applied_ = true;
        ever_applied_ = true;
        return CommandResult::Applied();
    }
    if (ever_applied_) {
        // Redo after the replacement file disappeared externally: still restore target metadata
        // and clear the stale model so history and dirty-state tracking stay symmetric with undo.
        restoreMetadataAndClearModel(new_filename_, new_resolved_path_);
        applied_ = true;
        return CommandResult::Applied();
    }
    applied_ = false;
    return CommandResult::Rejected(
        "load_failed", fmt::format("Mesh file '{}' could not be loaded ('{}').", new_filename_,
                                   new_resolved_path_));
}

void UpdateGeometryMeshCommand::undo() {
    if (!applied_) return;
    if (old_filename_.empty() || !replaceMesh(old_filename_, old_resolved_path_)) {
        restoreMetadataAndClearModel(old_filename_, old_resolved_path_);
    }
    applied_ = false;
}
