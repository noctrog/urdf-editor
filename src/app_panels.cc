#include <app.h>
#include <editor_utils.h>
#include <fmt/format.h>
#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <loguru.hpp>
#include <random>
#include <set>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace {

// Suggests a (find, replace) naming pair from link's name, falling back to its parent joint name.
std::pair<std::string, std::string> suggestMirrorNamingForLink(const urdf::LinkNodePtr& link,
                                                               urdf::MirrorAxis axis) {
    auto suggested = urdf::suggestMirrorNaming(link->link.name, axis);
    if (suggested.first.empty()) {
        if (auto p_joint = link->parent.lock()) {
            suggested = urdf::suggestMirrorNaming(p_joint->joint.name, axis);
        }
    }
    return suggested;
}

// Returns the printf-style slider format string for joint using the active unit display setting.
const char* jointValueFormat(const urdf::Joint& joint, bool display_degrees) {
    if (joint.type == urdf::Joint::kPrismatic) return "%.3f m";
    return display_degrees ? "%.1f deg" : "%.3f rad";
}

// Formats a multi-line tooltip listing skipped collision geometries (capped at 8 entries).
std::string formatSkippedCollisionTooltip(const std::vector<std::string>& skipped) {
    std::string tip = "Skipped collision geometries (could not be evaluated):";
    constexpr size_t kMaxShown = 8;
    const size_t shown = std::min(skipped.size(), kMaxShown);
    for (size_t i = 0; i < shown; ++i) {
        tip += "\n  - " + skipped[i];
    }
    if (skipped.size() > kMaxShown) {
        tip += fmt::format("\n  ... and {} more", skipped.size() - kMaxShown);
    }
    return tip;
}

}  // namespace

void App::drawValidationMessage(const urdf::ValidationMessage& msg) {
    if (msg.level == urdf::ValidationMessage::kError) {
        ImGui::TextColored(ImVec4(1.0F, 0.2F, 0.2F, 1.0F), "Error: %s", msg.message.c_str());
    } else {
        ImGui::TextColored(ImVec4(1.0F, 0.8F, 0.0F, 1.0F), "Warning: %s", msg.message.c_str());
    }
}

void App::drawJointPoseSlider(const urdf::JointNodePtr& joint, const char* label, bool full_width) {
    const editor::JointRange range = editor::jointMotionRange(joint->joint, kPrismaticDefaultRange);
    const bool use_deg = bDisplayDegrees_ && joint->joint.type != urdf::Joint::kPrismatic;
    const bool disabled = joint->joint.isMimic() || range.locked;
    if (disabled) ImGui::BeginDisabled();
    if (full_width) ImGui::SetNextItemWidth(-1.0F);
    float display_q = editor::radiansToDisplayAngle(joint->q, use_deg);
    const float display_min = editor::radiansToDisplayAngle(range.min, use_deg);
    const float display_max = editor::radiansToDisplayAngle(range.max, use_deg);
    if (ImGui::SliderFloat(label, &display_q, display_min, display_max,
                           jointValueFormat(joint->joint, bDisplayDegrees_))) {
        poses_.stopSweep();
        joint->q = editor::displayAngleToRadians(display_q, use_deg);
        robot_->forwardKinematics();
    }
    if (disabled) ImGui::EndDisabled();
}

void App::drawValidationPanel() {
    if (!bShowValidation_ || !robot_) return;

    const auto panel_results = robot_->validate();

    ImGui::SetNextWindowSize(ImVec2(400, 200), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Validation", &bShowValidation_)) {
        if (panel_results.empty()) {
            ImGui::TextColored(ImVec4(0.2F, 1.0F, 0.2F, 1.0F), "No issues found.");
        } else {
            for (const auto& msg : panel_results) {
                drawValidationMessage(msg);
            }
        }
    }
    ImGui::End();
}

void App::XmlPreviewCache::refresh(const urdf::Robot& active_robot, uint64_t command_revision) {
    xml = urdf::exportRobotToString(active_robot);
    robot = &active_robot;
    revision = command_revision;
    line_count = static_cast<size_t>(std::count(xml.begin(), xml.end(), '\n')) +
                 (!xml.empty() && xml.back() != '\n' ? 1 : 0);
}

void App::XmlPreviewCache::refreshIfNeeded(const urdf::Robot& active_robot,
                                           uint64_t command_revision) {
    if (robot != &active_robot || revision != command_revision) {
        refresh(active_robot, command_revision);
    }
}

void App::XmlPreviewCache::invalidate() {
    xml.clear();
    robot = nullptr;
    revision = 0;
    line_count = 0;
    copied_until = 0.0;
}

void App::drawXmlPreviewPanel() {
    if (!bShowXmlPreview_ || !robot_) return;

    const uint64_t rev = command_buffer_.revision();
    xml_preview_.refreshIfNeeded(*robot_, rev);

    ImGui::SetNextWindowSize(ImVec2(560, 460), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("URDF XML Preview", &bShowXmlPreview_)) {
        if (ImGui::Button("Copy XML")) {
            ImGui::SetClipboardText(xml_preview_.xml.c_str());
            xml_preview_.copied_until = GetTime() + 1.5;
        }
        ImGui::SameLine();
        if (ImGui::Button("Refresh")) {
            xml_preview_.refresh(*robot_, rev);
        }
        if (GetTime() < xml_preview_.copied_until) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(0.25F, 0.9F, 0.35F, 1.0F), "Copied!");
        }
        const std::string stats =
            fmt::format("{} lines  |  {:.1f} KB", xml_preview_.line_count,
                        static_cast<double>(xml_preview_.xml.size()) / 1024.0);
        const float stats_w = ImGui::CalcTextSize(stats.c_str()).x;
        const float left_edge = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;
        const float start_x = ImGui::GetWindowContentRegionMax().x - stats_w;
        if (start_x > left_edge + 12.0F) {
            ImGui::SameLine(start_x);
            ImGui::TextDisabled("%s", stats.c_str());
        }

        ImGui::Separator();
        ImGui::InputTextMultiline("##UrdfXmlPreview", xml_preview_.xml.data(),
                                  xml_preview_.xml.size() + 1, ImVec2(-1.0F, -1.0F),
                                  ImGuiInputTextFlags_ReadOnly);
    }
    ImGui::End();
}

void App::drawStatusBar() {
    const float screen_w = static_cast<float>(GetScreenWidth());
    const float screen_h = static_cast<float>(GetScreenHeight());

    ImGui::SetNextWindowPos(ImVec2(0.0F, screen_h - kStatusBarHeight), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(screen_w, kStatusBarHeight), ImGuiCond_Always);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0F, 3.0F));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0F, 1.0F));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0F);
    if (ImGui::Begin("##StatusBar", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                         ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoNavFocus)) {
        const bool bridge_active = agent_bridge_ && agent_bridge_->isRunning();
        const std::string bridge_err = (agent_bridge_ && !agent_bridge_->lastError().empty())
                                           ? agent_bridge_->lastError()
                                           : agent_bridge_error_;
        const bool show_agent_badge = bridge_active || !bridge_err.empty();
        const float content_max_x = ImGui::GetWindowContentRegionMax().x;
        const float item_sp = ImGui::GetStyle().ItemSpacing.x;
        const char* agent_badge = !bridge_err.empty() ? "Agent (!)" : "Agent";
        const float agent_badge_w =
            show_agent_badge ? (ImGui::CalcTextSize(agent_badge).x + item_sp) : 0.0F;
        auto drawAgentBadge = [&]() {
            if (!show_agent_badge) return;
            const ImVec4 col = !bridge_err.empty() ? ImVec4(1.0F, 0.65F, 0.25F, 1.0F)
                                                   : ImVec4(0.35F, 0.78F, 1.0F, 1.0F);
            ImGui::TextColored(col, "%s", agent_badge);
            if (ImGui::IsItemHovered()) {
                if (!bridge_err.empty()) {
                    ImGui::SetTooltip("Agent Bridge error: %s", bridge_err.c_str());
                } else if (agent_bridge_) {
                    ImGui::SetTooltip("Agent Bridge active (PID %lld)",
                                      static_cast<long long>(agent_bridge_->pid()));
                }
            }
        };

        if (robot_) {
            std::string summary = fmt::format(
                "Links: {}  |  Joints: {} ({} DOF)  |  Mass: {:.2f} kg", analysis_.stats.link_count,
                analysis_.stats.joint_count, analysis_.stats.dof_count, analysis_.stats.total_mass);
            if (analysis_.stats.has_bounds) {
                summary += fmt::format("  |  Bounds: {:.2f} x {:.2f} x {:.2f} m",
                                       analysis_.stats.bounds_size.x, analysis_.stats.bounds_size.y,
                                       analysis_.stats.bounds_size.z);
            }
            ImGui::TextUnformatted(summary.c_str());
            const float left_edge = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;

            // Right-aligned quick mode indicators.
            const char* proj_str = (camera_.projection == CAMERA_ORTHOGRAPHIC) ? "Ortho" : "Persp";
            const char* unit_str = bDisplayDegrees_ ? "Deg" : "Rad";
            std::string col_str;
            const bool col_incomplete = !analysis_.skipped_collision_geometries.empty();
            if (bCheckSelfCollisions_) {
                if (analysis_.self_collisions.empty()) {
                    col_str = col_incomplete ? "0 collisions (incomplete)" : "0 collisions";
                } else {
                    col_str = fmt::format("{} self-collision{}{}", analysis_.self_collisions.size(),
                                          analysis_.self_collisions.size() == 1 ? "" : "s",
                                          col_incomplete ? " (incomplete)" : "");
                }
            }
            const bool show_reload_status = doc_.hasVisibleReloadStatus(GetTime());
            const char* reload_badge = doc_.reload_status_is_error ? "Reload failed" : "Reloaded";

            const float pad_x = ImGui::GetStyle().FramePadding.x * 2.0F;
            float right_w = ImGui::CalcTextSize(proj_str).x + pad_x +
                            ImGui::CalcTextSize(unit_str).x + pad_x + item_sp + agent_badge_w;
            if (show_reload_status) {
                right_w += ImGui::CalcTextSize(reload_badge).x + item_sp;
            }
            if (bAutoReload_ && !doc_.activeDiskPath().empty()) {
                right_w += ImGui::CalcTextSize("Watch").x + item_sp;
            }
            if (bGizmoSnap_) {
                right_w += ImGui::CalcTextSize("Snap").x + item_sp;
            }
            if (bCheckSelfCollisions_) {
                right_w += ImGui::CalcTextSize(col_str.c_str()).x + pad_x + item_sp;
            }
            const float start_x = content_max_x - right_w;
            if (start_x > left_edge + 12.0F) {
                ImGui::SameLine(start_x);
                if (bridge_active) {
                    drawAgentBadge();
                    ImGui::SameLine();
                }
                if (show_reload_status) {
                    const ImVec4 col = doc_.reload_status_is_error
                                           ? ImVec4(1.0F, 0.35F, 0.35F, 1.0F)
                                           : ImVec4(0.25F, 0.85F, 0.35F, 1.0F);
                    ImGui::TextColored(col, "%s", reload_badge);
                    if (doc_.reload_status_is_error && ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", doc_.reload_status_msg.c_str());
                    }
                    ImGui::SameLine();
                }
                if (bAutoReload_ && !doc_.activeDiskPath().empty()) {
                    ImGui::TextDisabled("Watch");
                    ImGui::SameLine();
                }
                if (bCheckSelfCollisions_) {
                    const ImVec4 col = !analysis_.self_collisions.empty()
                                           ? ImVec4(1.0F, 0.3F, 0.35F, 1.0F)
                                           : (col_incomplete ? ImVec4(1.0F, 0.78F, 0.25F, 1.0F)
                                                             : ImVec4(0.25F, 0.85F, 0.35F, 1.0F));
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    if (ImGui::SmallButton(fmt::format("{}###status_col", col_str).c_str())) {
                        bShowJointStates_ = true;
                    }
                    ImGui::PopStyleColor();
                    if (col_incomplete && ImGui::IsItemHovered()) {
                        const std::string tip =
                            formatSkippedCollisionTooltip(analysis_.skipped_collision_geometries);
                        ImGui::SetTooltip("%s", tip.c_str());
                    }
                    ImGui::SameLine();
                }
                if (bGizmoSnap_) {
                    ImGui::TextDisabled("Snap");
                    ImGui::SameLine();
                }
                if (ImGui::SmallButton(fmt::format("{}###status_unit", unit_str).c_str())) {
                    bDisplayDegrees_ = !bDisplayDegrees_;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton(fmt::format("{}###status_proj", proj_str).c_str())) {
                    toggleCameraProjection();
                }
            } else if (bridge_active || (show_reload_status && doc_.reload_status_is_error)) {
                // Keep persistent Agent Bridge and reload-error badges visible even on narrow
                // viewports.
                float compact_w = bridge_active ? ImGui::CalcTextSize(agent_badge).x : 0.0F;
                if (show_reload_status && doc_.reload_status_is_error) {
                    compact_w +=
                        (bridge_active ? item_sp : 0.0F) + ImGui::CalcTextSize(reload_badge).x;
                }
                ImGui::SameLine(std::max(left_edge + 12.0F, content_max_x - compact_w));
                if (bridge_active) {
                    drawAgentBadge();
                    if (show_reload_status && doc_.reload_status_is_error) ImGui::SameLine();
                }
                if (show_reload_status && doc_.reload_status_is_error) {
                    ImGui::TextColored(ImVec4(1.0F, 0.35F, 0.35F, 1.0F), "%s", reload_badge);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", doc_.reload_status_msg.c_str());
                    }
                }
            }
        } else {
            ImGui::TextDisabled("No robot loaded");
            if (bridge_active) {
                const float badge_w = ImGui::CalcTextSize(agent_badge).x;
                ImGui::SameLine(std::max(120.0F, content_max_x - badge_w));
                drawAgentBadge();
            }
        }
    }
    ImGui::End();
    ImGui::PopStyleVar(3);
}

void App::updateJointSweep() {
    if (!poses_.sweep_active || !robot_) return;
    const float dt = std::min(GetFrameTime(), 0.1F);
    poses_.sweep_phase = std::fmod(poses_.sweep_phase + dt * poses_.sweep_speed * 1.5F, 2.0F * PI);

    bool moved = false;
    robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (!j->joint.isArticulated() || j->joint.isMimic()) return;
        const editor::JointRange range = editor::jointMotionRange(j->joint, kPrismaticDefaultRange);
        j->q = editor::evaluateJointSweepPosition(range.min, range.max, poses_.sweep_phase);
        moved = true;
    });
    if (moved) {
        robot_->forwardKinematics();
    } else {
        poses_.stopSweep();
    }
}

void App::drawJointStatesPanel() {
    if (!bShowJointStates_ || !robot_) return;

    ImGui::SetNextWindowSize(ImVec2(320, 360), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Joint States", &bShowJointStates_)) {
        std::vector<urdf::JointNodePtr> joints;
        robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
            if (j->joint.isArticulated()) joints.push_back(j);
        });

        if (ImGui::Checkbox("Check self-collisions", &bCheckSelfCollisions_)) {
            analysis_.refresh(robot_, command_buffer_.revision(), bCheckSelfCollisions_);
        }
        if (bCheckSelfCollisions_) {
            const bool col_incomplete = !analysis_.skipped_collision_geometries.empty();
            if (analysis_.self_collisions.empty()) {
                if (col_incomplete) {
                    ImGui::TextColored(ImVec4(1.0F, 0.78F, 0.25F, 1.0F),
                                       "No self-collisions (incomplete)");
                } else {
                    ImGui::TextColored(ImVec4(0.25F, 0.85F, 0.35F, 1.0F), "No self-collisions");
                }
            } else {
                ImGui::TextColored(
                    ImVec4(1.0F, 0.3F, 0.35F, 1.0F),
                    "%zu self-collision%s detected:", analysis_.self_collisions.size(),
                    analysis_.self_collisions.size() == 1 ? "" : "s");
                const float list_h =
                    std::min(110.0F, static_cast<float>(analysis_.self_collisions.size()) *
                                             ImGui::GetTextLineHeightWithSpacing() +
                                         6.0F);
                if (ImGui::BeginChild("##SelfCollisionList", ImVec2(0.0F, list_h))) {
                    for (const auto& pair : analysis_.self_collisions) {
                        if (!pair.link_a || !pair.link_b) continue;
                        ImGui::PushID(pair.link_a.get());
                        ImGui::PushID(pair.link_b.get());
                        const bool is_sel =
                            (selected_node_ == pair.link_a || selected_node_ == pair.link_b);
                        if (ImGui::Selectable("##pair", is_sel,
                                              ImGuiSelectableFlags_AllowOverlap)) {
                            selectNode(selected_node_ == pair.link_a ? pair.link_b : pair.link_a);
                        }
                        ImGui::SameLine(0.0F, 0.0F);
                        const std::string text =
                            fmt::format("  {} <-> {} ({:.1f} mm)", pair.link_a->link.name,
                                        pair.link_b->link.name, pair.penetration_depth * 1000.0F);
                        ImGui::TextUnformatted(text.c_str());
                        ImGui::PopID();
                        ImGui::PopID();
                    }
                }
                ImGui::EndChild();
            }
            if (col_incomplete) {
                ImGui::TextColored(
                    ImVec4(1.0F, 0.78F, 0.25F, 1.0F),
                    "Warning: %zu collision geometr%s could not be checked",
                    analysis_.skipped_collision_geometries.size(),
                    analysis_.skipped_collision_geometries.size() == 1 ? "y" : "ies");
                if (ImGui::IsItemHovered()) {
                    const std::string tip =
                        formatSkippedCollisionTooltip(analysis_.skipped_collision_geometries);
                    ImGui::SetTooltip("%s", tip.c_str());
                }
            }
        }
        ImGui::Separator();

        if (joints.empty()) {
            ImGui::TextDisabled("No articulated joints in robot.");
        } else {
            if (ImGui::Button("Reset All")) {
                resetAllJoints();
            }
            ImGui::SameLine();
            if (ImGui::Button("Randomize")) {
                poses_.stopSweep();
                static std::mt19937 rng{std::random_device{}()};
                for (const auto& j : joints) {
                    if (j->joint.isMimic()) continue;
                    const editor::JointRange range =
                        editor::jointMotionRange(j->joint, kPrismaticDefaultRange);
                    if (range.locked) {
                        j->q = range.min;
                    } else {
                        std::uniform_real_distribution<float> dist(range.min, range.max);
                        j->q = dist(rng);
                    }
                }
                robot_->forwardKinematics();
            }
            ImGui::SameLine();
            if (poses_.sweep_active) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18F, 0.55F, 0.28F, 1.0F));
                if (ImGui::Button("Stop Sweep")) {
                    poses_.stopSweep();
                }
                ImGui::PopStyleColor();
            } else if (ImGui::Button("Sweep")) {
                poses_.sweep_active = true;
            }
            if (poses_.sweep_active) {
                ImGui::SetNextItemWidth(-1.0F);
                ImGui::SliderFloat("##SweepSpeed", &poses_.sweep_speed, 0.2F, 3.0F, "Speed: %.1fx",
                                   ImGuiSliderFlags_AlwaysClamp);
            }

            if (ImGui::TreeNode("Poses (YAML / Presets)")) {
                if (ImGui::SmallButton("Copy YAML")) {
                    const std::string yaml =
                        editor::formatJointPositionsYaml(editor::captureJointPositions(*robot_));
                    ImGui::SetClipboardText(yaml.c_str());
                    poses_.setFeedback("Copied pose YAML", GetTime(), 2.0);
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("Paste YAML")) {
                    const char* clip = ImGui::GetClipboardText();
                    const auto parsed = editor::parseJointPositionsYaml(clip ? clip : "");
                    if (parsed.empty()) {
                        poses_.setFeedback("Clipboard has no valid 'joint: value' lines", GetTime(),
                                           2.5);
                    } else {
                        poses_.stopSweep();
                        const size_t n = editor::applyJointPositions(*robot_, parsed, true);
                        poses_.setFeedback(
                            n > 0 ? fmt::format("Applied {} joint{}", n, n == 1 ? "" : "s")
                                  : "No matching joint names found",
                            GetTime(), 2.5);
                    }
                }
                if (poses_.hasVisibleFeedback(GetTime())) {
                    ImGui::SameLine();
                    ImGui::TextDisabled("%s", poses_.feedback_msg.c_str());
                }

                const float save_btn_w =
                    ImGui::CalcTextSize("Save").x + ImGui::GetStyle().FramePadding.x * 2.0F;
                ImGui::SetNextItemWidth(std::max(80.0F, ImGui::GetContentRegionAvail().x -
                                                            save_btn_w -
                                                            ImGui::GetStyle().ItemSpacing.x));
                const bool enter_save =
                    ImGui::InputTextWithHint("##PoseName", "Pose name...", &poses_.new_pose_name,
                                             ImGuiInputTextFlags_EnterReturnsTrue);
                ImGui::SameLine();
                const std::string trimmed_pose = editor::trimWhitespace(poses_.new_pose_name);
                const bool can_save = !trimmed_pose.empty();
                if (!can_save) ImGui::BeginDisabled();
                if ((ImGui::Button("Save") || enter_save) && can_save) {
                    poses_.saved_poses[trimmed_pose] = editor::captureJointPositions(*robot_);
                    poses_.setFeedback(fmt::format("Saved '{}'", trimmed_pose), GetTime(), 2.0);
                    poses_.new_pose_name.clear();
                }
                if (!can_save) ImGui::EndDisabled();

                std::string pose_to_delete;
                for (const auto& [pose_name, pose_vals] : poses_.saved_poses) {
                    ImGui::PushID(pose_name.c_str());
                    if (ImGui::SmallButton("Apply")) {
                        poses_.stopSweep();
                        editor::applyJointPositions(*robot_, pose_vals, true);
                    }
                    ImGui::SameLine();
                    if (ImGui::SmallButton("X")) {
                        pose_to_delete = pose_name;
                    }
                    ImGui::SameLine();
                    ImGui::TextUnformatted(pose_name.c_str());
                    ImGui::PopID();
                }
                if (!pose_to_delete.empty()) {
                    poses_.saved_poses.erase(pose_to_delete);
                }
                ImGui::TreePop();
            }

            ImGui::Separator();

            if (ImGui::BeginChild("##JointStatesList", ImVec2(0, 0))) {
                for (const auto& j : joints) {
                    ImGui::PushID(j.get());
                    const bool is_selected = (selected_node_ == j);
                    const char* display_name =
                        j->joint.name.empty() ? "(unnamed)" : j->joint.name.c_str();

                    // Separate fixed ID from TextUnformatted so '##' in joint names never
                    // truncates or collides with "##q".
                    if (ImGui::Selectable("##select", is_selected,
                                          ImGuiSelectableFlags_AllowOverlap)) {
                        selectNode(j);
                    }
                    ImGui::SameLine(0.0F, 0.0F);
                    ImGui::TextUnformatted(display_name);

                    if (const auto& mimic = j->joint.mimic; mimic && !mimic->joint.empty()) {
                        ImGui::TextDisabled("  mimic: %s", mimic->joint.c_str());
                    }

                    drawJointPoseSlider(j, "##q", true);
                    ImGui::Spacing();
                    ImGui::PopID();
                }
            }
            ImGui::EndChild();
        }
    }
    ImGui::End();
}

urdf::LinkNodePtr App::mirrorableLinkForSelection() const {
    if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        return !link->parent.expired() ? link : nullptr;
    }
    if (auto joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        return (joint->child && !joint->child->parent.expired()) ? joint->child : nullptr;
    }
    return nullptr;
}

void App::openMirrorModal(const urdf::LinkNodePtr& link) {
    if (!link || link->parent.expired()) return;
    MirrorModal modal;
    modal.source_link = link;
    const auto suggested = suggestMirrorNamingForLink(link, modal.axis);
    modal.find_str = suggested.first;
    modal.replace_str = suggested.second;
    openModal(std::move(modal));
}

void App::drawActiveModal() {
    if (std::holds_alternative<std::monostate>(active_modal_)) {
        modal_needs_open_ = false;
        return;
    }

    const char* title = std::visit(
        []([[maybe_unused]] const auto& modal) -> const char* {
            using T = std::decay_t<decltype(modal)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                return "";
            } else {
                return T::kTitle;
            }
        },
        active_modal_);

    if (modal_needs_open_) {
        ImGui::OpenPopup(title);
        modal_needs_open_ = false;
    }

    bool close_modal = false;
    std::function<void()> deferred_action;

    if (ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        // Ignore Escape on the same frame an InputText consumed it to cancel/unfocus editing.
        const bool escape_dismiss = !ImGui::GetIO().WantTextInput && !ImGui::IsAnyItemActive() &&
                                    ImGui::IsKeyPressed(ImGuiKey_Escape, false);
        std::visit(
            [&]([[maybe_unused]] auto& modal) {
                using T = std::decay_t<decltype(modal)>;
                if constexpr (std::is_same_v<T, ValidationModal>) {
                    bool has_errors = false;
                    for (const auto& msg : modal.messages) {
                        if (msg.level == urdf::ValidationMessage::kError) has_errors = true;
                        drawValidationMessage(msg);
                    }
                    ImGui::Separator();
                    if (has_errors) {
                        ImGui::Text("Errors must be fixed before saving.");
                        if (ImGui::Button("OK") || escape_dismiss) {
                            close_modal = true;
                        }
                    } else {
                        if (ImGui::Button("Save anyway")) {
                            deferred_action = [this, save_path = std::move(modal.save_path)]() {
                                if (writeRobotToPath(save_path)) {
                                    LOG_F(INFO, "Saved with warnings: %s", save_path.c_str());
                                }
                            };
                            close_modal = true;
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("Cancel") || escape_dismiss) {
                            close_modal = true;
                        }
                    }
                } else if constexpr (std::is_same_v<T, DiscardModal>) {
                    ImGui::Text("You have unsaved changes. Discard them?");
                    ImGui::Separator();
                    if (ImGui::Button("Discard")) {
                        deferred_action = std::move(modal.action);
                        close_modal = true;
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Cancel") || escape_dismiss) {
                        close_modal = true;
                    }
                } else if constexpr (std::is_same_v<T, LoadErrorModal>) {
                    if (modal.missing_xacro) {
                        ImGui::TextColored(ImVec4(1.0F, 0.72F, 0.25F, 1.0F),
                                           "Xacro tool not found:");
                    } else {
                        ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F),
                                           "Failed to load URDF file:");
                    }
                    ImGui::Spacing();
                    const float wrap_w = ImGui::GetFontSize() * 38.0F;
                    const ImVec2 text_sz =
                        ImGui::CalcTextSize(modal.message.c_str(), nullptr, false, wrap_w);
                    const float box_h = std::min(300.0F, std::max(40.0F, text_sz.y + 12.0F));
                    if (ImGui::BeginChild("##LoadErrorMsg", ImVec2(wrap_w + 20.0F, box_h), false)) {
                        ImGui::PushTextWrapPos(wrap_w);
                        ImGui::TextUnformatted(modal.message.c_str());
                        ImGui::PopTextWrapPos();
                    }
                    ImGui::EndChild();
                    ImGui::Separator();
                    if (modal.missing_xacro) {
                        const std::string install_cmd = urdf::xacroInstallCommand();
                        if (ImGui::Button(fmt::format("Copy '{}'", install_cmd).c_str())) {
                            ImGui::SetClipboardText(install_cmd.c_str());
                            modal.copied_until = GetTime() + 1.5;
                        }
                        if (GetTime() < modal.copied_until) {
                            ImGui::SameLine();
                            ImGui::TextColored(ImVec4(0.25F, 0.9F, 0.35F, 1.0F), "Copied!");
                        }
                        ImGui::SameLine();
                    }
                    if (ImGui::Button("OK") || escape_dismiss) {
                        close_modal = true;
                    }
                } else if constexpr (std::is_same_v<T, SaveErrorModal>) {
                    ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "Failed to save URDF file:");
                    ImGui::Spacing();
                    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 35.0F);
                    ImGui::TextWrapped("%s", modal.message.c_str());
                    ImGui::PopTextWrapPos();
                    ImGui::Separator();
                    if (ImGui::Button("OK") || escape_dismiss) {
                        close_modal = true;
                    }
                } else if constexpr (std::is_same_v<T, XacroArgsModal>) {
                    const std::string filename =
                        std::filesystem::path(modal.path).filename().string();
                    ImGui::Text("Expand %s", filename.c_str());
                    ImGui::TextDisabled(
                        "Override <xacro:arg> values if needed. Saving later writes a new .urdf "
                        "file.");
                    ImGui::Separator();

                    const float row_h = ImGui::GetFrameHeightWithSpacing();
                    const float list_h =
                        std::min(260.0F, static_cast<float>(modal.args.size()) * row_h + 12.0F);
                    if (ImGui::BeginTable(
                            "##XacroArgsTable", 2,
                            ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp,
                            ImVec2(460.0F, list_h))) {
                        ImGui::TableSetupColumn("Arg", ImGuiTableColumnFlags_WidthStretch, 0.45F);
                        ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch, 0.55F);
                        for (size_t i = 0; i < modal.args.size(); ++i) {
                            ImGui::PushID(static_cast<int>(i));
                            ImGui::TableNextRow();
                            ImGui::TableNextColumn();
                            ImGui::AlignTextToFramePadding();
                            ImGui::TextUnformatted(modal.args[i].name.c_str());
                            ImGui::TableNextColumn();
                            ImGui::SetNextItemWidth(-1.0F);
                            const char* hint = modal.args[i].has_default ? "" : "(unset)";
                            ImGui::InputTextWithHint("##val", hint, &modal.args[i].current_value);
                            ImGui::PopID();
                        }
                        ImGui::EndTable();
                    }

                    ImGui::Separator();
                    if (ImGui::Button("Expand & Open")) {
                        // Only forward arguments the user explicitly modified (or filled in when
                        // unset) so expression defaults like "$(find pkg)/..." or "${2*pi}" still
                        // evaluate in xacro.
                        std::vector<std::pair<std::string, std::string>> overrides;
                        for (const auto& arg : modal.args) {
                            const bool changed = arg.has_default
                                                     ? (arg.current_value != arg.original_default)
                                                     : !arg.current_value.empty();
                            if (changed) {
                                overrides.emplace_back(arg.name, arg.current_value);
                            }
                        }
                        deferred_action = [this, xacro_path = std::move(modal.path),
                                           xacro_overrides = std::move(overrides)]() {
                            loadDocumentFromDisk(xacro_path, /*is_xacro=*/true, xacro_overrides);
                        };
                        close_modal = true;
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Cancel") || escape_dismiss) {
                        close_modal = true;
                    }
                } else if constexpr (std::is_same_v<T, MirrorModal>) {
                    if (!modal.source_link || modal.source_link->parent.expired() || !robot_) {
                        close_modal = true;
                        return;
                    }

                    ImGui::Text("Source subtree: %s", modal.source_link->link.name.c_str());
                    ImGui::Separator();

                    ImGui::Text("Mirror plane (in parent link frame):");
                    int axis_idx = static_cast<int>(modal.axis);
                    bool axis_changed = false;
                    axis_changed |= ImGui::RadioButton("Y (Left <-> Right)", &axis_idx,
                                                       static_cast<int>(urdf::MirrorAxis::kY));
                    axis_changed |= ImGui::RadioButton("X (Front <-> Back)", &axis_idx,
                                                       static_cast<int>(urdf::MirrorAxis::kX));
                    axis_changed |= ImGui::RadioButton("Z (Top <-> Bottom)", &axis_idx,
                                                       static_cast<int>(urdf::MirrorAxis::kZ));
                    if (axis_changed) {
                        modal.axis = static_cast<urdf::MirrorAxis>(axis_idx);
                        if (!modal.custom_naming) {
                            const auto suggested =
                                suggestMirrorNamingForLink(modal.source_link, modal.axis);
                            modal.find_str = suggested.first;
                            modal.replace_str = suggested.second;
                        }
                    }

                    ImGui::Spacing();
                    ImGui::Text("Name replacement (applied to all mirrored links & joints):");
                    if (ImGui::InputText("Find##mirror_find", &modal.find_str)) {
                        modal.custom_naming = true;
                    }
                    if (ImGui::InputText("Replace##mirror_replace", &modal.replace_str)) {
                        modal.custom_naming = true;
                    }

                    // Live rename preview using the exact same deduplication logic as
                    // mirrorSubtree().
                    std::set<std::string> existing_links;
                    std::set<std::string> existing_joints;
                    robot_->forEveryLink(
                        [&](const urdf::LinkNodePtr& l) { existing_links.insert(l->link.name); });
                    robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                        existing_joints.insert(j->joint.name);
                    });

                    const std::string link_preview =
                        urdf::uniqueMirrorName(modal.source_link->link.name, modal.find_str,
                                               modal.replace_str, existing_links);
                    ImGui::TextDisabled("Preview: %s -> %s", modal.source_link->link.name.c_str(),
                                        link_preview.c_str());
                    if (auto p_joint = modal.source_link->parent.lock()) {
                        const std::string joint_preview =
                            urdf::uniqueMirrorName(p_joint->joint.name, modal.find_str,
                                                   modal.replace_str, existing_joints);
                        ImGui::TextDisabled("  joint: %s -> %s", p_joint->joint.name.c_str(),
                                            joint_preview.c_str());
                    }

                    ImGui::Spacing();
                    ImGui::Checkbox("Mirror mesh scale", &modal.mirror_mesh_scale);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip(
                            "Negates mesh scale along the mirror axis.\n"
                            "Uncheck if you plan to assign a separate mirrored mesh file.");
                    }

                    ImGui::Separator();
                    if (ImGui::Button("Mirror")) {
                        urdf::MirrorOptions opts;
                        opts.axis = modal.axis;
                        opts.find_str = modal.find_str;
                        opts.replace_str = modal.replace_str;
                        opts.mirror_mesh_scale = modal.mirror_mesh_scale;
                        command_buffer_.add(std::make_shared<MirrorSubtreeCommand>(
                            modal.source_link, robot_, shader_, std::move(opts)));
                        close_modal = true;
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Cancel") || escape_dismiss) {
                        close_modal = true;
                    }
                } else if constexpr (std::is_same_v<T, AboutModal>) {
                    ImGui::Text("URDF Editor");
                    ImGui::TextDisabled(
                        "Platform-agnostic WYSIWYG editor for ROS URDF robot descriptions.");
                    ImGui::Separator();
                    ImGui::Text("Built with: raylib, Dear ImGui, raygizmo, pugixml, Assimp, NFD.");
                    ImGui::Spacing();
                    ImGui::Text(
                        "Camera: MMB or two-finger scroll to orbit, Shift to pan, Ctrl+scroll to "
                        "zoom.\nDouble-click a link/joint (or press F) to focus; Shift+F focuses "
                        "root.");
                    ImGui::Separator();
                    if (ImGui::Button("Close") || escape_dismiss) {
                        close_modal = true;
                    }
                }
            },
            active_modal_);

        if (close_modal) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    } else if (!ImGui::IsPopupOpen(title)) {
        // Popup is genuinely closed (not merely clipped/minimized); release its modal payload.
        close_modal = true;
    }

    if (close_modal) {
        active_modal_.emplace<std::monostate>();
    }
    if (deferred_action) {
        deferred_action();
    }
}
