#include <app.h>
#include <editor_utils.h>
#include <fmt/format.h>
#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <filesystem>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace {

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

const char* jointValueFormat(const urdf::Joint& joint, bool display_degrees) {
    if (joint.type == urdf::Joint::kPrismatic) return "%.3f m";
    return display_degrees ? "%.1f deg" : "%.3f rad";
}

}  // namespace

void App::drawValidationMessage(const urdf::ValidationMessage& msg) {
    if (msg.level == urdf::ValidationMessage::kError) {
        ImGui::TextColored(ImVec4(1.0F, 0.2F, 0.2F, 1.0F), "Error: %s", msg.message.c_str());
    } else {
        ImGui::TextColored(ImVec4(1.0F, 0.8F, 0.0F, 1.0F), "Warning: %s", msg.message.c_str());
    }
}

std::pair<float, float> App::jointSliderRange(const urdf::Joint& joint) {
    float min_val = (joint.type == urdf::Joint::kPrismatic) ? -kPrismaticDefaultRange : -PI;
    float max_val = (joint.type == urdf::Joint::kPrismatic) ? kPrismaticDefaultRange : PI;
    if (joint.limit && joint.type != urdf::Joint::kContinuous) {
        const float lo = joint.limit->lower;
        const float hi = joint.limit->upper;
        constexpr float kMaxSliderBound = (FLT_MAX * 0.5F) / RAD2DEG;
        if (std::isfinite(lo) && std::isfinite(hi) && hi > lo && lo >= -kMaxSliderBound &&
            hi <= kMaxSliderBound && std::isfinite(hi - lo)) {
            min_val = lo;
            max_val = hi;
        }
    }
    return {min_val, max_val};
}

void App::drawJointPoseSlider(const urdf::JointNodePtr& joint, const char* label, bool full_width) {
    const auto [min_rad, max_rad] = jointSliderRange(joint->joint);
    const bool use_deg = bDisplayDegrees_ && joint->joint.type != urdf::Joint::kPrismatic;
    const bool is_mimic = joint->joint.isMimic();
    if (is_mimic) ImGui::BeginDisabled();
    if (full_width) ImGui::SetNextItemWidth(-1.0F);
    float display_q = editor::radiansToDisplayAngle(joint->q, use_deg);
    const float display_min = editor::radiansToDisplayAngle(min_rad, use_deg);
    const float display_max = editor::radiansToDisplayAngle(max_rad, use_deg);
    if (ImGui::SliderFloat(label, &display_q, display_min, display_max,
                           jointValueFormat(joint->joint, bDisplayDegrees_))) {
        joint->q = editor::displayAngleToRadians(display_q, use_deg);
        robot_->forwardKinematics();
    }
    if (is_mimic) ImGui::EndDisabled();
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

void App::drawXmlPreviewPanel() {
    if (!bShowXmlPreview_ || !robot_) return;

    const uint64_t rev = command_buffer_.revision();
    auto refreshXml = [&]() {
        xml_preview_cache_ = urdf::exportRobotToString(*robot_);
        xml_preview_robot_ = robot_.get();
        xml_preview_revision_ = rev;
        xml_preview_lines_ =
            static_cast<size_t>(
                std::count(xml_preview_cache_.begin(), xml_preview_cache_.end(), '\n')) +
            (!xml_preview_cache_.empty() && xml_preview_cache_.back() != '\n' ? 1 : 0);
    };

    if (xml_preview_robot_ != robot_.get() || xml_preview_revision_ != rev) {
        refreshXml();
    }

    ImGui::SetNextWindowSize(ImVec2(560, 460), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("URDF XML Preview", &bShowXmlPreview_)) {
        if (ImGui::Button("Copy XML")) {
            ImGui::SetClipboardText(xml_preview_cache_.c_str());
            xml_copied_until_ = GetTime() + 1.5;
        }
        ImGui::SameLine();
        if (ImGui::Button("Refresh")) {
            refreshXml();
        }
        if (GetTime() < xml_copied_until_) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(0.25F, 0.9F, 0.35F, 1.0F), "Copied!");
        }
        const std::string stats =
            fmt::format("{} lines  |  {:.1f} KB", xml_preview_lines_,
                        static_cast<double>(xml_preview_cache_.size()) / 1024.0);
        const float stats_w = ImGui::CalcTextSize(stats.c_str()).x;
        const float left_edge = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;
        const float start_x = ImGui::GetWindowContentRegionMax().x - stats_w;
        if (start_x > left_edge + 12.0F) {
            ImGui::SameLine(start_x);
            ImGui::TextDisabled("%s", stats.c_str());
        }

        ImGui::Separator();
        ImGui::InputTextMultiline("##UrdfXmlPreview", xml_preview_cache_.data(),
                                  xml_preview_cache_.size() + 1, ImVec2(-1.0F, -1.0F),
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
        if (robot_) {
            std::string summary = fmt::format(
                "Links: {}  |  Joints: {} ({} DOF)  |  Mass: {:.2f} kg", robot_stats_.link_count,
                robot_stats_.joint_count, robot_stats_.dof_count, robot_stats_.total_mass);
            if (robot_stats_.has_bounds) {
                summary += fmt::format("  |  Bounds: {:.2f} x {:.2f} x {:.2f} m",
                                       robot_stats_.bounds_size.x, robot_stats_.bounds_size.y,
                                       robot_stats_.bounds_size.z);
            }
            ImGui::TextUnformatted(summary.c_str());
            const float left_edge = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;

            // Right-aligned quick mode indicators.
            const char* proj_str = (camera_.projection == CAMERA_ORTHOGRAPHIC) ? "Ortho" : "Persp";
            const char* unit_str = bDisplayDegrees_ ? "Deg" : "Rad";
            std::string col_str;
            if (bCheckSelfCollisions_) {
                col_str = self_collisions_.empty()
                              ? "0 collisions"
                              : fmt::format("{} self-collision{}", self_collisions_.size(),
                                            self_collisions_.size() == 1 ? "" : "s");
            }
            const float pad_x = ImGui::GetStyle().FramePadding.x * 2.0F;
            const float item_sp = ImGui::GetStyle().ItemSpacing.x;
            float right_w = ImGui::CalcTextSize(proj_str).x + pad_x +
                            ImGui::CalcTextSize(unit_str).x + pad_x + item_sp;
            if (bGizmoSnap_) {
                right_w += ImGui::CalcTextSize("Snap").x + item_sp;
            }
            if (bCheckSelfCollisions_) {
                right_w += ImGui::CalcTextSize(col_str.c_str()).x + pad_x + item_sp;
            }
            const float start_x = ImGui::GetWindowContentRegionMax().x - right_w;
            if (start_x > left_edge + 12.0F) {
                ImGui::SameLine(start_x);
                if (bCheckSelfCollisions_) {
                    const ImVec4 col = self_collisions_.empty() ? ImVec4(0.25F, 0.85F, 0.35F, 1.0F)
                                                                : ImVec4(1.0F, 0.3F, 0.35F, 1.0F);
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    if (ImGui::SmallButton(fmt::format("{}###status_col", col_str).c_str())) {
                        bShowJointStates_ = true;
                    }
                    ImGui::PopStyleColor();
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
            }
        } else {
            ImGui::TextDisabled("No robot loaded");
        }
    }
    ImGui::End();
    ImGui::PopStyleVar(3);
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
            refreshAnalysisCaches();
        }
        if (bCheckSelfCollisions_) {
            if (self_collisions_.empty()) {
                ImGui::TextColored(ImVec4(0.25F, 0.85F, 0.35F, 1.0F), "No self-collisions");
            } else {
                ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.35F, 1.0F),
                                   "%zu self-collision%s detected:", self_collisions_.size(),
                                   self_collisions_.size() == 1 ? "" : "s");
                const float list_h =
                    std::min(110.0F, static_cast<float>(self_collisions_.size()) *
                                             ImGui::GetTextLineHeightWithSpacing() +
                                         6.0F);
                if (ImGui::BeginChild("##SelfCollisionList", ImVec2(0.0F, list_h))) {
                    for (const auto& pair : self_collisions_) {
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
                        const std::string text = fmt::format("  {} <-> {}", pair.link_a->link.name,
                                                             pair.link_b->link.name);
                        ImGui::TextUnformatted(text.c_str());
                        ImGui::PopID();
                        ImGui::PopID();
                    }
                }
                ImGui::EndChild();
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
                static std::mt19937 rng{std::random_device{}()};
                for (const auto& j : joints) {
                    if (j->joint.isMimic()) continue;
                    const auto [min_val, max_val] = jointSliderRange(j->joint);
                    std::uniform_real_distribution<float> dist(min_val, max_val);
                    j->q = dist(rng);
                }
                robot_->forwardKinematics();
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
    mirror_source_link_ = link;
    mirror_axis_ = urdf::MirrorAxis::kY;
    mirror_mesh_scale_ = true;
    mirror_custom_naming_ = false;

    const auto suggested = suggestMirrorNamingForLink(link, mirror_axis_);
    mirror_find_ = suggested.first;
    mirror_replace_ = suggested.second;
    pending_mirror_ = true;
}

void App::drawMirrorModal() {
    if (pending_mirror_) {
        ImGui::OpenPopup("Mirror Subtree");
        pending_mirror_ = false;
    }

    if (ImGui::BeginPopupModal("Mirror Subtree", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (!mirror_source_link_ || mirror_source_link_->parent.expired() || !robot_) {
            mirror_source_link_.reset();
            ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
            return;
        }

        ImGui::Text("Source subtree: %s", mirror_source_link_->link.name.c_str());
        ImGui::Separator();

        ImGui::Text("Mirror plane (in parent link frame):");
        int axis_idx = static_cast<int>(mirror_axis_);
        bool axis_changed = false;
        axis_changed |= ImGui::RadioButton("Y (Left <-> Right)", &axis_idx,
                                           static_cast<int>(urdf::MirrorAxis::kY));
        axis_changed |= ImGui::RadioButton("X (Front <-> Back)", &axis_idx,
                                           static_cast<int>(urdf::MirrorAxis::kX));
        axis_changed |= ImGui::RadioButton("Z (Top <-> Bottom)", &axis_idx,
                                           static_cast<int>(urdf::MirrorAxis::kZ));
        if (axis_changed) {
            mirror_axis_ = static_cast<urdf::MirrorAxis>(axis_idx);
            if (!mirror_custom_naming_) {
                const auto suggested =
                    suggestMirrorNamingForLink(mirror_source_link_, mirror_axis_);
                mirror_find_ = suggested.first;
                mirror_replace_ = suggested.second;
            }
        }

        ImGui::Spacing();
        ImGui::Text("Name replacement (applied to all mirrored links & joints):");
        if (ImGui::InputText("Find##mirror_find", &mirror_find_)) {
            mirror_custom_naming_ = true;
        }
        if (ImGui::InputText("Replace##mirror_replace", &mirror_replace_)) {
            mirror_custom_naming_ = true;
        }

        // Live rename preview using the exact same deduplication logic as mirrorSubtree().
        std::set<std::string> existing_links;
        std::set<std::string> existing_joints;
        robot_->forEveryLink(
            [&](const urdf::LinkNodePtr& l) { existing_links.insert(l->link.name); });
        robot_->forEveryJoint(
            [&](const urdf::JointNodePtr& j) { existing_joints.insert(j->joint.name); });

        const std::string link_preview = urdf::uniqueMirrorName(
            mirror_source_link_->link.name, mirror_find_, mirror_replace_, existing_links);
        ImGui::TextDisabled("Preview: %s -> %s", mirror_source_link_->link.name.c_str(),
                            link_preview.c_str());
        if (auto p_joint = mirror_source_link_->parent.lock()) {
            const std::string joint_preview = urdf::uniqueMirrorName(
                p_joint->joint.name, mirror_find_, mirror_replace_, existing_joints);
            ImGui::TextDisabled("  joint: %s -> %s", p_joint->joint.name.c_str(),
                                joint_preview.c_str());
        }

        ImGui::Spacing();
        ImGui::Checkbox("Mirror mesh scale", &mirror_mesh_scale_);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(
                "Negates mesh scale along the mirror axis.\n"
                "Uncheck if you plan to assign a separate mirrored mesh file.");
        }

        ImGui::Separator();
        if (ImGui::Button("Mirror")) {
            urdf::MirrorOptions opts;
            opts.axis = mirror_axis_;
            opts.find_str = mirror_find_;
            opts.replace_str = mirror_replace_;
            opts.mirror_mesh_scale = mirror_mesh_scale_;
            command_buffer_.add(
                std::make_shared<MirrorSubtreeCommand>(mirror_source_link_, robot_, shader_, opts,
                                                       [this](const urdf::JointNodePtr& detached) {
                                                           clearSelectionIfInSubtree(detached);
                                                       }));
            mirror_source_link_.reset();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            mirror_source_link_.reset();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}

void App::drawXacroArgsModal() {
    if (pending_xacro_args_) {
        ImGui::OpenPopup("Xacro Arguments");
        pending_xacro_args_ = false;
    }

    if (ImGui::BeginPopupModal("Xacro Arguments", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        const std::string filename = std::filesystem::path(pending_xacro_path_).filename().string();
        ImGui::Text("Expand %s", filename.c_str());
        ImGui::TextDisabled(
            "Override <xacro:arg> values if needed. Saving later writes a new .urdf file.");
        ImGui::Separator();

        const float row_h = ImGui::GetFrameHeightWithSpacing();
        const float list_h =
            std::min(260.0F, static_cast<float>(pending_xacro_args_list_.size()) * row_h + 12.0F);
        if (ImGui::BeginTable("##XacroArgsTable", 2,
                              ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp,
                              ImVec2(460.0F, list_h))) {
            ImGui::TableSetupColumn("Arg", ImGuiTableColumnFlags_WidthStretch, 0.45F);
            ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch, 0.55F);
            for (size_t i = 0; i < pending_xacro_args_list_.size(); ++i) {
                ImGui::PushID(static_cast<int>(i));
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::AlignTextToFramePadding();
                ImGui::TextUnformatted(pending_xacro_args_list_[i].name.c_str());
                ImGui::TableNextColumn();
                ImGui::SetNextItemWidth(-1.0F);
                const char* hint = pending_xacro_args_list_[i].has_default ? nullptr : "(unset)";
                ImGui::InputTextWithHint("##val", hint ? hint : "",
                                         &pending_xacro_args_list_[i].current_value);
                ImGui::PopID();
            }
            ImGui::EndTable();
        }

        ImGui::Separator();
        if (ImGui::Button("Expand & Open")) {
            // Only forward arguments the user explicitly modified (or filled in when unset) so
            // expression defaults like "$(find pkg)/..." or "${2*pi}" still evaluate in xacro.
            std::vector<std::pair<std::string, std::string>> overrides;
            for (const auto& arg : pending_xacro_args_list_) {
                const bool changed = arg.has_default ? (arg.current_value != arg.original_default)
                                                     : !arg.current_value.empty();
                if (changed) {
                    overrides.emplace_back(arg.name, arg.current_value);
                }
            }
            const std::string path = std::move(pending_xacro_path_);
            pending_xacro_path_.clear();
            pending_xacro_args_list_.clear();
            ImGui::CloseCurrentPopup();
            loadXacroFile(path, overrides);
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
            pending_xacro_path_.clear();
            pending_xacro_args_list_.clear();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}
