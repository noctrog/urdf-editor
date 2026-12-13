#include <app.h>
#include <editor_utils.h>
#include <fmt/format.h>
#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>
#include <raymath.h>
#include <robot.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <nfd.hpp>
#include <random>
#include <set>
#include <utility>

namespace {

constexpr float kSplitterWidth = 5.0F;
constexpr float kRobotTableHeight = 300.0F;
constexpr float kMaterialEditorReserveHeight = 200.0F;
constexpr float kMinPropertiesHeight = 80.0F;
constexpr float kMinGeometryDim = 0.001F;

std::pair<float, float> jointSliderRange(const urdf::Joint& joint, float prismatic_default) {
    float min_val = (joint.type == urdf::Joint::kPrismatic) ? -prismatic_default : -PI;
    float max_val = (joint.type == urdf::Joint::kPrismatic) ? prismatic_default : PI;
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

const char* jointValueFormat(const urdf::Joint& joint, bool display_degrees) {
    if (joint.type == urdf::Joint::kPrismatic) return "%.3f m";
    return display_degrees ? "%.1f deg" : "%.3f rad";
}

// Draws a preview-only slider for an articulated joint (disabled when driven by <mimic>).
void drawJointPoseSlider(const urdf::JointNodePtr& joint, const urdf::RobotPtr& robot,
                         const char* label, float prismatic_default, bool display_degrees,
                         bool full_width = false) {
    const auto [min_rad, max_rad] = jointSliderRange(joint->joint, prismatic_default);
    const bool use_deg = display_degrees && joint->joint.type != urdf::Joint::kPrismatic;
    const bool is_mimic = joint->joint.isMimic();
    if (is_mimic) ImGui::BeginDisabled();
    if (full_width) ImGui::SetNextItemWidth(-1.0F);
    float display_q = editor::radiansToDisplayAngle(joint->q, use_deg);
    const float display_min = editor::radiansToDisplayAngle(min_rad, use_deg);
    const float display_max = editor::radiansToDisplayAngle(max_rad, use_deg);
    if (ImGui::SliderFloat(label, &display_q, display_min, display_max,
                           jointValueFormat(joint->joint, display_degrees))) {
        joint->q = editor::displayAngleToRadians(display_q, use_deg);
        robot->forwardKinematics();
    }
    if (is_mimic) ImGui::EndDisabled();
}

template <typename T, typename Snapshot, typename DrawFn>
void editUndoable(CommandBuffer& cmd_buf, Snapshot& snapshot, T& value,
                  std::function<T*()> resolver, DrawFn&& draw,
                  std::function<void()> post_action = nullptr,
                  std::function<void(T&)> clamp = nullptr) {
    T pre = value;
    draw();
    if (ImGui::IsItemActivated()) snapshot = pre;
    if (ImGui::IsItemDeactivatedAfterEdit()) {
        if (auto* snap = std::get_if<T>(&snapshot)) {
            if (clamp) clamp(value);
            cmd_buf.add(std::make_shared<UpdatePropertyCommand<T>>(std::move(resolver), *snap,
                                                                   value, std::move(post_action)));
            snapshot = std::monostate{};
        }
    }
}

template <typename T, typename DrawFieldsFn>
void drawOptionalSection(CommandBuffer& cmd_buf, const char* section_label,
                         const char* create_label, const char* delete_label, std::optional<T>& opt,
                         T default_value, DrawFieldsFn&& draw_fields) {
    if (opt) {
        if (ImGui::TreeNode(section_label)) {
            draw_fields(*opt);
            if (ImGui::Button(delete_label)) {
                auto old_val = *opt;
                cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<T>>>(
                    opt, old_val, std::nullopt));
            }
            ImGui::TreePop();
        }
    } else {
        if (ImGui::Button(create_label)) {
            cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<T>>>(
                opt, std::nullopt, std::move(default_value)));
        }
    }
}

}  // namespace

void App::drawRobotTree() {
    if (robot_) {
        auto robot = robot_;
        inputTextUndoableWithResolver(
            "Robot##robot_name", robot->getMutableName(),
            [robot]() { return &robot->getMutableName(); }, nullptr, "Robot name...");
    }
    ImGui::InputTextWithHint("##tree_filter", "Search...", tree_filter_, sizeof(tree_filter_));

    // Build visibility set when filtering
    bool filtering = tree_filter_[0] != '\0';
    std::set<void*> visible;
    if (filtering && robot_) {
        auto toLower = [](std::string s) -> std::string {
            std::transform(s.begin(), s.end(), s.begin(),
                           [](unsigned char c) { return std::tolower(c); });
            return s;
        };

        std::string filter_lower = toLower(tree_filter_);

        std::function<bool(const urdf::LinkNodePtr&)> mark =
            [&](const urdf::LinkNodePtr& link) -> bool {
            bool self_match = toLower(link->link.name).find(filter_lower) != std::string::npos;
            bool child_match = false;
            for (const auto& joint : link->children) {
                bool joint_match =
                    toLower(joint->joint.name).find(filter_lower) != std::string::npos;
                bool subtree_match = mark(joint->child);
                if (joint_match || subtree_match) {
                    visible.insert(joint.get());
                    child_match = true;
                }
            }
            if (self_match || child_match) {
                visible.insert(link.get());
                return true;
            }
            return false;
        };
        mark(robot_->getRoot());
    }

    ImGuiTableFlags table_flags = ImGuiTableFlags_BordersV | ImGuiTableFlags_BordersOuterH |
                                  ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable |
                                  ImGuiTableFlags_Hideable | ImGuiTableFlags_NoBordersInBody |
                                  ImGuiTableFlags_ScrollY;

    if (ImGui::BeginTable("robot table", 2, table_flags, ImVec2(0, kRobotTableHeight))) {
        ImGui::TableSetupColumn(
            "Name", ImGuiTableColumnFlags_NoHide | ImGuiTableColumnFlags_WidthStretch, 0.75F);
        ImGui::TableSetupColumn(
            "Type", ImGuiTableColumnFlags_NoHide | ImGuiTableColumnFlags_WidthStretch, 0.25F);
        ImGui::TableHeadersRow();

        if (!robot_) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::Text("--");
            ImGui::TableNextColumn();
            ImGui::Text("--");
        } else {
            ImGuiTreeNodeFlags tree_flags = ImGuiTreeNodeFlags_DefaultOpen |
                                            ImGuiTreeNodeFlags_OpenOnArrow |
                                            ImGuiTreeNodeFlags_SpanAllColumns;

            float orig_indent = ImGui::GetStyle().IndentSpacing;
            ImGui::GetStyle().IndentSpacing = 10.0F;

            urdf::LinkNodePtr current_link = robot_->getRoot();

            std::function<void(const urdf::LinkNodePtr&)> recursion = [&](auto link) {
                if (!link) return;
                if (filtering && visible.find(link.get()) == visible.end()) return;

                ImGui::TableNextRow();
                ImGui::TableNextColumn();

                ImGuiTreeNodeFlags link_flags =
                    tree_flags | (link->children.empty() ? ImGuiTreeNodeFlags_Leaf : 0) |
                    (link.get() == selected_node_.get() ? ImGuiTreeNodeFlags_Selected : 0);
                if (filtering) {
                    ImGui::SetNextItemOpen(true);
                }

                bool open =
                    ImGui::TreeNodeEx(link.get(), link_flags, "%s", link->link.name.c_str());

                if (ImGui::IsItemHovered()) {
                    hovered_node_ = link;
                }

                if (ImGui::IsItemClicked() && selected_node_ != link) {
                    selectNode(link);
                }

                if (ImGui::BeginPopupContextItem()) {
                    if (selected_node_ != link) {
                        selectNode(link);
                    }
                    if (ImGui::MenuItem("Create Joint")) {
                        command_buffer_.add(
                            std::make_shared<CreateJointCommand>("new_joint", link, robot_));
                    }
                    if (!link->parent.expired()) {
                        if (ImGui::MenuItem("Duplicate")) {
                            duplicateSubtree(link);
                        }
                        if (ImGui::MenuItem("Mirror Subtree...")) {
                            openMirrorModal(link);
                        }
                        ImGui::Separator();
                        if (ImGui::MenuItem("Delete")) {
                            deleteSelectedJoint();
                        }
                    }
                    ImGui::EndPopup();
                }

                // Drop target for joint node
                if (ImGui::BeginDragDropTarget()) {
                    if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("JOINT_NODE")) {
                        if (payload->DataSize == sizeof(urdf::JointNode*)) {
                            urdf::JointNode* raw_joint =
                                *static_cast<urdf::JointNode* const*>(payload->Data);
                            urdf::JointNodePtr dropped_joint_node;
                            robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                                if (j.get() == raw_joint) dropped_joint_node = j;
                            });
                            if (dropped_joint_node && dropped_joint_node->parent.lock() != link) {
                                LOG_F(INFO, "Dropped joint %s onto link %s",
                                      dropped_joint_node->joint.name.c_str(),
                                      link->link.name.c_str());
                                command_buffer_.add(std::make_shared<JointChangeParentCommand>(
                                    dropped_joint_node, link, robot_));
                            }
                        }
                    }
                    ImGui::EndDragDropTarget();
                }

                ImGui::TableNextColumn();
                ImGui::Text("Link");

                if (open) {
                    for (urdf::JointNodePtr& joint : link->children) {
                        if (filtering && visible.find(joint.get()) == visible.end()) continue;

                        ImGui::TableNextRow();
                        ImGui::TableNextColumn();

                        ImGuiTreeNodeFlags joint_flags =
                            tree_flags |
                            (joint.get() == selected_node_.get() ? ImGuiTreeNodeFlags_Selected : 0);
                        if (filtering) {
                            ImGui::SetNextItemOpen(true);
                        }

                        bool joint_open = ImGui::TreeNodeEx(joint.get(), joint_flags, "%s",
                                                            joint->joint.name.c_str());

                        if (ImGui::IsItemHovered()) {
                            hovered_node_ = nullptr;
                        }

                        if (ImGui::IsItemClicked()) {
                            selectNode(joint);
                        }

                        if (ImGui::BeginPopupContextItem()) {
                            if (selected_node_ != joint) {
                                selectNode(joint);
                            }
                            if (joint->child && !joint->child->parent.expired()) {
                                if (ImGui::MenuItem("Duplicate")) {
                                    duplicateSubtree(joint->child);
                                }
                                if (ImGui::MenuItem("Mirror Subtree...")) {
                                    openMirrorModal(joint->child);
                                }
                                ImGui::Separator();
                            }
                            if (ImGui::MenuItem("Delete")) {
                                deleteSelectedJoint();
                            }
                            ImGui::EndPopup();
                        }

                        // Drag source for joint node
                        if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_None)) {
                            urdf::JointNode* joint_ptr = joint.get();
                            ImGui::SetDragDropPayload("JOINT_NODE", &joint_ptr, sizeof(joint_ptr));
                            ImGui::Text("Moving %s", joint->joint.name.c_str());
                            ImGui::EndDragDropSource();
                        }

                        ImGui::TableNextColumn();
                        ImGui::Text("Joint");

                        if (joint_open) {
                            recursion(joint->child);
                            ImGui::TreePop();
                        }
                    }
                    ImGui::TreePop();
                }
            };

            recursion(current_link);

            ImGui::GetStyle().IndentSpacing = orig_indent;
        }

        ImGui::EndTable();
    }
}

void App::drawSideMenu() {
    const Rectangle vp = getViewportRect();
    const float panel_w = vp.x;
    const float panel_h = vp.height;

    ImGui::SetNextWindowPos(ImVec2(0, static_cast<float>(menubar_height_)), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(panel_w, panel_h), ImGuiCond_Always);

    ImGui::Begin("Robot Tree", nullptr,
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoTitleBar);

    drawRobotTree();
    ImGui::Separator();

    // Scrollable properties region that fills space above the material editor
    float avail = ImGui::GetContentRegionAvail().y;
    float props_height = std::max(avail - kMaterialEditorReserveHeight, kMinPropertiesHeight);

    if (ImGui::BeginChild("Properties", ImVec2(0, props_height))) {
        drawNodeProperties();
    }
    ImGui::EndChild();

    ImGui::Separator();
    drawMaterialEditor();

    ImGui::End();

    // Draggable vertical splitter along the right edge of the side panel.
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    ImGui::SetNextWindowPos(ImVec2(panel_w - kSplitterWidth * 0.5F, vp.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(kSplitterWidth, panel_h), ImGuiCond_Always);
    ImGui::Begin("##SidePanelSplitterWin", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoBackground);
    ImGui::InvisibleButton("##SidePanelSplitter", ImVec2(kSplitterWidth, panel_h));
    if (ImGui::IsItemHovered() || ImGui::IsItemActive()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    }
    if (ImGui::IsItemActive()) {
        const float screen_w = static_cast<float>(GetScreenWidth());
        const float min_panel = std::min(kMinSidePanelWidth, std::max(1.0F, screen_w * 0.5F));
        const float max_panel = std::max(min_panel, screen_w - kMinViewportWidth);
        side_panel_width_ =
            std::clamp(side_panel_width_ + ImGui::GetIO().MouseDelta.x, min_panel, max_panel);
    }
    ImGui::End();
    ImGui::PopStyleVar(2);
}

void App::menuPropertiesInertial(urdf::LinkNodePtr link_node) {
    selected_origin_ref_ = {urdf::OriginRef::Kind::kInertial, 0};
    if (auto& inertial = link_node->link.inertial) {
        inputFloatUndoable("Mass", inertial->mass);

        const bool has_collision = !link_node->link.collision.empty();
        const bool has_visual = !link_node->link.visual.empty();
        const bool mass_ok = std::isfinite(inertial->mass) && inertial->mass > 0.0F;

        auto applyComputedInertial = [&](const urdf::Inertial& cur_inertial,
                                         const urdf::GeometryTypePtr& geom,
                                         const std::optional<urdf::Origin>& geom_origin,
                                         const Model* loaded_model, const char* source_label) {
            const urdf::ComputedInertial computed =
                urdf::computeGeometryInertial(cur_inertial.mass, geom, geom_origin, loaded_model);
            if (!computed.valid) {
                inertial_error_ = fmt::format(
                    "Could not compute inertia from {} (open/empty mesh or invalid geometry).",
                    source_label);
                return;
            }
            inertial_error_.clear();
            urdf::Inertial updated = cur_inertial;
            updated.origin = urdf::Origin(computed.center_of_mass, Vector3Zero());
            updated.inertia = computed.inertia;
            auto resolver = [link_node]() -> std::optional<urdf::Inertial>* {
                return &link_node->link.inertial;
            };
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
                    resolver, cur_inertial, updated));
        };

        if (!has_collision || !mass_ok) ImGui::BeginDisabled();
        if (ImGui::Button("Compute from collision")) {
            const Model* mod =
                !link_node->collision_models.empty() ? &link_node->collision_models[0] : nullptr;
            applyComputedInertial(*inertial, link_node->link.collision[0].geometry.type,
                                  link_node->link.collision[0].origin, mod, "collision");
        }
        if (!has_collision || !mass_ok) ImGui::EndDisabled();

        ImGui::SameLine();
        if (!has_visual || !mass_ok) ImGui::BeginDisabled();
        if (ImGui::Button("Compute from visual")) {
            const Model* mod =
                !link_node->visual_models.empty() ? &link_node->visual_models[0] : nullptr;
            applyComputedInertial(*inertial, link_node->link.visual[0].geometry.type,
                                  link_node->link.visual[0].origin, mod, "visual");
        }
        if (!has_visual || !mass_ok) ImGui::EndDisabled();

        if (!inertial_error_.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.3F, 0.3F, 1.0F));
            ImGui::TextWrapped("%s", inertial_error_.c_str());
            ImGui::PopStyleColor();
        }

        originGui(inertial->origin, [link_node]() -> urdf::Origin* {
            return link_node->link.inertial ? &link_node->link.inertial->origin : nullptr;
        });

        if (ImGui::TreeNode("Inertia")) {
            inputFloatUndoable("ixx", inertial->inertia.ixx);
            inputFloatUndoable("iyy", inertial->inertia.iyy);
            inputFloatUndoable("izz", inertial->inertia.izz);
            inputFloatUndoable("ixy", inertial->inertia.ixy);
            inputFloatUndoable("ixz", inertial->inertia.ixz);
            inputFloatUndoable("iyz", inertial->inertia.iyz);
            ImGui::TreePop();
        }
        if (ImGui::Button("Delete inertial")) {
            auto old_inertial = inertial;
            auto resolver = [link_node]() -> std::optional<urdf::Inertial>* {
                return &link_node->link.inertial;
            };
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
                    resolver, old_inertial, std::nullopt));
        }
    } else {
        if (ImGui::Button("Create inertial component")) {
            auto resolver = [link_node]() -> std::optional<urdf::Inertial>* {
                return &link_node->link.inertial;
            };
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
                    resolver, std::nullopt, urdf::Inertial()));
        }
    }
}

void App::menuPropertiesCollisions(urdf::LinkNodePtr link_node, int i) {
    urdf::Collision& col = link_node->link.collision[i];
    const size_t idx = static_cast<size_t>(i);
    selected_origin_ref_ = {urdf::OriginRef::Kind::kCollision, idx};

    auto name_resolver = [link_node, idx]() -> std::optional<std::string>* {
        return idx < link_node->link.collision.size() ? &link_node->link.collision[idx].name
                                                      : nullptr;
    };
    auto origin_resolver = [link_node, idx]() -> std::optional<urdf::Origin>* {
        return idx < link_node->link.collision.size() ? &link_node->link.collision[idx].origin
                                                      : nullptr;
    };

    menuName(col.name, name_resolver);
    menuOrigin(col.origin, origin_resolver);
    menuGeometry(ModelTarget{link_node, false, idx});
}

void App::drawNodeProperties() {
    if (!selected_node_ || !robot_) return;

    if (auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        // Link name (with rename command that cascades to joints)
        static char link_name_buf[256];
        strncpy(link_name_buf, link_node->link.name.c_str(), sizeof(link_name_buf) - 1);
        link_name_buf[sizeof(link_name_buf) - 1] = '\0';
        if (ImGui::InputText("Name##link", link_name_buf, sizeof(link_name_buf),
                             ImGuiInputTextFlags_EnterReturnsTrue)) {
            std::string new_name(link_name_buf);
            if (new_name.empty()) {
                rename_error_ = "Link name cannot be empty.";
            } else if (new_name != link_node->link.name) {
                bool duplicate = false;
                robot_->forEveryLink([&](const urdf::LinkNodePtr& l) {
                    if (l != link_node && l->link.name == new_name) duplicate = true;
                });
                if (duplicate) {
                    rename_error_ = fmt::format("Link '{}' already exists.", new_name);
                } else {
                    rename_error_.clear();
                    command_buffer_.add(std::make_shared<RenameLinkCommand>(
                        robot_, link_node, link_node->link.name, new_name));
                }
            } else {
                rename_error_.clear();
            }
        }
        if (!rename_error_.empty()) {
            ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "%s", rename_error_.c_str());
        }

        if (ImGui::BeginTabBar("PropertiesBar",
                               ImGuiTabBarFlags_FittingPolicyScroll |
                                   ImGuiTabBarFlags_NoCloseWithMiddleMouseButton)) {
            if (ImGui::BeginTabItem("Inertial##PropMenuInertial")) {
                menuPropertiesInertial(link_node);
                ImGui::EndTabItem();
            }

            // "+" button for adding visuals and collisions
            if (ImGui::TabItemButton("+##AddVisCol", ImGuiTabItemFlags_Trailing)) {
                ImGui::OpenPopup("AddVisColPopup");
            }
            if (ImGui::BeginPopup("AddVisColPopup")) {
                if (ImGui::MenuItem("Add Visual")) {
                    command_buffer_.add(std::make_shared<CreateVisualCommand>(
                        link_node, robot_, shader_, selected_origin_ref_));
                }
                if (ImGui::MenuItem("Add Collision")) {
                    command_buffer_.add(
                        std::make_shared<AddCollisionCommand>(link_node, selected_origin_ref_));
                }
                ImGui::EndPopup();
            }

            int num_visuals = static_cast<int>(link_node->link.visual.size());
            for (int i = 0; i < num_visuals; ++i) {
                bool open = true;
                char name_buffer[256];
                snprintf(name_buffer, 256, "Vis %d##VisTabItem%d", i, i);
                ImGuiTabItemFlags vis_flags =
                    (pending_tab_ == i) ? ImGuiTabItemFlags_SetSelected : 0;
                if (ImGui::BeginTabItem(name_buffer, &open, vis_flags)) {
                    urdf::Visual& vis = link_node->link.visual[i];
                    const size_t idx = static_cast<size_t>(i);
                    selected_origin_ref_ = {urdf::OriginRef::Kind::kVisual, idx};
                    auto name_resolver = [link_node, idx]() -> std::optional<std::string>* {
                        return idx < link_node->link.visual.size()
                                   ? &link_node->link.visual[idx].name
                                   : nullptr;
                    };
                    auto origin_resolver = [link_node, idx]() -> std::optional<urdf::Origin>* {
                        return idx < link_node->link.visual.size()
                                   ? &link_node->link.visual[idx].origin
                                   : nullptr;
                    };
                    menuName(vis.name, name_resolver);
                    menuOrigin(vis.origin, origin_resolver);
                    menuGeometry(ModelTarget{link_node, true, idx});
                    menuMaterial(link_node, idx);

                    // Fit or copy this visual into a new collision element.
                    if (vis.geometry.type) {
                        ImGui::Spacing();
                        const Model* vis_mod = idx < link_node->visual_models.size()
                                                   ? &link_node->visual_models[idx]
                                                   : nullptr;
                        auto addFittedCollision = [&](urdf::FitCollisionShape shape) {
                            if (auto fitted = urdf::fitCollisionFromVisual(vis, shape, vis_mod)) {
                                const int new_col_tab =
                                    num_visuals +
                                    static_cast<int>(link_node->link.collision.size());
                                command_buffer_.add(std::make_shared<AddCollisionCommand>(
                                    link_node, selected_origin_ref_, std::move(*fitted)));
                                pending_tab_ = new_col_tab;
                            }
                        };
                        if (ImGui::Button("Copy to Collision")) {
                            addFittedCollision(urdf::FitCollisionShape::kCopyVisual);
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("Fit Collision...")) {
                            ImGui::OpenPopup("FitCollisionPopup");
                        }
                        if (ImGui::BeginPopup("FitCollisionPopup")) {
                            if (ImGui::MenuItem("Bounding Box")) {
                                addFittedCollision(urdf::FitCollisionShape::kBoundingBox);
                            }
                            if (ImGui::MenuItem("Bounding Cylinder")) {
                                addFittedCollision(urdf::FitCollisionShape::kBoundingCylinder);
                            }
                            if (ImGui::MenuItem("Bounding Sphere")) {
                                addFittedCollision(urdf::FitCollisionShape::kBoundingSphere);
                            }
                            ImGui::EndPopup();
                        }
                    }
                    ImGui::EndTabItem();
                }

                if (!open) {
                    command_buffer_.add(std::make_shared<DeleteVisualCommand>(
                        link_node, i, robot_, selected_origin_ref_));
                }
            }

            int num_collisions = static_cast<int>(link_node->link.collision.size());
            for (int i = 0; i < num_collisions; ++i) {
                bool open = true;
                char name_buffer[256];
                snprintf(name_buffer, 256, "Col %d##ColTabItem%d", i, i);
                ImGuiTabItemFlags col_flags =
                    (pending_tab_ == num_visuals + i) ? ImGuiTabItemFlags_SetSelected : 0;
                if (ImGui::BeginTabItem(name_buffer, &open, col_flags)) {
                    menuPropertiesCollisions(link_node, i);
                    ImGui::EndTabItem();
                }

                if (!open) {
                    command_buffer_.add(std::make_shared<DeleteCollisionCommand>(
                        link_node, i, selected_origin_ref_));
                }
            }

            ImGui::EndTabBar();
            // Keep pending_tab_ alive when it targets a deferred command's not-yet-created tab.
            if (pending_tab_ >= 0 && pending_tab_ < num_visuals + num_collisions) {
                pending_tab_ = -1;
            }
        }

        // Non-root links can be deleted or duplicated
        if (!link_node->parent.expired()) {
            ImGui::Separator();
            if (ImGui::Button("Delete link")) {
                deleteSelectedJoint();
            }
            ImGui::SameLine();
            if (ImGui::Button("Duplicate link")) {
                duplicateSubtree(link_node);
            }
        }
    } else if (auto joint_node = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        static char joint_name_buf[256];
        strncpy(joint_name_buf, joint_node->joint.name.c_str(), sizeof(joint_name_buf) - 1);
        joint_name_buf[sizeof(joint_name_buf) - 1] = '\0';
        if (ImGui::InputText("Name##joint", joint_name_buf, sizeof(joint_name_buf),
                             ImGuiInputTextFlags_EnterReturnsTrue)) {
            std::string new_name(joint_name_buf);
            if (new_name.empty()) {
                rename_error_ = "Joint name cannot be empty.";
            } else if (new_name != joint_node->joint.name) {
                bool duplicate = false;
                robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                    if (j != joint_node && j->joint.name == new_name) duplicate = true;
                });
                if (duplicate) {
                    rename_error_ = fmt::format("Joint '{}' already exists.", new_name);
                } else {
                    rename_error_.clear();
                    command_buffer_.add(std::make_shared<RenameJointCommand>(
                        robot_, joint_node, joint_node->joint.name, new_name));
                }
            } else {
                rename_error_.clear();
            }
        }
        if (!rename_error_.empty()) {
            ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "%s", rename_error_.c_str());
        }

        static const char* joint_types[] = {"revolute", "continuous", "prismatic",
                                            "fixed",    "floating",   "planar"};
        int choice = joint_node->joint.type;
        urdf::Joint::Type old_type = joint_node->joint.type;
        if (ImGui::Combo("Type", &choice, joint_types, IM_ARRAYSIZE(joint_types),
                         urdf::Joint::kNumJointTypes)) {
            joint_node->joint.type = static_cast<urdf::Joint::Type>(choice);
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Joint::Type>>(
                joint_node->joint.type, old_type, joint_node->joint.type));
        }

        if (joint_node->joint.isArticulated()) {
            drawJointPoseSlider(joint_node, robot_, "Position##joint_q", kPrismaticDefaultRange,
                                bDisplayDegrees_);
            if (joint_node->joint.isMimic()) {
                ImGui::TextDisabled("(driven by mimic '%s')",
                                    joint_node->joint.mimic->joint.c_str());
            }
        }

        auto parent_link = joint_node->parent.lock();
        ImGui::Text("Parent link: %s", parent_link ? parent_link->link.name.c_str() : "(none)");
        ImGui::Text("Child link: %s", joint_node->child->link.name.c_str());

        menuOrigin(joint_node->joint.origin, [joint_node]() -> std::optional<urdf::Origin>* {
            return &joint_node->joint.origin;
        });
        if (choice != urdf::Joint::kFixed) {
            const bool is_angular = (joint_node->joint.type == urdf::Joint::kRevolute ||
                                     joint_node->joint.type == urdf::Joint::kContinuous);
            drawOptionalSection(command_buffer_, "Axis", "Create axis", "Delete axis",
                                joint_node->joint.axis, urdf::Axis(),
                                [this](urdf::Axis& a) { inputFloat3Undoable("xyz", a.xyz); });
            drawOptionalSection(command_buffer_, "Dynamics", "Create dynamics", "Delete dynamics",
                                joint_node->joint.dynamics, urdf::Dynamics(),
                                [this](urdf::Dynamics& d) {
                                    inputFloatUndoable("Damping", d.damping);
                                    inputFloatUndoable("Friction", d.friction);
                                });
            drawOptionalSection(
                command_buffer_, "Limit", "Create limit", "Delete limit", joint_node->joint.limit,
                urdf::Limit(0.0F, 1.0F, 1.0F, 1.0F), [this, is_angular](urdf::Limit& l) {
                    inputAngleUndoable("Lower", "limit_lo", l.lower, is_angular);
                    inputAngleUndoable("Upper", "limit_hi", l.upper, is_angular);
                    inputFloatUndoable("Effort", l.effort);
                    inputAngleUndoable("Velocity", "limit_vel", l.velocity, is_angular, "deg/s");
                });
            drawOptionalSection(command_buffer_, "Mimic", "Create mimic", "Delete mimic",
                                joint_node->joint.mimic, urdf::Mimic(),
                                [this, is_angular](urdf::Mimic& m) {
                                    inputTextUndoable("Joint##mimic", m.joint);
                                    inputFloatUndoable("Multiplier", m.multiplier);
                                    inputAngleUndoable("Offset", "mimic_off", m.offset, is_angular);
                                });
            drawOptionalSection(command_buffer_, "Calibration", "Create calibration",
                                "Delete calibration", joint_node->joint.calibration,
                                urdf::Calibration(), [this, is_angular](urdf::Calibration& c) {
                                    inputAngleUndoable("Rising", "cal_r", c.rising, is_angular);
                                    inputAngleUndoable("Falling", "cal_f", c.falling, is_angular);
                                });
            drawOptionalSection(command_buffer_, "Safety Controller", "Create safety controller",
                                "Delete safety controller", joint_node->joint.safety_controller,
                                urdf::SafetyController(),
                                [this, is_angular](urdf::SafetyController& sc) {
                                    inputFloatUndoable("k_velocity", sc.k_velocity);
                                    inputFloatUndoable("k_position", sc.k_position);
                                    inputAngleUndoable("soft_lower_limit", "sc_lo",
                                                       sc.soft_lower_limit, is_angular);
                                    inputAngleUndoable("soft_upper_limit", "sc_hi",
                                                       sc.soft_upper_limit, is_angular);
                                });
        }

        ImGui::Separator();
        if (ImGui::Button("Delete joint")) {
            deleteSelectedJoint();
        }
    }
}

void App::originGui(urdf::Origin& origin, std::function<urdf::Origin*()> resolver) {
    if (ImGui::TreeNode("Origin")) {
        auto fk = [this]() {
            if (robot_) robot_->forwardKinematics();
        };

        auto editOriginField = [&](auto&& draw_fn) {
            const urdf::Origin pre = origin;
            if (draw_fn()) robot_->forwardKinematics();
            if (ImGui::IsItemActivated()) widget_snapshot_ = pre;
            if (ImGui::IsItemDeactivatedAfterEdit()) {
                if (auto* snap = std::get_if<urdf::Origin>(&widget_snapshot_)) {
                    command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Origin>>(
                        resolver, *snap, origin, fk));
                    widget_snapshot_ = std::monostate{};
                }
            }
        };

        editOriginField([&]() { return ImGui::InputFloat3("Position", &origin.xyz.x); });
        editOriginField([&]() {
            Vector3 disp_rpy = editor::radiansToDisplayAngles(origin.rpy, bDisplayDegrees_);
            const char* label =
                bDisplayDegrees_ ? "Orientation (deg)###ori_rpy" : "Orientation (rad)###ori_rpy";
            const char* fmt = bDisplayDegrees_ ? "%.2f" : "%.3f";
            if (ImGui::InputFloat3(label, &disp_rpy.x, fmt)) {
                origin.rpy = editor::displayAnglesToRadians(disp_rpy, bDisplayDegrees_);
                return true;
            }
            return false;
        });

        ImGui::TreePop();
    }
}

void App::menuName(std::optional<std::string>& name,
                   std::function<std::optional<std::string>*()> resolver) {
    if (name) {
        auto str_resolver = [resolver]() -> std::string* {
            auto* opt = resolver ? resolver() : nullptr;
            return (opt && opt->has_value()) ? &(**opt) : nullptr;
        };
        inputTextUndoableWithResolver("Name", *name, str_resolver);
        if (ImGui::Button("Delete name")) {
            auto old_name = name;
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                resolver, old_name, std::nullopt));
        }
    } else {
        if (ImGui::Button("Create name")) {
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                resolver, std::nullopt, std::string()));
        }
    }
}

void App::menuOrigin(std::optional<urdf::Origin>& origin,
                     std::function<std::optional<urdf::Origin>*()> resolver) {
    auto origin_post = [this]() {
        if (robot_) robot_->forwardKinematics();
    };
    if (origin) {
        auto origin_resolver = [resolver]() -> urdf::Origin* {
            auto* opt = resolver ? resolver() : nullptr;
            return (opt && opt->has_value()) ? &(**opt) : nullptr;
        };
        originGui(*origin, origin_resolver);
        if (ImGui::Button("Delete origin")) {
            auto old_origin = origin;
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                    resolver, old_origin, std::nullopt, origin_post));
        }
    } else {
        if (ImGui::Button("Create origin")) {
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                    resolver, std::nullopt, urdf::Origin(), origin_post));
        }
    }
}

void App::menuMaterial(const urdf::LinkNodePtr& link, size_t visual_index) {
    if (!robot_ || !link || visual_index >= link->link.visual.size()) return;

    std::optional<std::string>& material_name = link->link.visual[visual_index].material_name;
    const auto& materials = robot_->getMaterials();

    // Build list: index 0 = "(None)", then one entry per material
    std::vector<std::string> names;
    names.reserve(materials.size() + 1);
    names.emplace_back("(None)");
    for (const auto& [k, _] : materials) names.push_back(k);

    int current = 0;
    if (material_name) {
        for (int i = 1; i < static_cast<int>(names.size()); ++i) {
            if (names[i] == *material_name) {
                current = i;
                break;
            }
        }
    }

    auto post = [this, link]() {
        if (robot_) robot_->updateMaterial(link);
    };
    auto resolver = [link, visual_index]() -> std::optional<std::string>* {
        return visual_index < link->link.visual.size()
                   ? &link->link.visual[visual_index].material_name
                   : nullptr;
    };

    if (ImGui::Combo(
            "Material", &current,
            [](void* data, int idx) -> const char* {
                return (*static_cast<std::vector<std::string>*>(data))[idx].c_str();
            },
            &names, static_cast<int>(names.size()))) {
        auto old_val = material_name;
        if (current == 0) {
            material_name = std::nullopt;
        } else {
            material_name = names[current];
        }
        robot_->updateMaterial(link);
        command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
            resolver, old_val, material_name, post));
    }
}

void App::menuGeometry(const ModelTarget& target) {
    urdf::Geometry* geom_ptr = target.geometry();
    Model* model_ptr = target.model();
    if (!geom_ptr || !model_ptr) return;

    urdf::Geometry& geometry = *geom_ptr;

    if (ImGui::TreeNode("Geometry")) {
        if (urdf::GeometryTypePtr& type = geometry.type) {
            static const char* geom_types[] = {"Box", "Cylinder", "Sphere", "Mesh"};

            int choice = 0;
            if (std::dynamic_pointer_cast<urdf::Box>(type)) {
                choice = 0;
            } else if (std::dynamic_pointer_cast<urdf::Cylinder>(type)) {
                choice = 1;
            } else if (std::dynamic_pointer_cast<urdf::Sphere>(type)) {
                choice = 2;
            } else if (std::dynamic_pointer_cast<urdf::Mesh>(type)) {
                choice = 3;
            }

            if (ImGui::Combo("Shape", &choice, geom_types, IM_ARRAYSIZE(geom_types), 4)) {
                switch (choice) {
                    case 0:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Box>(), target, robot_, shader_));
                        break;
                    case 1:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Cylinder>(), target, robot_, shader_));
                        break;
                    case 2:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Sphere>(), target, robot_, shader_));
                        break;
                    case 3:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Mesh>(""), target, robot_, shader_));
                        break;
                    default:
                        LOG_F(ERROR, "Invalid geometry type");
                }
            }

            auto rebuild = [type, target, shader = shader_]() {
                rebuildPrimitiveModel(target, shader, type);
            };
            auto clamp_dim = [](float& v) { v = std::max(v, kMinGeometryDim); };
            switch (choice) {
                case 0:
                    if (auto box = std::dynamic_pointer_cast<urdf::Box>(type)) {
                        editUndoable<Vector3>(
                            command_buffer_, widget_snapshot_, box->size,
                            [box]() { return &box->size; },
                            [&]() { ImGui::InputFloat3("Size", &box->size.x, "%.3f"); }, rebuild,
                            [](Vector3& s) {
                                s.x = std::max(s.x, kMinGeometryDim);
                                s.y = std::max(s.y, kMinGeometryDim);
                                s.z = std::max(s.z, kMinGeometryDim);
                            });
                    }
                    break;
                case 1:
                    if (auto cylinder = std::dynamic_pointer_cast<urdf::Cylinder>(type)) {
                        editUndoable<float>(
                            command_buffer_, widget_snapshot_, cylinder->radius,
                            [cylinder]() { return &cylinder->radius; },
                            [&]() {
                                ImGui::InputFloat("Radius", &cylinder->radius, 0.01F, 0.1F, "%.3f");
                            },
                            rebuild, clamp_dim);
                        editUndoable<float>(
                            command_buffer_, widget_snapshot_, cylinder->length,
                            [cylinder]() { return &cylinder->length; },
                            [&]() {
                                ImGui::InputFloat("Length", &cylinder->length, 0.01F, 0.1F, "%.3f");
                            },
                            rebuild, clamp_dim);
                    }
                    break;
                case 2:
                    if (auto sphere = std::dynamic_pointer_cast<urdf::Sphere>(type)) {
                        editUndoable<float>(
                            command_buffer_, widget_snapshot_, sphere->radius,
                            [sphere]() { return &sphere->radius; },
                            [&]() {
                                ImGui::InputFloat("Radius", &sphere->radius, 0.01F, 0.1F, "%.3f");
                            },
                            rebuild, clamp_dim);
                    }
                    break;
                case 3:
                    if (auto gmesh = std::dynamic_pointer_cast<urdf::Mesh>(type)) {
                        ImGui::Text("Filename: %s", gmesh->filename.c_str());
                        ImGui::SameLine();
                        if (ImGui::Button("...")) {
                            NFD::UniquePath out_path;

                            // prepare filters for the dialog
                            nfdfilteritem_t filter_item[1] = {{"Mesh filename", "dae,stl,obj"}};

                            // show the dialog
                            nfdresult_t result = NFD::OpenDialog(out_path, filter_item, 1);
                            if (result == NFD_OKAY) {
                                command_buffer_.add(std::make_shared<UpdateGeometryMeshCommand>(
                                    gmesh, out_path.get(), target, robot_, shader_));
                            } else if (result == NFD_CANCEL) {
                                LOG_F(INFO, "User pressed cancel.");
                            } else {
                                LOG_F(WARNING, "Warn: %s", NFD::GetError());
                            }
                        }
                        {
                            std::string pre = gmesh->filename;
                            ImGui::InputText("Filename", &gmesh->filename,
                                             ImGuiInputTextFlags_EnterReturnsTrue);
                            if (ImGui::IsItemActivated()) widget_snapshot_ = pre;
                            if (ImGui::IsItemDeactivatedAfterEdit()) {
                                if (auto* snap = std::get_if<std::string>(&widget_snapshot_)) {
                                    std::string new_name = gmesh->filename;
                                    gmesh->filename = *snap;
                                    command_buffer_.add(std::make_shared<UpdateGeometryMeshCommand>(
                                        gmesh, new_name, target, robot_, shader_));
                                    widget_snapshot_ = std::monostate{};
                                }
                            }
                        }
                        auto regen = [gmesh, target, this]() {
                            rebuildPrimitiveModel(target, shader_, gmesh);
                            if (target.is_visual && robot_) {
                                robot_->updateMaterial(target.link);
                            }
                            if (robot_) {
                                robot_->forwardKinematics();
                            }
                        };
                        inputFloat3UndoableWithResolver(
                            "Scale", gmesh->scale, [gmesh]() { return &gmesh->scale; }, "%.3f",
                            regen);
                    }
                    break;
                default:
                    LOG_F(ERROR, "Invalid geometry type");
            }
        } else {
            if (ImGui::Button("Create geometry")) {
                command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                    nullptr, std::make_shared<urdf::Box>(), target, robot_, shader_));
            }
        }
        ImGui::TreePop();
    }
}

void App::inputFloatUndoable(const char* label, float& value, float step, float step_fast,
                             const char* fmt, std::function<void()> post_action) {
    editUndoable<float>(
        command_buffer_, widget_snapshot_, value, [&value]() { return &value; },
        [&]() { ImGui::InputFloat(label, &value, step, step_fast, fmt); }, std::move(post_action));
}

void App::inputAngleUndoable(const char* base_label, const char* id, float& rad_value,
                             bool is_angular, const char* deg_suffix, float step, float step_fast,
                             std::function<void()> post_action) {
    const bool use_deg = is_angular && bDisplayDegrees_;
    const std::string label = use_deg ? fmt::format("{} ({})###{}", base_label, deg_suffix, id)
                                      : fmt::format("{}###{}", base_label, id);
    editUndoable<float>(
        command_buffer_, widget_snapshot_, rad_value, [&rad_value]() { return &rad_value; },
        [&]() {
            float display = editor::radiansToDisplayAngle(rad_value, use_deg);
            if (ImGui::InputFloat(label.c_str(), &display, step, step_fast,
                                  use_deg ? "%.2f" : "%.3f")) {
                rad_value = editor::displayAngleToRadians(display, use_deg);
            }
        },
        std::move(post_action));
}

void App::inputFloat3Undoable(const char* label, Vector3& vec, const char* fmt,
                              std::function<void()> post_action) {
    inputFloat3UndoableWithResolver(
        label, vec, [&vec]() { return &vec; }, fmt, std::move(post_action));
}

void App::inputFloat3UndoableWithResolver(const char* label, Vector3& vec,
                                          std::function<Vector3*()> resolver, const char* fmt,
                                          std::function<void()> post_action) {
    editUndoable<Vector3>(
        command_buffer_, widget_snapshot_, vec, std::move(resolver),
        [&]() { ImGui::InputFloat3(label, &vec.x, fmt); }, std::move(post_action));
}

void App::inputTextUndoable(const char* label, std::string& str,
                            std::function<void()> post_action) {
    inputTextUndoableWithResolver(label, str, [&str]() { return &str; }, std::move(post_action));
}

void App::inputTextUndoableWithResolver(const char* label, std::string& str,
                                        std::function<std::string*()> resolver,
                                        std::function<void()> post_action, const char* hint) {
    editUndoable<std::string>(
        command_buffer_, widget_snapshot_, str, std::move(resolver),
        [&]() {
            if (hint) {
                ImGui::InputTextWithHint(label, hint, &str);
            } else {
                ImGui::InputText(label, &str);
            }
        },
        std::move(post_action));
}

void App::inputColorEdit4UndoableWithResolver(const char* label, Vector4& color,
                                              std::function<Vector4*()> resolver,
                                              std::function<void()> post_action) {
    editUndoable<Vector4>(
        command_buffer_, widget_snapshot_, color, std::move(resolver),
        [&]() {
            float c[4] = {color.x, color.y, color.z, color.w};
            if (ImGui::ColorEdit4(label, c, ImGuiColorEditFlags_Float)) {
                color = Vector4{c[0], c[1], c[2], c[3]};
                if (post_action) post_action();
            }
        },
        post_action);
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
                    const auto [min_val, max_val] =
                        jointSliderRange(j->joint, kPrismaticDefaultRange);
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

                    if (j->joint.isMimic()) {
                        ImGui::TextDisabled("  mimic: %s", j->joint.mimic->joint.c_str());
                    }

                    drawJointPoseSlider(j, robot_, "##q", kPrismaticDefaultRange, bDisplayDegrees_,
                                        true);
                    ImGui::Spacing();
                    ImGui::PopID();
                }
            }
            ImGui::EndChild();
        }
    }
    ImGui::End();
}
