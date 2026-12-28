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
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <nfd.hpp>
#include <random>
#include <set>
#include <type_traits>
#include <utility>
#include <variant>

namespace {

// Sidebar layout metrics (logical pixels) and minimum primitive geometry dimension (meters).
constexpr float kSplitterWidth = 5.0F;
constexpr float kRobotTableHeight = 300.0F;
constexpr float kMaterialEditorReserveHeight = 200.0F;
constexpr float kMinPropertiesHeight = 80.0F;
constexpr float kMinGeometryDim = 0.001F;

// RAII guard for ImGui ID stack scoping across nodes and tabs.
struct ScopedImGuiId {
    explicit ScopedImGuiId(const void* ptr) { ImGui::PushID(ptr); }
    explicit ScopedImGuiId(const char* str) { ImGui::PushID(str); }
    explicit ScopedImGuiId(int id) { ImGui::PushID(id); }
    ~ScopedImGuiId() { ImGui::PopID(); }
    ScopedImGuiId(const ScopedImGuiId&) = delete;
    ScopedImGuiId& operator=(const ScopedImGuiId&) = delete;
};

// Computes a non-zero per-property coalescing key scoped by the current ImGui ID stack.
uint64_t widgetMergeId(const char* label) {
    const auto id = static_cast<uint64_t>(ImGui::GetID(label));
    return id != 0 ? id : 1;
}

// Converts an optional post-action callable (or nullptr) into std::function only on commit.
template <typename PostActionFn>
std::function<void()> toPostAction(PostActionFn&& post_action) {
    if constexpr (std::is_same_v<std::decay_t<PostActionFn>, std::nullptr_t>) {
        return nullptr;
    } else {
        return std::forward<PostActionFn>(post_action);
    }
}

// Wraps an ImGui widget so every edit emits a coalesced UpdatePropertyCommand immediately.
// ResolverFn and PostActionFn stay un-erased on idle frames so std::function is only allocated
// when the widget actually reports a change.
template <typename T, typename ResolverFn, typename DrawFn, typename PostActionFn = std::nullptr_t>
void editUndoable(CommandBuffer& cmd_buf, uint64_t merge_id, T& value, ResolverFn&& resolver,
                  DrawFn&& draw, PostActionFn&& post_action = nullptr,
                  void (*clamp)(T&) = nullptr) {
    T pre = value;
    if (draw()) {
        if (clamp) clamp(value);
        if (!propertyValuesEqual(value, pre)) {
            T next = value;
            value = pre;
            cmd_buf.add(std::make_shared<UpdatePropertyCommand<T>>(
                std::function<T*()>(std::forward<ResolverFn>(resolver)), std::move(pre),
                std::move(next), toPostAction(std::forward<PostActionFn>(post_action)), merge_id));
        }
    }
}

// Lightweight bundle of editor state for inspector-only undoable widget templates.
struct InspectorContext {
    CommandBuffer& cmd_buf;       // Command buffer receiving coalesced property edits.
    const urdf::RobotPtr& robot;  // Active robot captured by FK post-actions.
    bool display_degrees;         // Displays/accepts angular fields in degrees (stored as radians).

    // Draws an undoable float input widget coalesced by label ID.
    template <typename ResolverFn, typename PostActionFn = std::nullptr_t>
    void inputFloat(const char* label, float& value, ResolverFn&& resolver, float step = 0,
                    float step_fast = 0, const char* fmt = "%.3f",
                    PostActionFn&& post_action = nullptr) const {
        editUndoable<float>(
            cmd_buf, widgetMergeId(label), value, std::forward<ResolverFn>(resolver),
            [&]() { return ImGui::InputFloat(label, &value, step, step_fast, fmt); },
            std::forward<PostActionFn>(post_action));
    }

    // Draws an undoable scalar input that converts between radians and degrees when is_angular
    // and display_degrees are both enabled.
    template <typename ResolverFn, typename PostActionFn = std::nullptr_t>
    void inputAngle(const char* base_label, const char* id, float& rad_value, ResolverFn&& resolver,
                    bool is_angular, const char* deg_suffix = "deg", float step = 0,
                    float step_fast = 0, PostActionFn&& post_action = nullptr) const {
        const bool use_deg = is_angular && display_degrees;
        const std::string label = use_deg ? fmt::format("{} ({})###{}", base_label, deg_suffix, id)
                                          : fmt::format("{}###{}", base_label, id);
        editUndoable<float>(
            cmd_buf, widgetMergeId(label.c_str()), rad_value, std::forward<ResolverFn>(resolver),
            [&]() {
                float display = editor::radiansToDisplayAngle(rad_value, use_deg);
                if (ImGui::InputFloat(label.c_str(), &display, step, step_fast,
                                      use_deg ? "%.2f" : "%.3f")) {
                    rad_value = editor::displayAngleToRadians(display, use_deg);
                    return true;
                }
                return false;
            },
            std::forward<PostActionFn>(post_action));
    }

    // Draws an undoable 3-component vector input widget coalesced by label ID.
    template <typename ResolverFn, typename PostActionFn = std::nullptr_t>
    void inputFloat3(const char* label, Vector3& vec, ResolverFn&& resolver,
                     const char* fmt = "%.3f", PostActionFn&& post_action = nullptr) const {
        editUndoable<Vector3>(
            cmd_buf, widgetMergeId(label), vec, std::forward<ResolverFn>(resolver),
            [&]() { return ImGui::InputFloat3(label, &vec.x, fmt); },
            std::forward<PostActionFn>(post_action));
    }

    // Draws an undoable text input (with optional placeholder hint) coalesced by label ID.
    template <typename ResolverFn, typename PostActionFn = std::nullptr_t>
    void inputText(const char* label, std::string& str, ResolverFn&& resolver,
                   PostActionFn&& post_action = nullptr, const char* hint = nullptr) const {
        editUndoable<std::string>(
            cmd_buf, widgetMergeId(label), str, std::forward<ResolverFn>(resolver),
            [&]() {
                if (hint) {
                    return ImGui::InputTextWithHint(label, hint, &str);
                }
                return ImGui::InputText(label, &str);
            },
            std::forward<PostActionFn>(post_action));
    }

    // Draws collapsible position (xyz) and orientation (rpy) editors for origin, updating FK.
    template <typename ResolverFn>
    void originGui(urdf::Origin& origin, const ResolverFn& resolver) const {
        if (ImGui::TreeNode("Origin")) {
            auto fk = [robot = robot]() {
                if (robot) robot->forwardKinematics();
            };

            editUndoable<urdf::Origin>(
                cmd_buf, widgetMergeId("Position"), origin, resolver,
                [&]() { return ImGui::InputFloat3("Position", &origin.xyz.x); }, fk);
            editUndoable<urdf::Origin>(
                cmd_buf, widgetMergeId("###ori_rpy"), origin, resolver,
                [&]() {
                    Vector3 disp_rpy = editor::radiansToDisplayAngles(origin.rpy, display_degrees);
                    const char* label = display_degrees ? "Orientation (deg)###ori_rpy"
                                                        : "Orientation (rad)###ori_rpy";
                    const char* fmt = display_degrees ? "%.2f" : "%.3f";
                    if (ImGui::InputFloat3(label, &disp_rpy.x, fmt)) {
                        origin.rpy = editor::displayAnglesToRadians(disp_rpy, display_degrees);
                        return true;
                    }
                    return false;
                },
                fk);

            ImGui::TreePop();
        }
    }

    // Draws an optional element name editor with undoable Create/Delete buttons.
    template <typename ResolverFn>
    void optionalName(std::optional<std::string>& name, const ResolverFn& resolver) const {
        if (name) {
            auto str_resolver = [resolver]() -> std::string* {
                auto* opt = resolver();
                return (opt && opt->has_value()) ? &(**opt) : nullptr;
            };
            inputText("Name", *name, str_resolver);
            if (ImGui::Button("Delete name")) {
                auto old_name = name;
                cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                    std::function<std::optional<std::string>*()>(resolver), old_name,
                    std::nullopt));
            }
        } else {
            if (ImGui::Button("Create name")) {
                cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                    std::function<std::optional<std::string>*()>(resolver), std::nullopt,
                    std::string()));
            }
        }
    }

    // Draws an optional Origin section with undoable Create/Delete buttons and FK updates.
    template <typename ResolverFn>
    void optionalOrigin(std::optional<urdf::Origin>& origin, const ResolverFn& resolver) const {
        auto origin_post = [robot = robot]() {
            if (robot) robot->forwardKinematics();
        };
        if (origin) {
            auto origin_resolver = [resolver]() -> urdf::Origin* {
                auto* opt = resolver();
                return (opt && opt->has_value()) ? &(**opt) : nullptr;
            };
            originGui(*origin, origin_resolver);
            if (ImGui::Button("Delete origin")) {
                auto old_origin = origin;
                cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                    std::function<std::optional<urdf::Origin>*()>(resolver), old_origin,
                    std::nullopt, origin_post));
            }
        } else {
            if (ImGui::Button("Create origin")) {
                cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                    std::function<std::optional<urdf::Origin>*()>(resolver), std::nullopt,
                    urdf::Origin(), origin_post));
            }
        }
    }

    // Draws a collapsible editor for an optional joint sub-element, or a Create button when unset.
    template <typename T, typename ResolverFn, typename DrawFieldsFn,
              typename PostActionFn = std::nullptr_t>
    void optionalSection(const char* section_label, const char* create_label,
                         const char* delete_label, std::optional<T>& opt, ResolverFn&& resolver,
                         T default_value, DrawFieldsFn&& draw_fields,
                         PostActionFn&& post_action = nullptr) const {
        if (opt) {
            if (ImGui::TreeNode(section_label)) {
                draw_fields(*opt);
                if (ImGui::Button(delete_label)) {
                    auto old_val = *opt;
                    cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<T>>>(
                        std::function<std::optional<T>*()>(std::forward<ResolverFn>(resolver)),
                        old_val, std::nullopt,
                        toPostAction(std::forward<PostActionFn>(post_action))));
                }
                ImGui::TreePop();
            }
        } else {
            if (ImGui::Button(create_label)) {
                cmd_buf.add(std::make_shared<UpdatePropertyCommand<std::optional<T>>>(
                    std::function<std::optional<T>*()>(std::forward<ResolverFn>(resolver)),
                    std::nullopt, std::move(default_value),
                    toPostAction(std::forward<PostActionFn>(post_action))));
            }
        }
    }
};

}  // namespace

void App::drawRobotTree() {
    if (robot_) {
        InspectorContext ctx{command_buffer_, robot_, bDisplayDegrees_};
        auto robot = robot_;
        ctx.inputText(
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

            std::function<void(const urdf::LinkNodePtr&)> recursion = [&](const urdf::LinkNodePtr&
                                                                              link) {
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
                if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) &&
                    !ImGui::IsItemToggledOpen()) {
                    selectNode(link);
                    focusNode(link);
                }

                if (ImGui::BeginPopupContextItem()) {
                    if (selected_node_ != link) {
                        selectNode(link);
                    }
                    if (ImGui::MenuItem("Create Joint")) {
                        createJoint(link);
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
                        if (payload->DataSize == sizeof(std::uintptr_t)) {
                            std::uintptr_t joint_addr = 0;
                            std::memcpy(&joint_addr, payload->Data, sizeof(joint_addr));
                            urdf::JointNodePtr dropped_joint_node;
                            robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                                if (reinterpret_cast<std::uintptr_t>(j.get()) == joint_addr) {
                                    dropped_joint_node = j;
                                }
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
                        if (ImGui::IsItemHovered() &&
                            ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) &&
                            !ImGui::IsItemToggledOpen()) {
                            selectNode(joint);
                            focusNode(joint);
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
                            const auto joint_addr = reinterpret_cast<std::uintptr_t>(joint.get());
                            ImGui::SetDragDropPayload("JOINT_NODE", &joint_addr,
                                                      sizeof(joint_addr));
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

void App::menuPropertiesInertial(const urdf::LinkNodePtr& link_node) {
    InspectorContext ctx{command_buffer_, robot_, bDisplayDegrees_};
    if (auto& inertial = link_node->link.inertial) {
        selected_origin_ref_ = {urdf::OriginRef::Kind::kInertial, 0};
        ctx.inputFloat("Mass", inertial->mass, [link_node]() -> float* {
            return link_node->link.inertial ? &link_node->link.inertial->mass : nullptr;
        });

        const bool has_collision = !link_node->link.collision.empty();
        const bool has_visual = !link_node->link.visual.empty();
        const bool mass_ok = std::isfinite(inertial->mass) && inertial->mass > 0.0F;

        auto applyComputedInertial = [&](const urdf::Inertial& cur_inertial, bool from_visual,
                                         const char* source_label) {
            std::vector<urdf::InertiaPartSpec> parts;
            if (from_visual) {
                parts.reserve(link_node->link.visual.size());
                for (size_t i = 0; i < link_node->link.visual.size(); ++i) {
                    parts.push_back({&link_node->link.visual[i].geometry,
                                     link_node->link.visual[i].origin, link_node->visualModel(i),
                                     std::nullopt});
                }
            } else {
                parts.reserve(link_node->link.collision.size());
                for (size_t i = 0; i < link_node->link.collision.size(); ++i) {
                    parts.push_back({&link_node->link.collision[i].geometry,
                                     link_node->link.collision[i].origin,
                                     link_node->collisionModel(i), std::nullopt});
                }
            }
            const urdf::ComputedInertial computed =
                urdf::computeCombinedInertial(cur_inertial.mass, parts);
            if (!computed.valid) {
                inertial_error_ = fmt::format(
                    "Could not compute inertia from {} (open/empty mesh, invalid geometry, or "
                    "ill-conditioned tensor).",
                    source_label);
                inertial_warning_.clear();
                return;
            }
            inertial_error_.clear();
            inertial_warning_ =
                computed.has_overlap
                    ? "Combined geometries may overlap (cylinders/meshes use OBB bounds); additive "
                      "inertia double-counts overlapping volume. Use a closed mesh, "
                      "non-overlapping "
                      "parts, or analytical values for exact inertia."
                    : "";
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
            applyComputedInertial(*inertial, /*from_visual=*/false, "collision");
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip(
                "Combines all collision shapes via parallel-axis theorem (assumes "
                "non-overlapping solids).");
        }
        if (!has_collision || !mass_ok) ImGui::EndDisabled();

        ImGui::SameLine();
        if (!has_visual || !mass_ok) ImGui::BeginDisabled();
        if (ImGui::Button("Compute from visual")) {
            applyComputedInertial(*inertial, /*from_visual=*/true, "visual");
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip(
                "Combines all visual shapes via parallel-axis theorem (assumes "
                "non-overlapping solids).");
        }
        if (!has_visual || !mass_ok) ImGui::EndDisabled();

        if (!inertial_error_.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.3F, 0.3F, 1.0F));
            ImGui::TextWrapped("%s", inertial_error_.c_str());
            ImGui::PopStyleColor();
        }
        if (!inertial_warning_.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0F, 0.78F, 0.25F, 1.0F));
            ImGui::TextWrapped("%s", inertial_warning_.c_str());
            ImGui::PopStyleColor();
        }

        ctx.originGui(inertial->origin, [link_node]() -> urdf::Origin* {
            return link_node->link.inertial ? &link_node->link.inertial->origin : nullptr;
        });

        if (ImGui::TreeNode("Inertia")) {
            auto inertiaField = [&](const char* lbl, float& field, auto member) {
                ctx.inputFloat(lbl, field, [link_node, member]() -> float* {
                    return link_node->link.inertial ? &(link_node->link.inertial->inertia.*member)
                                                    : nullptr;
                });
            };
            inertiaField("ixx", inertial->inertia.ixx, &urdf::Inertia::ixx);
            inertiaField("iyy", inertial->inertia.iyy, &urdf::Inertia::iyy);
            inertiaField("izz", inertial->inertia.izz, &urdf::Inertia::izz);
            inertiaField("ixy", inertial->inertia.ixy, &urdf::Inertia::ixy);
            inertiaField("ixz", inertial->inertia.ixz, &urdf::Inertia::ixz);
            inertiaField("iyz", inertial->inertia.iyz, &urdf::Inertia::iyz);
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
        selected_origin_ref_.clear();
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

void App::menuPropertiesCollisions(const urdf::LinkNodePtr& link_node, int i) {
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

    InspectorContext ctx{command_buffer_, robot_, bDisplayDegrees_};
    ctx.optionalName(col.name, name_resolver);
    ctx.optionalOrigin(col.origin, origin_resolver);
    menuGeometry(ModelTarget{link_node, false, idx});
}

void App::applyRename(const RenameTarget& target, const std::string& candidate) {
    if (!robot_) return;
    std::visit(
        [&]([[maybe_unused]] const auto& item) {
            using T = std::decay_t<decltype(item)>;
            if constexpr (std::is_same_v<T, urdf::LinkNodePtr>) {
                if (!item || !editor::robotContainsNode(*robot_, item)) return;
                if (candidate == item->link.name) {
                    rename_error_.clear();
                    return;
                }
                if (candidate.empty()) {
                    rename_error_ = "Link name cannot be empty.";
                    return;
                }
                bool duplicate = false;
                robot_->forEveryLink([&](const urdf::LinkNodePtr& l) {
                    if (l != item && l->link.name == candidate) duplicate = true;
                });
                if (duplicate) {
                    rename_error_ = fmt::format("Link '{}' already exists.", candidate);
                    return;
                }
                rename_error_.clear();
                command_buffer_.add(
                    std::make_shared<RenameLinkCommand>(robot_, item, item->link.name, candidate));
            } else if constexpr (std::is_same_v<T, urdf::JointNodePtr>) {
                if (!item || !editor::robotContainsNode(*robot_, item)) return;
                if (candidate == item->joint.name) {
                    rename_error_.clear();
                    return;
                }
                if (candidate.empty()) {
                    rename_error_ = "Joint name cannot be empty.";
                    return;
                }
                bool duplicate = false;
                robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                    if (j != item && j->joint.name == candidate) duplicate = true;
                });
                if (duplicate) {
                    rename_error_ = fmt::format("Joint '{}' already exists.", candidate);
                    return;
                }
                rename_error_.clear();
                command_buffer_.add(std::make_shared<RenameJointCommand>(
                    robot_, item, item->joint.name, candidate));
            } else if constexpr (std::is_same_v<T, std::string>) {
                if (robot_->getMaterials().count(item) == 0) return;
                if (candidate == item) {
                    material_rename_error_.clear();
                    return;
                }
                if (candidate.empty()) {
                    material_rename_error_ = "Material name cannot be empty.";
                    return;
                }
                if (robot_->getMaterials().count(candidate) > 0) {
                    material_rename_error_ =
                        fmt::format("Material '{}' already exists.", candidate);
                    return;
                }
                material_rename_error_.clear();
                command_buffer_.add(
                    std::make_shared<RenameMaterialCommand>(robot_, item, candidate));
            }
        },
        target);
}

void App::drawValidatedRenameInput(const char* label, RenameTarget target, bool show_inline_error) {
    const bool is_material = std::holds_alternative<std::string>(target);
    const std::string current_name = std::visit(
        []([[maybe_unused]] const auto& item) -> std::string {
            using T = std::decay_t<decltype(item)>;
            if constexpr (std::is_same_v<T, urdf::LinkNodePtr>) {
                return item ? item->link.name : std::string{};
            } else if constexpr (std::is_same_v<T, urdf::JointNodePtr>) {
                return item ? item->joint.name : std::string{};
            } else if constexpr (std::is_same_v<T, std::string>) {
                return item;
            } else {
                return {};
            }
        },
        target);

    std::string draft = current_name;
    const bool enter_pressed =
        ImGui::InputText(label, &draft, ImGuiInputTextFlags_EnterReturnsTrue);
    const uint32_t id = static_cast<uint32_t>(ImGui::GetItemID());
    const bool is_active = ImGui::IsItemActive();
    const bool deactivated = ImGui::IsItemDeactivated();
    const bool deactivated_after_edit = ImGui::IsItemDeactivatedAfterEdit();

    if (enter_pressed || deactivated_after_edit) {
        if (pending_rename_.widget_id == id) {
            pending_rename_.clear();
        }
        applyRename(target, draft);
    } else if (deactivated) {
        // Cancelled (e.g. Escape) or blurred without edits: drop any tracked draft cleanly.
        if (pending_rename_.widget_id == id) {
            pending_rename_.clear();
        }
    } else if (is_active) {
        if (draft != current_name) {
            pending_rename_.widget_id = id;
            pending_rename_.target = std::move(target);
            pending_rename_.draft = draft;
            pending_rename_.seen_this_frame = true;
        } else if (pending_rename_.widget_id == id) {
            pending_rename_.clear();
        }
    }

    if (show_inline_error) {
        const std::string& error = is_material ? material_rename_error_ : rename_error_;
        if (!error.empty()) {
            ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "%s", error.c_str());
        }
    }
}

void App::drawNodeProperties() {
    if (!selected_node_ || !robot_) return;
    // Scope all property widget IDs to the selected node so ImGui never carries active input
    // state across node switches.
    ScopedImGuiId node_scope(selected_node_.get());

    if (auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        // Link name (with rename command that cascades to joints)
        drawValidatedRenameInput("Name##link", link_node);

        if (ImGui::BeginTabBar("PropertiesBar",
                               ImGuiTabBarFlags_FittingPolicyScroll |
                                   ImGuiTabBarFlags_NoCloseWithMiddleMouseButton)) {
            if (ImGui::BeginTabItem("Inertial##PropMenuInertial")) {
                ScopedImGuiId tab_scope("inertial");
                menuPropertiesInertial(link_node);
                ImGui::EndTabItem();
            }

            // "+" button for adding visuals and collisions
            if (ImGui::TabItemButton("+##AddVisCol", ImGuiTabItemFlags_Trailing)) {
                ImGui::OpenPopup("AddVisColPopup");
            }
            if (ImGui::BeginPopup("AddVisColPopup")) {
                if (ImGui::MenuItem("Add Visual")) {
                    command_buffer_.add(
                        std::make_shared<CreateVisualCommand>(link_node, robot_, shader_));
                }
                if (ImGui::MenuItem("Add Collision")) {
                    command_buffer_.add(std::make_shared<AddCollisionCommand>(link_node, robot_));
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
                    ScopedImGuiId vis_scope("vis");
                    ScopedImGuiId idx_scope(i);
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
                    InspectorContext ctx{command_buffer_, robot_, bDisplayDegrees_};
                    ctx.optionalName(vis.name, name_resolver);
                    ctx.optionalOrigin(vis.origin, origin_resolver);
                    menuGeometry(ModelTarget{link_node, true, idx});
                    menuMaterial(link_node, idx);

                    // Fit or copy this visual into a new collision element.
                    if (vis.geometry.hasShape()) {
                        ImGui::Spacing();
                        const Model* vis_mod = link_node->visualModel(idx);
                        auto addFittedCollision = [&](urdf::FitCollisionShape shape) {
                            if (auto fitted = urdf::fitCollisionFromVisual(vis, shape, vis_mod)) {
                                const int new_col_tab =
                                    num_visuals +
                                    static_cast<int>(link_node->link.collision.size());
                                command_buffer_.add(std::make_shared<AddCollisionCommand>(
                                    link_node, robot_, std::move(*fitted)));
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
                    command_buffer_.add(
                        std::make_shared<DeleteVisualCommand>(link_node, i, robot_, shader_));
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
                    ScopedImGuiId col_scope("col");
                    ScopedImGuiId idx_scope(i);
                    menuPropertiesCollisions(link_node, i);
                    ImGui::EndTabItem();
                }

                if (!open) {
                    command_buffer_.add(
                        std::make_shared<DeleteCollisionCommand>(link_node, i, robot_));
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
        drawValidatedRenameInput("Name##joint", joint_node);

        auto fk_action = [robot = robot_]() {
            if (robot) robot->forwardKinematics();
        };

        static const char* joint_types[] = {"revolute", "continuous", "prismatic",
                                            "fixed",    "floating",   "planar"};
        int choice = joint_node->joint.type;
        urdf::Joint::Type old_type = joint_node->joint.type;
        if (ImGui::Combo("Type", &choice, joint_types, IM_ARRAYSIZE(joint_types),
                         urdf::Joint::kNumJointTypes)) {
            const auto new_type = static_cast<urdf::Joint::Type>(choice);
            if (new_type != old_type) {
                command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Joint::Type>>(
                    [joint_node]() -> urdf::Joint::Type* { return &joint_node->joint.type; },
                    old_type, new_type, fk_action));
            }
        }

        if (joint_node->joint.isArticulated()) {
            drawJointPoseSlider(joint_node, "Position##joint_q");
            if (const auto& mimic = joint_node->joint.mimic; mimic && !mimic->joint.empty()) {
                ImGui::TextDisabled("(driven by mimic '%s')", mimic->joint.c_str());
            }
        }

        auto parent_link = joint_node->parent.lock();
        ImGui::Text("Parent link: %s", parent_link ? parent_link->link.name.c_str() : "(none)");
        ImGui::Text("Child link: %s", joint_node->child->link.name.c_str());

        InspectorContext ctx{command_buffer_, robot_, bDisplayDegrees_};
        ctx.optionalOrigin(
            joint_node->joint.origin,
            [joint_node]() -> std::optional<urdf::Origin>* { return &joint_node->joint.origin; });
        if (joint_node->joint.type != urdf::Joint::kFixed) {
            const bool is_angular = (joint_node->joint.type == urdf::Joint::kRevolute ||
                                     joint_node->joint.type == urdf::Joint::kContinuous);
            ctx.optionalSection(
                "Axis", "Create axis", "Delete axis", joint_node->joint.axis,
                [joint_node]() -> std::optional<urdf::Axis>* { return &joint_node->joint.axis; },
                urdf::Axis(),
                [&ctx, joint_node, fk_action](urdf::Axis& a) {
                    ctx.inputFloat3(
                        "xyz", a.xyz,
                        [joint_node]() -> Vector3* {
                            return joint_node->joint.axis ? &joint_node->joint.axis->xyz : nullptr;
                        },
                        "%.3f", fk_action);
                },
                fk_action);
            ctx.optionalSection(
                "Dynamics", "Create dynamics", "Delete dynamics", joint_node->joint.dynamics,
                [joint_node]() -> std::optional<urdf::Dynamics>* {
                    return &joint_node->joint.dynamics;
                },
                urdf::Dynamics(),
                [&ctx, joint_node](urdf::Dynamics& d) {
                    ctx.inputFloat("Damping", d.damping, [joint_node]() -> float* {
                        return joint_node->joint.dynamics ? &joint_node->joint.dynamics->damping
                                                          : nullptr;
                    });
                    ctx.inputFloat("Friction", d.friction, [joint_node]() -> float* {
                        return joint_node->joint.dynamics ? &joint_node->joint.dynamics->friction
                                                          : nullptr;
                    });
                });
            ctx.optionalSection(
                "Limit", "Create limit", "Delete limit", joint_node->joint.limit,
                [joint_node]() -> std::optional<urdf::Limit>* { return &joint_node->joint.limit; },
                urdf::Limit(0.0F, 1.0F, 1.0F, 1.0F),
                [&ctx, joint_node, is_angular](urdf::Limit& l) {
                    ctx.inputAngle(
                        "Lower", "limit_lo", l.lower,
                        [joint_node]() -> float* {
                            return joint_node->joint.limit ? &joint_node->joint.limit->lower
                                                           : nullptr;
                        },
                        is_angular);
                    ctx.inputAngle(
                        "Upper", "limit_hi", l.upper,
                        [joint_node]() -> float* {
                            return joint_node->joint.limit ? &joint_node->joint.limit->upper
                                                           : nullptr;
                        },
                        is_angular);
                    ctx.inputFloat("Effort", l.effort, [joint_node]() -> float* {
                        return joint_node->joint.limit ? &joint_node->joint.limit->effort : nullptr;
                    });
                    ctx.inputAngle(
                        "Velocity", "limit_vel", l.velocity,
                        [joint_node]() -> float* {
                            return joint_node->joint.limit ? &joint_node->joint.limit->velocity
                                                           : nullptr;
                        },
                        is_angular, "deg/s");
                });
            ctx.optionalSection(
                "Mimic", "Create mimic", "Delete mimic", joint_node->joint.mimic,
                [joint_node]() -> std::optional<urdf::Mimic>* { return &joint_node->joint.mimic; },
                urdf::Mimic(),
                [&ctx, joint_node, is_angular, fk_action](urdf::Mimic& m) {
                    ctx.inputText(
                        "Joint##mimic", m.joint,
                        [joint_node]() -> std::string* {
                            return joint_node->joint.mimic ? &joint_node->joint.mimic->joint
                                                           : nullptr;
                        },
                        fk_action);
                    ctx.inputFloat(
                        "Multiplier", m.multiplier,
                        [joint_node]() -> float* {
                            return joint_node->joint.mimic ? &joint_node->joint.mimic->multiplier
                                                           : nullptr;
                        },
                        0.0F, 0.0F, "%.3f", fk_action);
                    ctx.inputAngle(
                        "Offset", "mimic_off", m.offset,
                        [joint_node]() -> float* {
                            return joint_node->joint.mimic ? &joint_node->joint.mimic->offset
                                                           : nullptr;
                        },
                        is_angular, "deg", 0.0F, 0.0F, fk_action);
                },
                fk_action);
            ctx.optionalSection(
                "Calibration", "Create calibration", "Delete calibration",
                joint_node->joint.calibration,
                [joint_node]() -> std::optional<urdf::Calibration>* {
                    return &joint_node->joint.calibration;
                },
                urdf::Calibration(),
                [&ctx, joint_node, is_angular](urdf::Calibration& c) {
                    ctx.inputAngle(
                        "Rising", "cal_r", c.rising,
                        [joint_node]() -> float* {
                            return joint_node->joint.calibration
                                       ? &joint_node->joint.calibration->rising
                                       : nullptr;
                        },
                        is_angular);
                    ctx.inputAngle(
                        "Falling", "cal_f", c.falling,
                        [joint_node]() -> float* {
                            return joint_node->joint.calibration
                                       ? &joint_node->joint.calibration->falling
                                       : nullptr;
                        },
                        is_angular);
                });
            ctx.optionalSection(
                "Safety Controller", "Create safety controller", "Delete safety controller",
                joint_node->joint.safety_controller,
                [joint_node]() -> std::optional<urdf::SafetyController>* {
                    return &joint_node->joint.safety_controller;
                },
                urdf::SafetyController(),
                [&ctx, joint_node, is_angular](urdf::SafetyController& sc) {
                    ctx.inputFloat("k_velocity", sc.k_velocity, [joint_node]() -> float* {
                        return joint_node->joint.safety_controller
                                   ? &joint_node->joint.safety_controller->k_velocity
                                   : nullptr;
                    });
                    ctx.inputFloat("k_position", sc.k_position, [joint_node]() -> float* {
                        return joint_node->joint.safety_controller
                                   ? &joint_node->joint.safety_controller->k_position
                                   : nullptr;
                    });
                    ctx.inputAngle(
                        "soft_lower_limit", "sc_lo", sc.soft_lower_limit,
                        [joint_node]() -> float* {
                            return joint_node->joint.safety_controller
                                       ? &joint_node->joint.safety_controller->soft_lower_limit
                                       : nullptr;
                        },
                        is_angular);
                    ctx.inputAngle(
                        "soft_upper_limit", "sc_hi", sc.soft_upper_limit,
                        [joint_node]() -> float* {
                            return joint_node->joint.safety_controller
                                       ? &joint_node->joint.safety_controller->soft_upper_limit
                                       : nullptr;
                        },
                        is_angular);
                });
        }

        ImGui::Separator();
        if (ImGui::Button("Delete joint")) {
            deleteSelectedJoint();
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
        const std::optional<std::string> old_val = material_name;
        const std::optional<std::string> new_val =
            (current == 0) ? std::nullopt : std::optional<std::string>(names[current]);
        if (new_val != old_val) {
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                resolver, old_val, new_val, post));
        }
    }
}

void App::menuGeometry(const ModelTarget& target) {
    urdf::Geometry* geom_ptr = target.geometry();
    OwnedModel* model_ptr = target.model();
    if (!geom_ptr || !model_ptr) return;

    urdf::Geometry& geometry = *geom_ptr;

    if (ImGui::TreeNode("Geometry")) {
        if (geometry.hasShape()) {
            static const char* geom_types[] = {"Box", "Cylinder", "Sphere", "Mesh"};

            int current_choice = 0;
            if (geometry.is<urdf::Box>()) {
                current_choice = 0;
            } else if (geometry.is<urdf::Cylinder>()) {
                current_choice = 1;
            } else if (geometry.is<urdf::Sphere>()) {
                current_choice = 2;
            } else if (geometry.is<urdf::Mesh>()) {
                current_choice = 3;
            }
            int choice = current_choice;

            if (ImGui::Combo("Shape", &choice, geom_types, IM_ARRAYSIZE(geom_types), 4) &&
                choice != current_choice) {
                switch (choice) {
                    case 0:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            geometry, urdf::Geometry{urdf::Box{}}, target, robot_, shader_));
                        break;
                    case 1:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            geometry, urdf::Geometry{urdf::Cylinder{}}, target, robot_, shader_));
                        break;
                    case 2:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            geometry, urdf::Geometry{urdf::Sphere{}}, target, robot_, shader_));
                        break;
                    case 3:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            geometry, urdf::Geometry{urdf::Mesh{""}}, target, robot_, shader_));
                        break;
                    default:
                        LOG_F(ERROR, "Invalid geometry type");
                }
            }

            auto rebuild = [target, shader = shader_, robot = robot_]() {
                rebuildPrimitiveModel(target, shader, robot.get());
            };
            auto clamp_dim = [](float& v) { v = std::max(v, kMinGeometryDim); };

            if (auto* box = geometry.as<urdf::Box>()) {
                editUndoable<Vector3>(
                    command_buffer_, widgetMergeId("Size"), box->size,
                    [target]() -> Vector3* {
                        auto* g = target.geometry();
                        auto* b = g ? g->as<urdf::Box>() : nullptr;
                        return b ? &b->size : nullptr;
                    },
                    [&]() { return ImGui::InputFloat3("Size", &box->size.x, "%.3f"); }, rebuild,
                    [](Vector3& s) {
                        s.x = std::max(s.x, kMinGeometryDim);
                        s.y = std::max(s.y, kMinGeometryDim);
                        s.z = std::max(s.z, kMinGeometryDim);
                    });
            } else if (auto* cylinder = geometry.as<urdf::Cylinder>()) {
                editUndoable<float>(
                    command_buffer_, widgetMergeId("Radius"), cylinder->radius,
                    [target]() -> float* {
                        auto* g = target.geometry();
                        auto* c = g ? g->as<urdf::Cylinder>() : nullptr;
                        return c ? &c->radius : nullptr;
                    },
                    [&]() {
                        return ImGui::InputFloat("Radius", &cylinder->radius, 0.01F, 0.1F, "%.3f");
                    },
                    rebuild, clamp_dim);
                editUndoable<float>(
                    command_buffer_, widgetMergeId("Length"), cylinder->length,
                    [target]() -> float* {
                        auto* g = target.geometry();
                        auto* c = g ? g->as<urdf::Cylinder>() : nullptr;
                        return c ? &c->length : nullptr;
                    },
                    [&]() {
                        return ImGui::InputFloat("Length", &cylinder->length, 0.01F, 0.1F, "%.3f");
                    },
                    rebuild, clamp_dim);
            } else if (auto* sphere = geometry.as<urdf::Sphere>()) {
                editUndoable<float>(
                    command_buffer_, widgetMergeId("Radius"), sphere->radius,
                    [target]() -> float* {
                        auto* g = target.geometry();
                        auto* s = g ? g->as<urdf::Sphere>() : nullptr;
                        return s ? &s->radius : nullptr;
                    },
                    [&]() {
                        return ImGui::InputFloat("Radius", &sphere->radius, 0.01F, 0.1F, "%.3f");
                    },
                    rebuild, clamp_dim);
            } else if (auto* gmesh = geometry.as<urdf::Mesh>()) {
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
                            out_path.get(), target, robot_, shader_));
                    } else if (result == NFD_CANCEL) {
                        LOG_F(INFO, "User pressed cancel.");
                    } else {
                        LOG_F(WARNING, "Warn: %s", NFD::GetError());
                    }
                }
                {
                    // Edit into a local draft so disk loading runs only on Enter or blur
                    // without mutating gmesh->filename out-of-band.
                    std::string filename_buf = gmesh->filename;
                    if (ImGui::InputText("Filename", &filename_buf,
                                         ImGuiInputTextFlags_EnterReturnsTrue) ||
                        ImGui::IsItemDeactivatedAfterEdit()) {
                        if (filename_buf != gmesh->filename) {
                            command_buffer_.add(std::make_shared<UpdateGeometryMeshCommand>(
                                filename_buf, target, robot_, shader_));
                        }
                    }
                }
                auto update_scale = [robot = robot_]() {
                    if (robot) {
                        robot->forwardKinematics();
                    }
                };
                InspectorContext ctx{command_buffer_, robot_, bDisplayDegrees_};
                ctx.inputFloat3(
                    "Scale", gmesh->scale,
                    [target]() -> Vector3* {
                        auto* g = target.geometry();
                        auto* m = g ? g->as<urdf::Mesh>() : nullptr;
                        return m ? &m->scale : nullptr;
                    },
                    "%.3f", update_scale);
            }
        } else {
            if (ImGui::Button("Create geometry")) {
                command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                    urdf::Geometry{}, urdf::Geometry{urdf::Box{}}, target, robot_, shader_));
            }
        }
        ImGui::TreePop();
    }
}

void App::inputColorEdit4Undoable(const char* label, Vector4& color,
                                  std::function<Vector4*()> resolver,
                                  std::function<void()> post_action) {
    editUndoable<Vector4>(
        command_buffer_, widgetMergeId(label), color, std::move(resolver),
        [&]() {
            float c[4] = {color.x, color.y, color.z, color.w};
            if (ImGui::ColorEdit4(label, c, ImGuiColorEditFlags_Float)) {
                color = Vector4{c[0], c[1], c[2], c[3]};
                return true;
            }
            return false;
        },
        std::move(post_action));
}
