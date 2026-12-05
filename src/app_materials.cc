#include <app.h>
#include <fmt/format.h>
#include <imgui.h>
#include <robot.h>

#include <cstring>
#include <filesystem>
#include <loguru.hpp>
#include <nfd.hpp>
#include <string>
#include <vector>

void App::updateLinksUsingMaterial(const std::string& material_name) {
    robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
        for (const auto& vis : link->link.visual) {
            if (vis.material_name && *vis.material_name == material_name) {
                robot_->updateMaterial(link);
                break;
            }
        }
    });
}

std::function<void()> App::materialUpdateAction(const std::string& material_name) {
    return [this, material_name]() { updateLinksUsingMaterial(material_name); };
}

void App::drawMaterialEditor() {
    if (!robot_) return;

    if (!ImGui::CollapsingHeader("Materials", ImGuiTreeNodeFlags_DefaultOpen)) return;

    auto& materials = robot_->getMutableMaterials();

    if (ImGui::Button("+ New Material")) {
        int idx = 0;
        std::string name;
        do {
            name = fmt::format("Material_{}", idx++);
        } while (materials.count(name) > 0);
        urdf::Material mat;
        mat.name = name;
        mat.rgba = Vector4{0.5f, 0.5f, 0.5f, 1.0f};
        command_buffer_.add(std::make_shared<AddMaterialCommand>(robot_, mat));
    }
    if (!material_rename_error_.empty()) {
        ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "%s", material_rename_error_.c_str());
    }

    ImGui::Separator();

    if (!ImGui::BeginChild("MaterialsList", ImVec2(0, 0), false)) {
        ImGui::EndChild();
        return;
    }

    // Snapshot keys to iterate safely (commands may modify the map)
    std::vector<std::string> keys;
    keys.reserve(materials.size());
    for (const auto& [k, _] : materials) keys.push_back(k);

    for (const auto& key : keys) {
        auto it = materials.find(key);
        if (it == materials.end()) continue;
        urdf::Material& mat = it->second;

        ImGui::PushID(key.c_str());

        bool want_delete = false;
        bool header_open = ImGui::CollapsingHeader("##mat", ImGuiTreeNodeFlags_AllowOverlap);

        ImGui::SameLine();
        ImGui::Text("%s", key.c_str());

        const float del_w =
            ImGui::CalcTextSize("Delete").x + ImGui::GetStyle().FramePadding.x * 2.0F;
        const float target_x =
            std::max(ImGui::GetCursorPosX(), ImGui::GetWindowContentRegionMax().x - del_w);
        ImGui::SameLine(target_x);
        if (ImGui::SmallButton("Delete")) {
            want_delete = true;
        }

        if (header_open) {
            // --- Name (rename)
            static char name_buf[256];
            strncpy(name_buf, mat.name.c_str(), sizeof(name_buf) - 1);
            name_buf[sizeof(name_buf) - 1] = '\0';
            if (ImGui::InputText("Name", name_buf, sizeof(name_buf),
                                 ImGuiInputTextFlags_EnterReturnsTrue)) {
                std::string new_name(name_buf);
                if (new_name.empty()) {
                    material_rename_error_ = "Material name cannot be empty.";
                } else if (new_name != mat.name) {
                    if (materials.count(new_name) > 0) {
                        material_rename_error_ =
                            fmt::format("Material '{}' already exists.", new_name);
                    } else {
                        material_rename_error_.clear();
                        command_buffer_.add(
                            std::make_shared<RenameMaterialCommand>(robot_, mat.name, new_name));
                    }
                } else {
                    material_rename_error_.clear();
                }
            }

            // --- Color
            auto update_action = materialUpdateAction(key);
            auto rgba_val_resolver = [robot = robot_, key]() -> Vector4* {
                if (!robot) return nullptr;
                auto& mats = robot->getMutableMaterials();
                auto mat_it = mats.find(key);
                if (mat_it == mats.end() || !mat_it->second.rgba) return nullptr;
                return &*mat_it->second.rgba;
            };
            auto rgba_opt_resolver = [robot = robot_, key]() -> std::optional<Vector4>* {
                if (!robot) return nullptr;
                auto& mats = robot->getMutableMaterials();
                auto mat_it = mats.find(key);
                return mat_it != mats.end() ? &mat_it->second.rgba : nullptr;
            };
            if (mat.rgba) {
                inputColorEdit4UndoableWithResolver("Color", *mat.rgba, rgba_val_resolver,
                                                    update_action);

                if (ImGui::Button("Remove Color")) {
                    auto old_rgba = mat.rgba;
                    mat.rgba = std::nullopt;
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<Vector4>>>(
                            rgba_opt_resolver, old_rgba, std::nullopt, update_action));
                }
            } else {
                if (ImGui::Button("Add Color")) {
                    mat.rgba = Vector4{0.5f, 0.5f, 0.5f, 1.0f};
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<Vector4>>>(
                            rgba_opt_resolver, std::nullopt, mat.rgba, update_action));
                }
            }

            // --- Texture
            auto openTextureDialog = [&]() -> std::optional<std::string> {
                NFD::UniquePath out_path;
                nfdfilteritem_t filter_item[1] = {{"Image", "png,jpg,jpeg,bmp,tga"}};
                nfdresult_t result = NFD::OpenDialog(out_path, filter_item, 1);
                if (result == NFD_OKAY) return std::string(out_path.get());
                return std::nullopt;
            };

            auto tex_action = [this, key]() {
                if (!robot_) return;
                robot_->reloadTexture(key);
                updateLinksUsingMaterial(key);
            };
            auto tex_opt_resolver = [robot = robot_, key]() -> std::optional<std::string>* {
                if (!robot) return nullptr;
                auto& mats = robot->getMutableMaterials();
                auto mat_it = mats.find(key);
                return mat_it != mats.end() ? &mat_it->second.texture_file : nullptr;
            };

            if (mat.texture_file) {
                ImGui::Text("Texture: %s", mat.texture_file->c_str());
                ImGui::SameLine();
                if (ImGui::SmallButton("...##tex")) {
                    if (auto path = openTextureDialog()) {
                        auto old_tex = mat.texture_file;
                        mat.texture_file = *path;
                        tex_action();
                        command_buffer_.add(
                            std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                                tex_opt_resolver, old_tex, mat.texture_file, tex_action));
                    }
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("x##tex")) {
                    auto old_tex = mat.texture_file;
                    mat.texture_file = std::nullopt;
                    tex_action();
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                            tex_opt_resolver, old_tex, std::nullopt, tex_action));
                }
            } else {
                if (ImGui::Button("Add Texture")) {
                    if (auto path = openTextureDialog()) {
                        mat.texture_file = *path;
                        tex_action();
                        command_buffer_.add(
                            std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                                tex_opt_resolver, std::nullopt, mat.texture_file, tex_action));
                    }
                }
            }

            // --- Used by
            std::vector<std::string> used_by;
            robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
                for (const auto& vis : link->link.visual) {
                    if (vis.material_name && *vis.material_name == key) {
                        used_by.push_back(link->link.name);
                        break;
                    }
                }
            });
            if (!used_by.empty()) {
                std::string usage = "Used by: ";
                for (size_t i = 0; i < used_by.size(); ++i) {
                    if (i > 0) usage += ", ";
                    usage += used_by[i];
                }
                ImGui::TextWrapped("%s", usage.c_str());
            }
        }

        if (want_delete) {
            command_buffer_.add(std::make_shared<DeleteMaterialCommand>(robot_, key));
        }

        ImGui::PopID();
    }
    ImGui::EndChild();
}
