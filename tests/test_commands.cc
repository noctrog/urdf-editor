#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <tuple>

namespace {

OwnedModel makeCpuOnlyModel() {
    Model model{};
    model.transform = MatrixIdentity();
    model.meshCount = 1;
    model.materialCount = 1;
    model.meshes = static_cast<::Mesh*>(RL_CALLOC(1, sizeof(::Mesh)));
    model.meshes[0].vertexCount = 3;
    model.meshes[0].triangleCount = 1;
    model.meshes[0].vertices = static_cast<float*>(RL_CALLOC(9, sizeof(float)));
    model.materials = static_cast<::Material*>(RL_CALLOC(1, sizeof(::Material)));
    model.materials[0] = LoadMaterialDefault();
    model.meshMaterial = static_cast<int*>(RL_CALLOC(1, sizeof(int)));
    model.meshMaterial[0] = 0;
    return OwnedModel(model);
}

urdf::ScopedGeometryModelFactory installCpuModelFactory() {
    return urdf::ScopedGeometryModelFactory(
        [](const urdf::Geometry&, bool) { return makeCpuOnlyModel(); });
}

auto makeTreeRobot() {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);

    auto link_a = std::make_shared<urdf::LinkNode>(urdf::Link("link_a"), nullptr);
    auto joint_a = std::make_shared<urdf::JointNode>(
        urdf::Joint("joint_a", "root", "link_a", "fixed"), root, link_a);
    link_a->parent = joint_a;
    root->children.push_back(joint_a);

    auto link_b = std::make_shared<urdf::LinkNode>(urdf::Link("link_b"), nullptr);
    auto joint_b = std::make_shared<urdf::JointNode>(
        urdf::Joint("joint_b", "root", "link_b", "fixed"), root, link_b);
    link_b->parent = joint_b;
    root->children.push_back(joint_b);

    auto link_c = std::make_shared<urdf::LinkNode>(urdf::Link("link_c"), nullptr);
    auto joint_c = std::make_shared<urdf::JointNode>(
        urdf::Joint("joint_c", "root", "link_c", "fixed"), root, link_c);
    link_c->parent = joint_c;
    root->children.push_back(joint_c);

    auto grandchild = std::make_shared<urdf::LinkNode>(urdf::Link("grandchild"), nullptr);
    auto joint_gc = std::make_shared<urdf::JointNode>(
        urdf::Joint("joint_gc", "link_b", "grandchild", "fixed"), link_b, grandchild);
    grandchild->parent = joint_gc;
    link_b->children.push_back(joint_gc);

    auto robot = std::make_shared<urdf::Robot>(root);
    return std::make_tuple(robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc,
                           grandchild);
}

void attachMockVisual(const urdf::LinkNodePtr& link, const std::string& name = "") {
    urdf::Visual vis;
    if (!name.empty()) vis.name = name;
    vis.origin = urdf::Origin(Vector3{1.0f, 0.0f, 0.0f}, Vector3{0.0f, 0.0f, 0.0f});
    vis.geometry = urdf::Geometry(urdf::Box{});
    link->link.visual.push_back(vis);
    link->visual_models.push_back(makeCpuOnlyModel());
}

void attachMockCollision(const urdf::LinkNodePtr& link) {
    urdf::Collision col;
    col.origin = urdf::Origin(Vector3{0.0f, 1.0f, 0.0f}, Vector3{0.0f, 0.0f, 0.0f});
    col.geometry = urdf::Geometry(urdf::Box{});
    link->link.collision.push_back(col);
    link->collision_models.push_back(makeCpuOnlyModel());
}

}  // namespace

TEST_CASE("JointChangeParentCommand reparents and restores index after sibling vector changes") {
    auto [robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc, grandchild] =
        makeTreeRobot();

    // joint_b starts at index 1 in root->children ([joint_a, joint_b, joint_c]).
    JointChangeParentCommand cmd(joint_b, link_a, robot);
    cmd.execute();

    CHECK(joint_b->parent.lock() == link_a);
    CHECK(joint_b->joint.parent == "link_a");
    REQUIRE(root->children.size() == 2);
    CHECK(root->children[0] == joint_a);
    CHECK(root->children[1] == joint_c);
    REQUIRE(link_a->children.size() == 1);
    CHECK(link_a->children[0] == joint_b);

    // Grow old_parent->children enough to force vector reallocation (invalidating iterators).
    for (int i = 0; i < 32; ++i) {
        auto extra_link =
            std::make_shared<urdf::LinkNode>(urdf::Link("extra_" + std::to_string(i)), nullptr);
        auto extra_joint = std::make_shared<urdf::JointNode>(
            urdf::Joint(("extra_j_" + std::to_string(i)).c_str(), "root",
                        extra_link->link.name.c_str(), "fixed"),
            root, extra_link);
        extra_link->parent = extra_joint;
        root->children.push_back(extra_joint);
    }

    cmd.undo();

    CHECK(joint_b->parent.lock() == root);
    CHECK(joint_b->joint.parent == "root");
    REQUIRE(root->children.size() > 2);
    CHECK(root->children[0] == joint_a);
    CHECK(root->children[1] == joint_b);
    CHECK(root->children[2] == joint_c);
    CHECK(link_a->children.empty());

    // Redo, then shrink old_parent->children below old_position_ (1) to verify clamped insert.
    cmd.execute();
    root->children.clear();

    cmd.undo();
    REQUIRE(root->children.size() == 1);
    CHECK(root->children[0] == joint_b);
}

TEST_CASE("JointChangeParentCommand rejects cycles onto child and grandchild links") {
    auto [robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc, grandchild] =
        makeTreeRobot();

    SUBCASE("direct child link") {
        JointChangeParentCommand cmd(joint_b, link_b, robot);
        cmd.execute();

        CHECK(joint_b->parent.lock() == root);
        CHECK(joint_b->joint.parent == "root");
        REQUIRE(root->children.size() == 3);
        CHECK(root->children[1] == joint_b);
        CHECK(link_b->children.size() == 1);

        // Undo on a rejected command must be a safe no-op.
        cmd.undo();
        CHECK(joint_b->parent.lock() == root);
        REQUIRE(root->children.size() == 3);
    }

    SUBCASE("grandchild link") {
        JointChangeParentCommand cmd(joint_b, grandchild, robot);
        cmd.execute();

        CHECK(joint_b->parent.lock() == root);
        CHECK(joint_b->joint.parent == "root");
        REQUIRE(root->children.size() == 3);
        CHECK(grandchild->children.empty());

        cmd.undo();
        CHECK(joint_b->parent.lock() == root);
        REQUIRE(root->children.size() == 3);
    }
}

TEST_CASE("UpdateGeometryMeshCommand preserves existing model when replacement fails") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Mesh("original.stl", "/existing/original.stl"));
    root->link.visual.push_back(vis);
    root->visual_models.push_back(makeCpuOnlyModel());
    const ::Material* original_materials = root->visual_models[0]->materials;

    auto robot = std::make_shared<urdf::Robot>(root);
    Shader shader{};
    ModelTarget target{root, true, 0};
    auto mesh = [&]() -> const urdf::Mesh* {
        return root->link.visual[0].geometry.as<urdf::Mesh>();
    };

    SUBCASE("non-existent mesh path leaves existing model and metadata intact") {
        UpdateGeometryMeshCommand cmd("/nonexistent/path/does_not_exist.stl", target, robot,
                                      shader);
        cmd.execute();

        REQUIRE(mesh() != nullptr);
        CHECK(mesh()->filename == "original.stl");
        CHECK(mesh()->resolved_path == "/existing/original.stl");
        CHECK(root->visual_models[0]->meshCount == 1);
        CHECK(root->visual_models[0]->materials == original_materials);

        // Undo on a failed replacement must be a safe no-op.
        cmd.undo();
        CHECK(mesh()->filename == "original.stl");
        CHECK(mesh()->resolved_path == "/existing/original.stl");
        CHECK(root->visual_models[0]->materials == original_materials);
    }

    SUBCASE("directory path and empty string leave existing model intact") {
        const std::string dir_path = std::filesystem::temp_directory_path().string();
        UpdateGeometryMeshCommand dir_cmd(dir_path, target, robot, shader);
        dir_cmd.execute();
        REQUIRE(mesh() != nullptr);
        CHECK(mesh()->filename == "original.stl");
        CHECK(root->visual_models[0]->materials == original_materials);

        UpdateGeometryMeshCommand empty_cmd("", target, robot, shader);
        empty_cmd.execute();
        CHECK(mesh()->filename == "original.stl");
        CHECK(root->visual_models[0]->materials == original_materials);
    }

    SUBCASE("corrupt mesh file leaves existing model intact") {
        const auto bad_path =
            std::filesystem::temp_directory_path() / "urdf_editor_corrupt_mesh_test.stl";
        {
            std::ofstream out(bad_path);
            out << "not a valid mesh file";
        }
        UpdateGeometryMeshCommand bad_cmd(bad_path.string(), target, robot, shader);
        bad_cmd.execute();

        REQUIRE(mesh() != nullptr);
        CHECK(mesh()->filename == "original.stl");
        CHECK(mesh()->resolved_path == "/existing/original.stl");
        CHECK(root->visual_models[0]->meshCount == 1);
        CHECK(root->visual_models[0]->materials == original_materials);

        bad_cmd.undo();
        CHECK(root->visual_models[0]->materials == original_materials);

        std::error_code ec;
        std::filesystem::remove(bad_path, ec);
    }
}

TEST_CASE("UpdateGeometryMeshCommand resolves relative and package:// paths and supports undo") {
    namespace fs = std::filesystem;
    const auto suffix = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const fs::path pkg_root = fs::temp_directory_path() / ("urdf_editor_r4_test_" + suffix);
    const fs::path urdf_dir = pkg_root / "urdf";
    fs::create_directories(urdf_dir / "meshes");
    fs::create_directories(pkg_root / "meshes");
    {
        std::ofstream pkg_xml(pkg_root / "package.xml");
        pkg_xml << "<package><name>test_pkg</name></package>\n";
        std::ofstream(urdf_dir / "meshes/part.stl") << "placeholder";
        std::ofstream(pkg_root / "meshes/arm.dae") << "placeholder";
    }

    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Mesh(""));
    root->link.visual.push_back(vis);
    root->visual_models.emplace_back();

    auto robot = std::make_shared<urdf::Robot>(root);
    robot->setUrdfDir(urdf_dir.string());
    Shader shader{};
    shader.id = 77;
    ModelTarget target{root, true, 0};
    auto mesh = [&]() -> const urdf::Mesh* {
        return root->link.visual[0].geometry.as<urdf::Mesh>();
    };

    auto cpu_loader = [](const std::string&, const Vector3&) { return makeCpuOnlyModel(); };

    UpdateGeometryMeshCommand rel_cmd("meshes/part.stl", target, robot, shader, cpu_loader);
    rel_cmd.execute();
    REQUIRE(mesh() != nullptr);
    CHECK(mesh()->filename == "meshes/part.stl");
    CHECK(fs::path(mesh()->resolved_path).lexically_normal() ==
          (urdf_dir / "meshes" / "part.stl").lexically_normal());
    CHECK(root->visual_models[0]->meshCount == 1);
    CHECK(root->visual_models[0]->materials[0].shader.id == 77);

    UpdateGeometryMeshCommand pkg_cmd("package://test_pkg/meshes/arm.dae", target, robot, shader,
                                      cpu_loader);
    pkg_cmd.execute();
    CHECK(mesh()->filename == "package://test_pkg/meshes/arm.dae");
    CHECK(fs::path(mesh()->resolved_path).lexically_normal() ==
          (pkg_root / "meshes" / "arm.dae").lexically_normal());

    pkg_cmd.undo();
    CHECK(mesh()->filename == "meshes/part.stl");
    CHECK(fs::path(mesh()->resolved_path).lexically_normal() ==
          (urdf_dir / "meshes" / "part.stl").lexically_normal());
    CHECK(root->visual_models[0]->meshCount == 1);

    // Undoing back to an initially empty mesh restores the empty OwnedModel cleanly.
    rel_cmd.undo();
    CHECK(mesh()->filename.empty());
    CHECK(mesh()->resolved_path.empty());
    CHECK(root->visual_models[0]->meshCount == 0);

    std::error_code ec;
    fs::remove_all(pkg_root, ec);
}

TEST_CASE("ChangeGeometryCommand handles missing mesh and vector reallocation safely") {
    auto cpu_models = installCpuModelFactory();
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    attachMockVisual(root, "vis0");
    auto robot = std::make_shared<urdf::Robot>(root);

    ModelTarget target{root, true, 0};
    const urdf::Geometry old_geom = root->link.visual[0].geometry;
    const urdf::Geometry empty_mesh(urdf::Mesh(""));

    ChangeGeometryCommand cmd(old_geom, empty_mesh, target, robot);
    cmd.execute();
    CHECK(root->link.visual[0].geometry.is<urdf::Mesh>());
    CHECK(root->visual_models[0]->meshCount == 0);

    // Force reallocation of link->link.visual and link->visual_models before undo.
    for (int i = 0; i < 32; ++i) {
        attachMockVisual(root, "extra");
    }

    cmd.undo();
    CHECK(root->link.visual[0].geometry.is<urdf::Box>());
    CHECK(root->visual_models[0]->meshCount == 1);
}

TEST_CASE("UpdatePropertyCommand with resolver survives vector reallocation and map erase+undo") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    attachMockVisual(root, "initial_name");
    auto robot = std::make_shared<urdf::Robot>(root);

    SUBCASE("std::vector<Visual> reallocation") {
        auto name_resolver = [root]() -> std::optional<std::string>* {
            return !root->link.visual.empty() ? &root->link.visual[0].name : nullptr;
        };
        auto origin_resolver = [root]() -> std::optional<urdf::Origin>* {
            return !root->link.visual.empty() ? &root->link.visual[0].origin : nullptr;
        };

        auto old_origin = root->link.visual[0].origin;
        auto new_origin =
            std::optional<urdf::Origin>(urdf::Origin(Vector3{4.0f, 5.0f, 6.0f}, Vector3Zero()));

        UpdatePropertyCommand<std::optional<std::string>> rename_cmd(
            name_resolver, std::optional<std::string>("initial_name"),
            std::optional<std::string>("edited_name"));
        UpdatePropertyCommand<std::optional<urdf::Origin>> move_cmd(origin_resolver, old_origin,
                                                                    new_origin);

        rename_cmd.execute();
        move_cmd.execute();

        // Force multiple vector reallocations.
        for (int i = 0; i < 64; ++i) {
            attachMockVisual(root, "pad_" + std::to_string(i));
        }

        REQUIRE(root->link.visual[0].name.has_value());
        CHECK(*root->link.visual[0].name == "edited_name");

        rename_cmd.undo();
        move_cmd.undo();

        REQUIRE(root->link.visual[0].name.has_value());
        CHECK(*root->link.visual[0].name == "initial_name");
        REQUIRE(root->link.visual[0].origin.has_value());
        CHECK(root->link.visual[0].origin->xyz.x == doctest::Approx(1.0f));

        rename_cmd.execute();
        move_cmd.execute();
        CHECK(*root->link.visual[0].name == "edited_name");
        CHECK(root->link.visual[0].origin->xyz.x == doctest::Approx(4.0f));
    }

    SUBCASE("std::map<std::string, Material> erase and undo") {
        urdf::Material mat;
        mat.name = "mat_red";
        mat.rgba = Vector4{1.0f, 0.0f, 0.0f, 1.0f};
        mat.texture_file = "tex_a.png";
        robot->getMutableMaterials()[mat.name] = mat;

        auto rgba_resolver = [robot]() -> Vector4* {
            auto& mats = robot->getMutableMaterials();
            auto it = mats.find("mat_red");
            return (it != mats.end() && it->second.rgba) ? &*it->second.rgba : nullptr;
        };
        auto tex_resolver = [robot]() -> std::optional<std::string>* {
            auto& mats = robot->getMutableMaterials();
            auto it = mats.find("mat_red");
            return it != mats.end() ? &it->second.texture_file : nullptr;
        };

        UpdatePropertyCommand<Vector4> color_cmd(rgba_resolver, Vector4{1.0f, 0.0f, 0.0f, 1.0f},
                                                 Vector4{0.0f, 1.0f, 0.0f, 1.0f});
        UpdatePropertyCommand<std::optional<std::string>> tex_cmd(
            tex_resolver, std::optional<std::string>("tex_a.png"),
            std::optional<std::string>("tex_b.png"));

        color_cmd.execute();
        tex_cmd.execute();

        DeleteMaterialCommand del_cmd(robot, "mat_red");
        del_cmd.execute();
        CHECK(robot->getMaterials().count("mat_red") == 0);

        // Undo while erased must safely no-op instead of writing freed map node memory.
        color_cmd.undo();
        CHECK(robot->getMaterials().count("mat_red") == 0);

        // Undo deletion (re-inserts at a brand new std::map node address).
        del_cmd.undo();
        REQUIRE(robot->getMaterials().count("mat_red") == 1);

        // Now undoing color & texture edits updates the re-inserted map entry cleanly.
        color_cmd.undo();
        tex_cmd.undo();
        const auto& restored = robot->getMaterials().at("mat_red");
        REQUIRE(restored.rgba.has_value());
        CHECK(restored.rgba->x == doctest::Approx(1.0f));
        CHECK(restored.rgba->y == doctest::Approx(0.0f));
        REQUIRE(restored.texture_file.has_value());
        CHECK(*restored.texture_file == "tex_a.png");
    }
}

TEST_CASE("DeleteVisualCommand and DeleteCollisionCommand remove and restore elements") {
    auto cpu_models = installCpuModelFactory();
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    attachMockVisual(root, "v0");
    attachMockCollision(root);
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::OriginRef selected_origin{urdf::OriginRef::Kind::kVisual, 0};
    CHECK(selected_origin.resolve(root) == &*root->link.visual[0].origin);
    CHECK(selected_origin.resolveOptional(root) == &root->link.visual[0].origin);
    DeleteVisualCommand del_vis(root, 0, robot);
    del_vis.execute();
    CHECK(root->link.visual.empty());
    CHECK(selected_origin.resolve(root) == nullptr);
    CHECK(selected_origin.resolveOptional(root) == nullptr);

    del_vis.undo();
    CHECK(root->link.visual.size() == 1);
    CHECK(selected_origin.resolve(root) == &*root->link.visual[0].origin);

    selected_origin = {urdf::OriginRef::Kind::kCollision, 0};
    CHECK(selected_origin.resolve(root) == &*root->link.collision[0].origin);
    DeleteCollisionCommand del_col(root, 0, robot);
    del_col.execute();
    CHECK(root->link.collision.empty());
    CHECK(selected_origin.resolve(root) == nullptr);
    CHECK(selected_origin.resolveOptional(root) == nullptr);

    del_col.undo();
    CHECK(root->link.collision.size() == 1);
    CHECK(selected_origin.resolve(root) == &*root->link.collision[0].origin);
}

TEST_CASE("JointChangeParentCommand queued multi-reparent tracks live old_parent_ on undo") {
    auto [robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc, grandchild] =
        makeTreeRobot();

    // Queue two reparents of joint_b before either executes: root -> link_a, then link_a -> link_c.
    CommandBuffer cb;
    cb.add(std::make_shared<JointChangeParentCommand>(joint_b, link_a, robot));
    cb.add(std::make_shared<JointChangeParentCommand>(joint_b, link_c, robot));
    cb.execute();

    CHECK(joint_b->parent.lock() == link_c);
    CHECK(joint_b->joint.parent == "link_c");
    CHECK(link_a->children.empty());
    REQUIRE(link_c->children.size() == 1);
    CHECK(link_c->children[0] == joint_b);

    // Undoing the second reparent must restore link_a (not the stale constructor-time root).
    cb.undo();
    CHECK(joint_b->parent.lock() == link_a);
    CHECK(joint_b->joint.parent == "link_a");
    CHECK(link_c->children.empty());
    REQUIRE(link_a->children.size() == 1);
    CHECK(link_a->children[0] == joint_b);

    // Undoing the first reparent restores root at original index 1.
    cb.undo();
    CHECK(joint_b->parent.lock() == root);
    CHECK(joint_b->joint.parent == "root");
    REQUIRE(root->children.size() == 3);
    CHECK(root->children[1] == joint_b);
}

TEST_CASE("CreateJointCommand and CloneSubtreeCommand undo guards handle invalid/repeated calls") {
    auto [robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc, grandchild] =
        makeTreeRobot();

    CreateJointCommand create_cmd("extra_joint", root, robot);
    // Undo before execute must be a safe no-op.
    create_cmd.undo();
    REQUIRE(root->children.size() == 3);

    create_cmd.execute();
    REQUIRE(root->children.size() == 4);
    create_cmd.undo();
    REQUIRE(root->children.size() == 3);
    // Repeated undo must be a safe no-op.
    create_cmd.undo();
    REQUIRE(root->children.size() == 3);

    Shader shader{};
    CloneSubtreeCommand clone_cmd(link_a, robot, shader);
    // Undo before execute must be a safe no-op.
    clone_cmd.undo();
    REQUIRE(root->children.size() == 3);

    clone_cmd.execute();
    REQUIRE(root->children.size() == 4);
    clone_cmd.undo();
    REQUIRE(root->children.size() == 3);
    // Repeated undo when !attached_ must be a safe no-op.
    clone_cmd.undo();
    REQUIRE(root->children.size() == 3);
}

TEST_CASE("CreateVisualCommand and AddCollisionCommand undo and null guards") {
    auto cpu_models = installCpuModelFactory();
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    attachMockVisual(root, "v0");
    attachMockCollision(root);
    auto robot = std::make_shared<urdf::Robot>(root);
    Shader shader{};

    CreateVisualCommand vis_cmd(root, robot, shader);
    vis_cmd.undo();
    CHECK(root->link.visual.empty());
    CHECK(root->visual_models.empty());

    // Repeated undo on empty visual vector must be a safe no-op.
    vis_cmd.undo();
    CHECK(root->link.visual.empty());

    AddCollisionCommand col_cmd(root, robot);
    col_cmd.undo();
    CHECK(root->link.collision.empty());
    CHECK(root->collision_models.empty());

    // Repeated undo on empty collision vector must be a safe no-op.
    col_cmd.undo();
    CHECK(root->link.collision.empty());

    // Null link guards on execute/undo must not crash.
    urdf::LinkNodePtr null_link;
    CreateVisualCommand null_vis(null_link, robot, shader);
    null_vis.execute();
    null_vis.undo();
    AddCollisionCommand null_col(null_link, robot);
    null_col.execute();
    null_col.undo();
}

TEST_CASE("CreateJointCommand preserves node identity on redo, deduplicates names, and runs FK") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    root->w_T_l = MatrixTranslate(3.0f, 4.0f, 5.0f);
    auto robot = std::make_shared<urdf::Robot>(root);

    CommandBuffer cb;
    cb.add(std::make_shared<CreateJointCommand>("new_joint", root, robot));
    cb.add(std::make_shared<CreateJointCommand>("new_joint", root, robot));
    cb.execute();

    REQUIRE(root->children.size() == 2);
    CHECK(root->children[0]->joint.name == "new_joint");
    CHECK(root->children[1]->joint.name == "new_joint_1");
    CHECK(root->children[0]->child->link.name == "new_link");
    CHECK(root->children[1]->child->link.name == "new_link_1");

    // FK must have positioned the newly created child links at parent's world transform.
    CHECK(root->children[0]->child->w_T_l.m12 == doctest::Approx(3.0f));
    CHECK(root->children[0]->child->w_T_l.m13 == doctest::Approx(4.0f));
    CHECK(root->children[0]->child->w_T_l.m14 == doctest::Approx(5.0f));

    // Undo and redo must restore the exact same JointNode/LinkNode instances.
    urdf::JointNodePtr second_joint = root->children[1];
    urdf::LinkNodePtr second_link = second_joint->child;
    cb.undo();
    REQUIRE(root->children.size() == 1);
    cb.redo();
    REQUIRE(root->children.size() == 2);
    CHECK(root->children[1] == second_joint);
    CHECK(root->children[1]->child == second_link);

    // Deleting the first joint and adding another must not collide with remaining "new_joint_1".
    cb.add(std::make_shared<DeleteJointCommand>(root->children[0], robot));
    cb.add(std::make_shared<CreateJointCommand>("new_joint", root, robot));
    cb.execute();

    REQUIRE(root->children.size() == 2);
    CHECK(root->children[0]->joint.name != root->children[1]->joint.name);
    CHECK(root->children[0]->child->link.name != root->children[1]->child->link.name);
}

TEST_CASE("DeleteCollisionCommand undo updates restored collision transform via FK") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    root->w_T_l = MatrixTranslate(2.0f, 3.0f, 4.0f);
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::Collision col;
    col.origin = urdf::Origin(Vector3{0.5f, -0.5f, 1.0f}, Vector3{0.0f, 0.0f, 0.0f});
    // Use nonexistent mesh so generateGeometryModel stays headless without an OpenGL context.
    col.geometry = urdf::Geometry(urdf::Mesh("/nonexistent/collision.stl"));
    root->appendCollision(col);
    robot->forwardKinematics();

    const uint64_t rev_before = robot->poseRevision();
    DeleteCollisionCommand cmd(root, 0, robot);
    cmd.execute();
    CHECK(root->link.collision.empty());

    cmd.undo();
    REQUIRE(root->collision_models.size() == 1);
    CHECK(robot->poseRevision() > rev_before);
    CHECK(root->collision_models[0]->transform.m12 == doctest::Approx(2.5f));
    CHECK(root->collision_models[0]->transform.m13 == doctest::Approx(2.5f));
    CHECK(root->collision_models[0]->transform.m14 == doctest::Approx(5.0f));
}

TEST_CASE("DeleteMaterialCommand undo is a no-op when target material did not exist") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    DeleteMaterialCommand cmd(robot, "missing_mat");
    cmd.execute();
    cmd.undo();
    CHECK(robot->getMaterials().empty());
}

TEST_CASE("RenameMaterialCommand updates material key, visual references, and undo") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    attachMockVisual(root, "v0");
    root->link.visual[0].material_name = "old_mat";

    urdf::Material mat;
    mat.name = "old_mat";
    mat.rgba = Vector4{0.2f, 0.4f, 0.6f, 1.0f};
    mat.texture_file = "tex.png";
    mat.resolved_texture_file = "/dir/tex.png";
    auto robot = std::make_shared<urdf::Robot>(root, std::map<std::string, urdf::Material>{
                                                         {"old_mat", mat},
                                                     });

    RenameMaterialCommand cmd(robot, "old_mat", "new_mat");
    cmd.execute();
    CHECK(robot->getMaterials().count("old_mat") == 0);
    REQUIRE(robot->getMaterials().count("new_mat") == 1);
    CHECK(robot->getMaterials().at("new_mat").name == "new_mat");
    CHECK(*robot->getMaterials().at("new_mat").texture_file == "tex.png");
    CHECK(*root->link.visual[0].material_name == "new_mat");

    cmd.undo();
    CHECK(robot->getMaterials().count("new_mat") == 0);
    REQUIRE(robot->getMaterials().count("old_mat") == 1);
    CHECK(*root->link.visual[0].material_name == "old_mat");
}

TEST_CASE("RenameJointCommand renames joint and cascades to mimic references on execute and undo") {
    auto [robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc, grandchild] =
        makeTreeRobot();
    joint_b->joint.mimic = urdf::Mimic{"joint_a", 1.5f, 0.2f};
    joint_c->joint.mimic = urdf::Mimic{"other_joint", 1.0f, 0.0f};

    RenameJointCommand cmd(robot, joint_a, "joint_a", "shoulder_joint");
    cmd.execute();
    CHECK(joint_a->joint.name == "shoulder_joint");
    REQUIRE(joint_b->joint.mimic.has_value());
    CHECK(joint_b->joint.mimic->joint == "shoulder_joint");
    CHECK(joint_c->joint.mimic->joint == "other_joint");

    cmd.undo();
    CHECK(joint_a->joint.name == "joint_a");
    CHECK(joint_b->joint.mimic->joint == "joint_a");
    CHECK(joint_c->joint.mimic->joint == "other_joint");
}

TEST_CASE("CommandBuffer manages undo, redo, branching, save point, and reset") {
    CommandBuffer cb;
    int value = 0;

    CHECK_FALSE(cb.canUndo());
    CHECK_FALSE(cb.canRedo());
    CHECK_FALSE(cb.isDirty());

    // Null commands are safely ignored.
    cb.add(nullptr);
    cb.execute();
    CHECK_FALSE(cb.canUndo());

    cb.add(std::make_shared<UpdatePropertyCommand<int>>(value, 0, 1));
    cb.add(std::make_shared<UpdatePropertyCommand<int>>(value, 1, 2));
    cb.execute();
    CHECK(value == 2);
    CHECK(cb.canUndo());
    CHECK_FALSE(cb.canRedo());
    CHECK(cb.isDirty());

    cb.setSavePoint();
    CHECK_FALSE(cb.isDirty());

    cb.undo();
    CHECK(value == 1);
    CHECK(cb.canUndo());
    CHECK(cb.canRedo());
    CHECK(cb.isDirty());

    cb.redo();
    CHECK(value == 2);
    CHECK_FALSE(cb.isDirty());

    // Pending queued commands must immediately mark the buffer dirty before execute().
    cb.undo();
    CHECK(value == 1);
    cb.setSavePoint();
    CHECK_FALSE(cb.isDirty());
    cb.add(std::make_shared<UpdatePropertyCommand<int>>(value, 1, 2));
    CHECK(cb.isDirty());
    cb.execute();
    CHECK(value == 2);
    cb.setSavePoint();
    CHECK_FALSE(cb.isDirty());

    // Undo past the save point (2 -> 1), branch with a new edit (1 -> 10), then undo back to 1:
    // the saved state (2) is unreachable, so even undoing back to 1 must stay dirty.
    cb.undo();
    CHECK(value == 1);
    cb.add(std::make_shared<UpdatePropertyCommand<int>>(value, 1, 10));
    cb.execute();
    CHECK(value == 10);
    CHECK_FALSE(cb.canRedo());
    CHECK(cb.isDirty());
    cb.undo();
    CHECK(value == 1);
    CHECK(cb.isDirty());

    cb.reset();
    CHECK_FALSE(cb.canUndo());
    CHECK_FALSE(cb.canRedo());
    CHECK_FALSE(cb.isDirty());
}

TEST_CASE("AddMaterialCommand, DeleteMaterialCommand, and RenameLinkCommand execute and undo") {
    auto [robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc, grandchild] =
        makeTreeRobot();

    urdf::Material mat;
    mat.name = "steel";
    mat.rgba = Vector4{0.7f, 0.7f, 0.75f, 1.0f};
    AddMaterialCommand add_mat(robot, mat);
    add_mat.execute();
    REQUIRE(robot->getMaterials().count("steel") == 1);
    add_mat.undo();
    CHECK(robot->getMaterials().empty());
    add_mat.execute();
    REQUIRE(robot->getMaterials().count("steel") == 1);

    DeleteMaterialCommand del_mat(robot, "steel");
    del_mat.execute();
    CHECK(robot->getMaterials().empty());
    del_mat.undo();
    REQUIRE(robot->getMaterials().count("steel") == 1);

    // RenameLinkCommand cascades to both incoming joint's child and outgoing joint's parent.
    RenameLinkCommand rename_link(robot, link_b, "link_b", "upper_arm");
    rename_link.execute();
    CHECK(link_b->link.name == "upper_arm");
    CHECK(joint_b->joint.child == "upper_arm");
    CHECK(joint_gc->joint.parent == "upper_arm");

    rename_link.undo();
    CHECK(link_b->link.name == "link_b");
    CHECK(joint_b->joint.child == "link_b");
    CHECK(joint_gc->joint.parent == "link_b");
}

TEST_CASE("Optional property create/delete and rebuildPrimitiveModel execute and undo cleanly") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);
    urdf::Origin* selected_origin = nullptr;

    std::optional<std::string> opt_name;
    UpdatePropertyCommand<std::optional<std::string>> name_cmd(opt_name, std::nullopt,
                                                               std::string());
    name_cmd.execute();
    CHECK(opt_name.has_value());
    name_cmd.undo();
    CHECK_FALSE(opt_name.has_value());

    std::optional<urdf::Origin> opt_origin;
    auto origin_post = [&]() { selected_origin = opt_origin ? &*opt_origin : nullptr; };
    UpdatePropertyCommand<std::optional<urdf::Origin>> origin_cmd(opt_origin, std::nullopt,
                                                                  urdf::Origin(), origin_post);
    origin_cmd.execute();
    REQUIRE(opt_origin.has_value());
    CHECK(selected_origin == &*opt_origin);
    origin_cmd.undo();
    CHECK_FALSE(opt_origin.has_value());
    CHECK(selected_origin == nullptr);

    std::optional<urdf::Axis> opt_axis;
    UpdatePropertyCommand<std::optional<urdf::Axis>> axis_cmd(opt_axis, std::nullopt, urdf::Axis());
    axis_cmd.execute();
    REQUIRE(opt_axis.has_value());
    CHECK(opt_axis->xyz.x == doctest::Approx(1.0f));
    axis_cmd.undo();
    CHECK_FALSE(opt_axis.has_value());

    auto inertial_post = [&]() {
        selected_origin = root->link.inertial ? &root->link.inertial->origin : nullptr;
    };
    UpdatePropertyCommand<std::optional<urdf::Inertial>> in_cmd(
        [root]() { return &root->link.inertial; }, std::nullopt, urdf::Inertial(), inertial_post);
    in_cmd.execute();
    REQUIRE(root->link.inertial.has_value());
    CHECK(selected_origin == &root->link.inertial->origin);
    in_cmd.undo();
    CHECK_FALSE(root->link.inertial.has_value());
    CHECK(selected_origin == nullptr);

    // Verify rebuildPrimitiveModel preserves transform and only applies lighting shader to visuals.
    auto cpu_models = installCpuModelFactory();
    attachMockVisual(root);
    attachMockCollision(root);
    Shader custom_shader{};
    custom_shader.id = 42;
    root->visual_models[0]->transform = MatrixTranslate(1.0f, 2.0f, 3.0f);
    root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color = RED;
    root->collision_models[0]->transform = MatrixTranslate(4.0f, 5.0f, 6.0f);

    rebuildPrimitiveModel(ModelTarget{root, true, 0}, custom_shader);
    CHECK(root->visual_models[0]->materials[0].shader.id == 42);
    CHECK(root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.r == RED.r);
    CHECK(root->visual_models[0]->transform.m12 == doctest::Approx(1.0f));

    rebuildPrimitiveModel(ModelTarget{root, false, 0}, custom_shader);
    CHECK(root->collision_models[0]->materials[0].shader.id != 42);
    CHECK(root->collision_models[0]->transform.m12 == doctest::Approx(4.0f));
}

TEST_CASE("DeleteJointCommand removes subtree, preserves sibling order, and supports undo/redo") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto makeChild = [&](const std::string& jname, const std::string& lname,
                         const urdf::LinkNodePtr& parent) {
        auto child = std::make_shared<urdf::LinkNode>(urdf::Link(lname), nullptr);
        auto joint = std::make_shared<urdf::JointNode>(
            urdf::Joint(jname.c_str(), parent->link.name.c_str(), lname.c_str(), "fixed"), parent,
            child);
        child->parent = joint;
        parent->children.push_back(joint);
        return std::make_pair(joint, child);
    };

    auto [joint_a, link_a] = makeChild("joint_a", "link_a", root);
    auto [joint_b, link_b] = makeChild("joint_b", "link_b", root);
    auto [joint_c, link_c] = makeChild("joint_c", "link_c", root);
    auto [joint_gc, grandchild] = makeChild("joint_gc", "grandchild", link_b);
    auto robot = std::make_shared<urdf::Robot>(root);

    DeleteJointCommand cmd(joint_b, robot);
    cmd.execute();
    REQUIRE(root->children.size() == 2);
    CHECK(root->children[0] == joint_a);
    CHECK(root->children[1] == joint_c);

    cmd.undo();
    REQUIRE(root->children.size() == 3);
    CHECK(root->children[1] == joint_b);
    CHECK(joint_b->child == link_b);
    REQUIRE(link_b->children.size() == 1);
    CHECK(link_b->children[0] == joint_gc);
    CHECK(joint_gc->child == grandchild);

    // Redo deletes cleanly again.
    cmd.execute();
    CHECK(root->children.size() == 2);
}

TEST_CASE("AddCollisionCommand with initial_collision copies geometry, runs FK, and undoes") {
    auto cpu_models = installCpuModelFactory();
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    root->w_T_l = MatrixIdentity();
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::Collision init_col;
    init_col.origin = urdf::Origin({1.5F, -2.0F, 0.5F}, {0.0F, 0.0F, 0.0F});
    init_col.geometry = urdf::Geometry(urdf::Box(Vector3{2.0F, 3.0F, 4.0F}));

    const uint64_t rev_before = robot->poseRevision();
    AddCollisionCommand cmd(root, robot, init_col);
    cmd.execute();
    REQUIRE(root->link.collision.size() == 1);
    REQUIRE(root->collision_models.size() == 1);
    CHECK(robot->poseRevision() > rev_before);
    // Value semantics keep init_col and link.collision independent, and FK applies origin.
    init_col.geometry.as<urdf::Box>()->size.x = 99.0F;
    REQUIRE(root->link.collision[0].geometry.as<urdf::Box>() != nullptr);
    CHECK(root->link.collision[0].geometry.as<urdf::Box>()->size.x == doctest::Approx(2.0F));
    CHECK(root->collision_models[0]->transform.m12 == doctest::Approx(1.5F));
    CHECK(root->collision_models[0]->transform.m13 == doctest::Approx(-2.0F));
    CHECK(root->collision_models[0]->transform.m14 == doctest::Approx(0.5F));

    cmd.undo();
    CHECK(root->link.collision.empty());
    CHECK(root->collision_models.empty());

    // Redo re-applies cleanly (OwnedModel RAII releases the mock model on scope exit).
    cmd.execute();
    CHECK(root->link.collision.size() == 1);
    CHECK(root->collision_models.size() == 1);
}

TEST_CASE("DeleteJointCommand::undo refreshes subtree materials after edits while detached") {
    auto [robot, root, joint_a, link_a, joint_b, link_b, joint_c, link_c, joint_gc, grandchild] =
        makeTreeRobot();

    urdf::Material mat;
    mat.name = "paint";
    mat.rgba = Vector4{1.0f, 0.0f, 0.0f, 1.0f};
    robot->getMutableMaterials()["paint"] = mat;

    attachMockVisual(grandchild);
    grandchild->link.visual[0].material_name = "paint";
    robot->updateMaterial(grandchild);
    REQUIRE(grandchild->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.r == 255);
    REQUIRE(grandchild->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.g == 0);

    DeleteJointCommand del(joint_b, robot);
    del.execute();

    // Mutate the shared material while link_b/grandchild is detached.
    robot->getMutableMaterials()["paint"].rgba = Vector4{0.0f, 1.0f, 0.0f, 1.0f};

    // Undo reattaches the subtree and must synchronize its visual materials.
    del.undo();
    CHECK(grandchild->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.r == 0);
    CHECK(grandchild->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].color.g == 255);
}

TEST_CASE("DeleteVisualCommand preserves borrowed URDF texture IDs on surviving visuals") {
    auto cpu_models = installCpuModelFactory();
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::Material mat;
    mat.name = "textured_mat";
    mat.rgba = Vector4{1.0f, 1.0f, 1.0f, 1.0f};
    robot->getMutableMaterials()["textured_mat"] = mat;

    attachMockVisual(root, "vis_a");
    attachMockVisual(root, "vis_b");
    root->link.visual[0].material_name = "textured_mat";
    root->link.visual[1].material_name = "textured_mat";

    // Simulate a borrowed URDF texture ID shared across both non-embedded primitive visuals.
    constexpr unsigned int kBorrowedTexId = 999U;
    root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id = kBorrowedTexId;
    root->visual_models[1]->materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id = kBorrowedTexId;

    DeleteVisualCommand del(root, 0, robot);
    del.execute();
    REQUIRE(root->link.visual.size() == 1);
    REQUIRE(root->visual_models.size() == 1);
    CHECK(root->link.visual[0].name == std::optional<std::string>("vis_b"));
    CHECK(root->visual_models[0]->materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id ==
          kBorrowedTexId);

    del.undo();
    REQUIRE(root->link.visual.size() == 2);
    REQUIRE(root->visual_models.size() == 2);
    CHECK(root->link.visual[0].name == std::optional<std::string>("vis_a"));
}

TEST_CASE("DeleteVisualCommand::undo preserves explicit and snapshotted shaders") {
    auto cpu_models = installCpuModelFactory();
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Visual 0 carries a shader on its existing model; DeleteVisualCommand without explicit shader
    // snapshots it on execute() and restores it on undo().
    attachMockVisual(root, "vis_snapshotted");
    Shader snap_shader{};
    snap_shader.id = 17;
    root->visual_models[0]->materials[0].shader = snap_shader;

    DeleteVisualCommand del_snap(root, 0, robot);
    del_snap.execute();
    CHECK(root->link.visual.empty());
    del_snap.undo();
    REQUIRE(root->visual_models.size() == 1);
    CHECK(root->visual_models[0]->materials[0].shader.id == 17);

    // Visual 1 starts with an empty model (simulating a mesh missing on disk at delete time) and
    // is given an explicit shader; undo() must apply that shader when the geometry regenerates.
    urdf::Visual empty_vis;
    empty_vis.name = "vis_explicit";
    empty_vis.geometry = urdf::Geometry(urdf::Box{});
    root->link.visual.push_back(empty_vis);
    root->visual_models.emplace_back();

    Shader explicit_shader{};
    explicit_shader.id = 29;
    DeleteVisualCommand del_explicit(root, 1, robot, explicit_shader);
    del_explicit.execute();
    REQUIRE(root->link.visual.size() == 1);
    del_explicit.undo();
    REQUIRE(root->visual_models.size() == 2);
    CHECK(root->visual_models[1]->materials[0].shader.id == 29);
}

TEST_CASE("urdf::canGenerateGeometry validates primitives and mesh files without throwing") {
    CHECK_FALSE(urdf::canGenerateGeometry(urdf::Geometry{}));

    CHECK(urdf::canGenerateGeometry(urdf::Geometry(urdf::Box{})));

    CHECK_FALSE(urdf::canGenerateGeometry(urdf::Geometry(urdf::Mesh(""))));

    CHECK_FALSE(urdf::canGenerateGeometry(
        urdf::Geometry(urdf::Mesh("missing.stl", "/nonexistent_dir_xyz/missing.stl"))));

    const std::string dir_path = std::filesystem::temp_directory_path().string();
    CHECK_FALSE(urdf::canGenerateGeometry(urdf::Geometry(urdf::Mesh(dir_path.c_str(), dir_path))));

    const auto tmp_mesh =
        std::filesystem::temp_directory_path() / "urdf_editor_can_generate_test.stl";
    {
        std::ofstream out(tmp_mesh);
        out << "solid";
    }
    CHECK(urdf::canGenerateGeometry(urdf::Geometry(urdf::Mesh("part.stl", tmp_mesh.string()))));

    std::error_code ec;
    std::filesystem::remove(tmp_mesh, ec);
}

TEST_CASE("UpdateGeometryMeshCommand undo/redo stays symmetric when mesh files disappear") {
    struct OwnedTempDir {
        std::filesystem::path path;
        bool owned = false;
        explicit OwnedTempDir(const std::string& prefix) {
            static std::atomic<uint64_t> counter{0};
            const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
            path = std::filesystem::temp_directory_path() /
                   (prefix + "_" + std::to_string(stamp) + "_" + std::to_string(++counter));
            std::error_code ec;
            owned = std::filesystem::create_directories(path, ec) && !ec;
            REQUIRE(owned);
        }
        ~OwnedTempDir() {
            if (!owned) return;
            std::error_code ec;
            std::filesystem::remove_all(path, ec);
        }
    };

    OwnedTempDir dir("urdf_editor_test_mesh_undo_redo");
    const std::filesystem::path old_mesh_file = dir.path / "old.stl";
    const std::filesystem::path new_mesh_file = dir.path / "new.stl";
    {
        std::ofstream f1(old_mesh_file);
        f1 << "old";
        std::ofstream f2(new_mesh_file);
        f2 << "new";
    }

    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Mesh(old_mesh_file.string().c_str(), old_mesh_file.string(),
                                             Vector3{1.0f, 1.0f, 1.0f}));
    root->link.visual.push_back(vis);
    root->visual_models.push_back(makeCpuOnlyModel());
    auto mesh = [&]() -> const urdf::Mesh* {
        return root->link.visual[0].geometry.as<urdf::Mesh>();
    };

    CommandBuffer cb;
    cb.add(std::make_shared<UpdateGeometryMeshCommand>(
        new_mesh_file.string(), ModelTarget{root, true, 0}, robot, Shader{},
        [](const std::string&, Vector3) { return makeCpuOnlyModel(); }));
    cb.execute();
    cb.setSavePoint();
    CHECK_FALSE(cb.isDirty());
    REQUIRE(mesh() != nullptr);
    CHECK(mesh()->filename == new_mesh_file.string());
    CHECK(mesh()->resolved_path == new_mesh_file.string());
    CHECK(root->visual_models[0]->meshCount == 1);

    // Delete the original mesh file before undoing.
    std::filesystem::remove(old_mesh_file);
    cb.undo();
    CHECK(cb.isDirty());
    CHECK(mesh()->filename == old_mesh_file.string());
    CHECK(mesh()->resolved_path == old_mesh_file.string());
    CHECK(root->visual_models[0]->meshCount == 0);

    // Delete the replacement mesh file before redoing; metadata and save-point stay symmetric.
    std::filesystem::remove(new_mesh_file);
    cb.redo();
    CHECK_FALSE(cb.isDirty());
    CHECK(mesh()->filename == new_mesh_file.string());
    CHECK(mesh()->resolved_path == new_mesh_file.string());
    CHECK(root->visual_models[0]->meshCount == 0);
}

TEST_CASE("CreateJointCommand::undo detaches joint and owning resolvers stay memory-safe") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    CommandBuffer cb;
    cb.add(std::make_shared<CreateJointCommand>("arm_joint", root, robot));
    cb.execute();
    REQUIRE(root->children.size() == 1);
    auto created = root->children[0];

    // Undo must detach the created joint from the robot tree.
    cb.undo();
    CHECK(root->children.empty());

    // Branch history with an owning-resolver property edit on the created joint, then release
    // external references and undo: must never dereference freed storage.
    cb.add(std::make_shared<UpdatePropertyCommand<urdf::Joint::Type>>(
        [created]() -> urdf::Joint::Type* { return &created->joint.type; }, urdf::Joint::kFixed,
        urdf::Joint::kRevolute));
    cb.execute();
    CHECK(created->joint.type == urdf::Joint::kRevolute);
    urdf::JointNode* raw_ptr = created.get();
    created.reset();
    cb.undo();
    CHECK(raw_ptr != nullptr);
}

TEST_CASE("CreateVisualCommand and AddCollisionCommand preserve edits across undo and redo") {
    auto cpu_models = installCpuModelFactory();
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    CommandBuffer cb;
    Shader shader{};
    shader.id = 11;

    // Headless end-to-end CreateVisualCommand -> resize Box -> undo twice -> redo twice.
    cb.add(std::make_shared<CreateVisualCommand>(root, robot, shader));
    cb.execute();
    REQUIRE(root->link.visual.size() == 1);
    REQUIRE(root->visual_models.size() == 1);
    CHECK(root->visual_models[0]->materials[0].shader.id == 11);

    const ModelTarget vis_target{root, true, 0};
    cb.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
        [vis_target]() -> Vector3* {
            auto* g = vis_target.geometry();
            auto* b = g ? g->as<urdf::Box>() : nullptr;
            return b ? &b->size : nullptr;
        },
        Vector3{1.0F, 1.0F, 1.0F}, Vector3{2.0F, 3.0F, 4.0F},
        [vis_target, shader, robot]() { rebuildPrimitiveModel(vis_target, shader, robot.get()); }));
    cb.execute();
    REQUIRE(root->link.visual[0].geometry.as<urdf::Box>() != nullptr);
    CHECK(root->link.visual[0].geometry.as<urdf::Box>()->size.z == doctest::Approx(4.0F));

    cb.undo();
    cb.undo();
    CHECK(root->link.visual.empty());
    CHECK(root->visual_models.empty());

    cb.redo();
    REQUIRE(root->link.visual.size() == 1);
    REQUIRE(root->visual_models.size() == 1);
    CHECK(root->link.visual[0].geometry.as<urdf::Box>()->size.z == doctest::Approx(1.0F));

    cb.redo();
    CHECK(root->link.visual[0].geometry.as<urdf::Box>()->size.z == doctest::Approx(4.0F));
    CHECK(root->visual_models[0]->materials[0].shader.id == 11);

    // Same replay guarantee for AddCollisionCommand.
    urdf::Collision init_col;
    init_col.geometry = urdf::Geometry(urdf::Box(Vector3{0.5F, 0.5F, 0.5F}));
    cb.add(std::make_shared<AddCollisionCommand>(root, robot, init_col));
    cb.execute();
    REQUIRE(root->link.collision.size() == 1);

    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
        [root]() -> std::optional<std::string>* {
            return !root->link.collision.empty() ? &root->link.collision[0].name : nullptr;
        },
        std::nullopt, std::optional<std::string>("torso_col")));
    cb.execute();
    CHECK(root->link.collision[0].name == std::optional<std::string>("torso_col"));

    cb.undo();
    cb.undo();
    CHECK(root->link.collision.empty());

    cb.redo();
    REQUIRE(root->link.collision.size() == 1);
    REQUIRE(root->link.collision[0].geometry.as<urdf::Box>() != nullptr);
    CHECK(root->link.collision[0].geometry.as<urdf::Box>()->size.x == doctest::Approx(0.5F));

    cb.redo();
    CHECK(root->link.collision[0].name == std::optional<std::string>("torso_col"));
}

TEST_CASE("Save As to another directory preserves mesh and texture undo/redo asset paths") {
    namespace fs = std::filesystem;
    static std::atomic<uint64_t> counter{0};
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const fs::path base =
        fs::temp_directory_path() /
        ("urdf_editor_saveas_undo_" + std::to_string(stamp) + "_" + std::to_string(++counter));
    const fs::path dir_a = base / "dir_a";
    const fs::path dir_b = base / "dir_b";
    std::error_code ec;
    REQUIRE(fs::create_directories(dir_a / "meshes", ec));
    REQUIRE(fs::create_directories(dir_b, ec));

    const fs::path mesh_a = dir_a / "meshes" / "a.stl";
    const fs::path mesh_b = dir_a / "meshes" / "b.stl";
    // Keep tex_a non-existent on disk so headless reloadTexture() skips OpenGL LoadTexture().
    const fs::path tex_a = dir_a / "meshes" / "a.png";
    {
        std::ofstream fa(mesh_a);
        fa << "a";
        std::ofstream fb(mesh_b);
        fb << "b";
    }

    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Mesh("meshes/a.stl", mesh_a.string(), Vector3{1, 1, 1}));
    root->link.visual.push_back(vis);
    root->visual_models.push_back(makeCpuOnlyModel());
    auto mesh = [&]() -> const urdf::Mesh* {
        return root->link.visual[0].geometry.as<urdf::Mesh>();
    };

    urdf::Material mat;
    mat.name = "paint";
    mat.texture_file = "meshes/a.png";
    mat.resolved_texture_file = tex_a.string();

    auto robot =
        std::make_shared<urdf::Robot>(root, std::map<std::string, urdf::Material>{{"paint", mat}});
    robot->setUrdfDir(dir_a.string());

    CommandBuffer cb;
    // 1. Replace mesh a -> b (relative to dir_a), and remove material texture.
    cb.add(std::make_shared<UpdateGeometryMeshCommand>(
        "meshes/b.stl", ModelTarget{root, true, 0}, robot, Shader{},
        [](const std::string&, Vector3) { return makeCpuOnlyModel(); }));
    cb.add(std::make_shared<UpdateMaterialTextureCommand>(
        robot, "paint", mat.texture_file, mat.resolved_texture_file, std::nullopt, std::nullopt));
    cb.execute();
    REQUIRE(mesh() != nullptr);
    CHECK(fs::path(mesh()->resolved_path).lexically_normal() == mesh_b.lexically_normal());
    CHECK_FALSE(robot->getMaterials().at("paint").texture_file.has_value());

    // 2. Save As into dir_b and update robot urdf_dir_.
    const fs::path saved_b = dir_b / "bot.urdf";
    REQUIRE(urdf::exportRobot(*robot, saved_b.string()));
    robot->setUrdfDir(dir_b.string());
    {
        auto r = urdf::buildRobot(saved_b.string().c_str());
        REQUIRE(r.ok());
        const auto* m = (*r.value)->getRoot()->link.visual[0].geometry.as<urdf::Mesh>();
        REQUIRE(m != nullptr);
        CHECK(m->filename == "../dir_a/meshes/b.stl");
    }

    // 3. Undo both commands AFTER Save As into dir_b, then Save again: both mesh a and texture a
    // must still resolve to dir_a/meshes/* and export as ../dir_a/meshes/*.
    cb.undo();  // restore texture a
    cb.undo();  // restore mesh a
    CHECK(fs::path(mesh()->resolved_path).lexically_normal() == mesh_a.lexically_normal());
    REQUIRE(robot->getMaterials().at("paint").resolved_texture_file.has_value());
    CHECK(fs::path(*robot->getMaterials().at("paint").resolved_texture_file).lexically_normal() ==
          tex_a.lexically_normal());
    REQUIRE(urdf::exportRobot(*robot, saved_b.string()));
    {
        auto r = urdf::buildRobot(saved_b.string().c_str());
        REQUIRE(r.ok());
        const auto* m = (*r.value)->getRoot()->link.visual[0].geometry.as<urdf::Mesh>();
        REQUIRE(m != nullptr);
        CHECK(m->filename == "../dir_a/meshes/a.stl");
        CHECK((*r.value)->getMaterials().at("paint").texture_file ==
              std::optional<std::string>("../dir_a/meshes/a.png"));
    }

    // 4. Redo mesh a -> b AFTER Save As into dir_b: cached new_resolved_path_ must still load
    // dir_a/meshes/b.stl (not look in dir_b/meshes/b.stl) and export as ../dir_a/meshes/b.stl.
    cb.redo();
    CHECK(fs::path(mesh()->resolved_path).lexically_normal() == mesh_b.lexically_normal());
    CHECK(root->visual_models[0]->meshCount == 1);
    REQUIRE(urdf::exportRobot(*robot, saved_b.string()));
    {
        auto r = urdf::buildRobot(saved_b.string().c_str());
        REQUIRE(r.ok());
        const auto* m = (*r.value)->getRoot()->link.visual[0].geometry.as<urdf::Mesh>();
        REQUIRE(m != nullptr);
        CHECK(m->filename == "../dir_a/meshes/b.stl");
    }

    fs::remove_all(base, ec);
}

TEST_CASE("CommandBuffer coalesces multi-axis property edits and respects boundaries") {
    CommandBuffer cb;
    auto box = std::make_shared<urdf::Box>(Vector3{1.0F, 1.0F, 1.0F});
    int rebuild_count = 0;
    auto rebuild = [&]() { ++rebuild_count; };
    auto resolver = [box]() { return &box->size; };
    constexpr uint64_t kSizeMergeId = 42;
    constexpr uint64_t kOtherMergeId = 99;

    // Sequential edits across X -> Y -> Z (Issue #18 InputFloat3 workflow) each invoke
    // post_action live while coalescing into a single undoable history entry.
    cb.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
        resolver, Vector3{1.0F, 1.0F, 1.0F}, Vector3{0.6F, 1.0F, 1.0F}, rebuild, kSizeMergeId));
    cb.execute();
    CHECK(rebuild_count == 1);
    CHECK(box->size.x == doctest::Approx(0.6F));
    CHECK(cb.isDirty());

    cb.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
        resolver, Vector3{0.6F, 1.0F, 1.0F}, Vector3{0.6F, 0.4F, 1.0F}, rebuild, kSizeMergeId));
    cb.execute();
    CHECK(rebuild_count == 2);
    CHECK(box->size.y == doctest::Approx(0.4F));

    // Queue final Z edit and seal on the same frame (e.g. final keystroke + Enter):
    // Z must still coalesce into X/Y before sealing the window for subsequent edits.
    cb.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
        resolver, Vector3{0.6F, 0.4F, 1.0F}, Vector3{0.6F, 0.4F, 0.2F}, rebuild, kSizeMergeId));
    cb.breakMerge();
    cb.execute();
    CHECK(rebuild_count == 3);
    CHECK(box->size.z == doctest::Approx(0.2F));

    // A single undo reverts all three axes back to (1, 1, 1) and rebuilds.
    cb.undo();
    CHECK(rebuild_count == 4);
    CHECK(box->size.x == doctest::Approx(1.0F));
    CHECK(box->size.y == doctest::Approx(1.0F));
    CHECK(box->size.z == doctest::Approx(1.0F));
    CHECK_FALSE(cb.isDirty());
    CHECK_FALSE(cb.canUndo());

    // Redo restores (0.6, 0.4, 0.2) and rebuilds.
    cb.redo();
    CHECK(rebuild_count == 5);
    CHECK(box->size.x == doctest::Approx(0.6F));
    CHECK(box->size.y == doctest::Approx(0.4F));
    CHECK(box->size.z == doctest::Approx(0.2F));
    CHECK(cb.isDirty());

    // Editing again after the sealed merge window starts a separate undo entry.
    cb.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
        resolver, Vector3{0.6F, 0.4F, 0.2F}, Vector3{0.8F, 0.4F, 0.2F}, rebuild, kSizeMergeId));
    cb.execute();
    cb.undo();
    CHECK(box->size.x == doctest::Approx(0.6F));
    CHECK(cb.canUndo());

    // Never merge across a save point: save at (0.6, 0.4, 0.2), then edit with same merge ID.
    cb.setSavePoint();
    CHECK_FALSE(cb.isDirty());
    cb.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
        resolver, Vector3{0.6F, 0.4F, 0.2F}, Vector3{0.9F, 0.4F, 0.2F}, rebuild, kSizeMergeId));
    cb.execute();
    CHECK(cb.isDirty());

    // Round-tripping back to the original value inside an open merge drops the no-op command.
    cb.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
        resolver, Vector3{0.9F, 0.4F, 0.2F}, Vector3{0.6F, 0.4F, 0.2F}, rebuild, kSizeMergeId));
    cb.execute();
    CHECK_FALSE(cb.isDirty());
    CHECK(box->size.x == doctest::Approx(0.6F));

    // Distinct merge IDs (e.g. Friction vs Damping) never coalesce.
    float damping = 0.0F;
    float friction = 0.0F;
    cb.add(
        std::make_shared<UpdatePropertyCommand<float>>(damping, 0.0F, 1.0F, nullptr, kSizeMergeId));
    cb.execute();
    cb.add(std::make_shared<UpdatePropertyCommand<float>>(friction, 0.0F, 2.0F, nullptr,
                                                          kOtherMergeId));
    cb.execute();
    cb.undo();
    CHECK(friction == doctest::Approx(0.0F));
    CHECK(damping == doctest::Approx(1.0F));
    cb.undo();
    CHECK(damping == doctest::Approx(0.0F));
}

TEST_CASE("CommandBuffer::execute ignores re-entrant execute calls safely") {
    CommandBuffer cb;
    int executions = 0;

    struct ReentrantCmd : Command {
        CommandBuffer& cb;
        int& count;
        ReentrantCmd(CommandBuffer& c, int& n) : cb(c), count(n) {}
        CommandResult execute() override {
            ++count;
            cb.execute();
            return CommandResult::Applied();
        }
        void undo() override { --count; }
    };

    cb.add(std::make_shared<ReentrantCmd>(cb, executions));
    cb.execute();
    CHECK(executions == 1);
    cb.undo();
    CHECK(executions == 0);
}

TEST_CASE("Coalescing std::optional<urdf::Origin> from nullopt preserves lazy creation on undo") {
    CommandBuffer cb;
    std::optional<urdf::Origin> origin;
    int fk_calls = 0;
    auto fk = [&]() { ++fk_calls; };
    auto resolver = [&]() { return &origin; };
    constexpr uint64_t kGizmoId = 0x47495A4D4F5F4944ULL;

    const urdf::Origin p1({0.1F, 0.0F, 0.0F}, Vector3Zero());
    const urdf::Origin p2({0.25F, -0.5F, 0.0F}, Vector3Zero());
    const urdf::Origin p3({0.0F, 0.0F, 0.0F}, Vector3Zero());

    // Frame 1: drags omitted origin from nullopt -> p1.
    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        resolver, origin, std::optional<urdf::Origin>(p1), fk, kGizmoId));
    cb.execute();
    REQUIRE(origin.has_value());
    CHECK(origin->xyz.x == doctest::Approx(0.1F));
    CHECK(fk_calls == 1);

    // Frame 2: drags p1 -> p2 (coalesces into frame 1).
    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        resolver, origin, std::optional<urdf::Origin>(p2), fk, kGizmoId));
    cb.execute();
    CHECK(origin->xyz.x == doctest::Approx(0.25F));
    CHECK(fk_calls == 2);

    // Frame 3: drags back to identity origin p3; still not a no-op because initial was nullopt.
    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        resolver, origin, std::optional<urdf::Origin>(p3), fk, kGizmoId));
    cb.execute();
    cb.breakMerge();
    REQUIRE(origin.has_value());
    CHECK(cb.isDirty());
    CHECK(cb.canUndo());

    // Single undo removes the lazily created <origin> completely.
    cb.undo();
    CHECK_FALSE(origin.has_value());
    CHECK_FALSE(cb.isDirty());
    CHECK_FALSE(cb.canUndo());
    CHECK(fk_calls == 4);

    // Redo restores p3.
    cb.redo();
    REQUIRE(origin.has_value());
    CHECK(origin->xyz.x == doctest::Approx(0.0F));
    CHECK(fk_calls == 5);
}

TEST_CASE("Coalescing existing origin handles round-trip no-op and save-point boundaries") {
    CommandBuffer cb;
    const urdf::Origin start({1.0F, 0.0F, 0.0F}, Vector3Zero());
    const urdf::Origin mid({1.5F, 0.0F, 0.0F}, Vector3Zero());
    const urdf::Origin end({2.0F, 0.0F, 0.0F}, Vector3Zero());
    std::optional<urdf::Origin> origin = start;
    auto resolver = [&]() { return &origin; };
    constexpr uint64_t kTargetA = (1ULL << 63) | 1ULL;
    constexpr uint64_t kTargetB = (1ULL << 63) | 2ULL;

    // Drag start -> mid -> start inside one merge window pops the no-op command cleanly.
    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        resolver, origin, std::optional<urdf::Origin>(mid), nullptr, kTargetA));
    cb.execute();
    CHECK(cb.isDirty());

    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        resolver, origin, std::optional<urdf::Origin>(start), nullptr, kTargetA));
    cb.execute();
    CHECK_FALSE(cb.isDirty());
    CHECK_FALSE(cb.canUndo());

    // Drag start -> mid, save, then drag mid -> end with the same merge ID: save point prevents
    // coalescing across the saved boundary so undo stops at mid (clean).
    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        resolver, origin, std::optional<urdf::Origin>(mid), nullptr, kTargetA));
    cb.execute();
    cb.setSavePoint();
    CHECK_FALSE(cb.isDirty());

    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        resolver, origin, std::optional<urdf::Origin>(end), nullptr, kTargetA));
    cb.execute();
    CHECK(cb.isDirty());

    // Distinct target merge IDs never coalesce even if breakMerge() was not called between them.
    std::optional<urdf::Origin> other_origin = start;
    cb.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
        [&]() { return &other_origin; }, other_origin, std::optional<urdf::Origin>(mid), nullptr,
        kTargetB));
    cb.execute();

    cb.undo();
    CHECK(other_origin->xyz.x == doctest::Approx(1.0F));
    CHECK(origin->xyz.x == doctest::Approx(2.0F));

    cb.undo();
    CHECK(origin->xyz.x == doctest::Approx(1.5F));
    CHECK_FALSE(cb.isDirty());
}
